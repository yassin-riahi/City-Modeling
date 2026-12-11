# ============================================================
#  ACAR – PC serveur (flotte de 4 robots, les robots se connectent au PC)
#  - port TCP 8000 : les robots s'y connectent et envoient "ID CMD ..."
#  - port HTTP 5000 : page web + SocketIO pour le navigateur
# ============================================================
import socket
import threading
import time
from flask import Flask, render_template, jsonify
from flask_socketio import SocketIO

NB_ROBOTS = 4
PORT_TCP_ROBOTS = 8000     # <-- les robots doivent se connecter sur CE port

app = Flask(__name__)
socketio = SocketIO(app, async_mode="threading", cors_allowed_origins="*")

# ------------------------- État partagé -------------------------
def nouveau_robot():
    return {
        "online": False,
        "position": None,       # ex : "arête 3 → 5" ou "nœud 5"
        "destination": None,    # nœud cible
        "itineraire": [],       # liste des nœuds
        "en_route": False,
        "en_pause": False,
        "erreur": None,
    }

etat = {i: nouveau_robot() for i in range(1, NB_ROBOTS + 1)}
verrou = threading.Lock()


# ------------------------- Diffusion d'un robot -------------------------
def diffuser(rid):
    """Envoie l'état (copié) d'un robot au navigateur."""
    with verrou:
        copie = dict(etat[rid])
    socketio.emit("etat_robot", {"id": rid, **copie})


# ------------------------- Ligne reçue d'un robot -------------------------
def traiter_ligne(ligne):
    morceaux = ligne.strip().split()
    if not morceaux:
        return None
    try:
        rid = int(morceaux[0])
    except ValueError:
        return None
    if rid not in etat:
        return None

    cmd = morceaux[1].upper() if len(morceaux) > 1 else ""
    args = morceaux[2:]

    with verrou:
        e = etat[rid]
        e["online"] = True
        e["erreur"] = None if cmd != "ERR" else e["erreur"]

        if cmd == "HELLO":
            pass  # met simplement le robot "en ligne"
        elif cmd == "POS":                       # POS <a> <b>
            e["position"] = f"arête {args[0]} → {args[1]}" if len(args) >= 2 else "?"
            e["en_route"] = True
        elif cmd == "ARR":                       # ARR <n>
            e["position"] = f"nœud {args[0]}" if args else "?"
            e["en_route"] = False
            e["en_pause"] = False
        elif cmd == "ITIN":                      # ITIN <dep> <n1> ... <dest>
            e["itineraire"] = args
            e["destination"] = args[-1] if args else None
            e["en_route"] = True
        elif cmd == "ACK":
            sub = args[0].upper() if args else ""
            if sub == "GO":
                if len(args) > 1:
                    e["destination"] = args[1]
                e["en_route"] = True
                e["en_pause"] = False
            elif sub == "STOP":
                e["en_pause"] = True
            elif sub == "RESUME":
                e["en_pause"] = False
                e["en_route"] = True
        elif cmd == "ERR":                       # ERR <raison...>
            e["erreur"] = " ".join(args)
            e["en_route"] = False

    diffuser(rid)
    return rid


# ------------------------- Connexion d'un robot -------------------------
def gerer_robot(conn, adresse):
    conn.settimeout(5.0)
    tampon = ""
    rid = None
    while True:
        try:
            donnees = conn.recv(1024)
        except socket.timeout:
            continue
        except OSError:
            break
        if not donnees:            # socket fermée : robot éteint / déconnecté
            break
        tampon += donnees.decode("utf-8", errors="ignore")
        while "\n" in tampon:
            ligne, tampon = tampon.split("\n", 1)
            r = traiter_ligne(ligne)
            if r is not None:
                rid = r

    # À la fermeture de la connexion, on marque le robot hors ligne
    if rid is not None:
        with verrou:
            etat[rid]["online"] = False
            etat[rid]["en_route"] = False
        print(f"[TCP] robot {rid} déconnecté ({adresse[0]})")
        socketio.emit("etat_robot", {"id": rid, **etat[rid]})
    conn.close()


# ------------------------- Serveur TCP (les robots SE connectent ici) -------------------------
def serveur_tcp_robots():
    srv = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
    srv.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
    srv.bind(("0.0.0.0", PORT_TCP_ROBOTS))
    srv.listen(NB_ROBOTS)
    print(f"[TCP] en écoute sur 0.0.0.0:{PORT_TCP_ROBOTS} — attends les robots...")
    while True:
        conn, adresse = srv.accept()
        print(f"[TCP] robot connecté depuis {adresse[0]}:{adresse[1]}")
        threading.Thread(target=gerer_robot, args=(conn, adresse), daemon=True).start()


# ------------------------- Synchronisation à l'ouverture de la page -------------------------
@socketio.on("connect")
def on_connect():
    with verrou:
        snapshot = {rid: dict(e) for rid, e in etat.items()}
    socketio.emit("snapshot", snapshot)


# ------------------------- Routes web -------------------------
@app.route("/")
def index():
    return render_template("index.html")

@app.route("/flotte")
def flotte():
    return render_template("flotte.html")

@app.route("/etat")
def etat_json():
    with verrou:
        copie = {rid: dict(e) for rid, e in etat.items()}
    return jsonify(copie)


# ------------------------- Démarrage -------------------------
threading.Thread(target=serveur_tcp_robots, daemon=True).start()

if __name__ == "__main__":
    socketio.run(app, host="0.0.0.0", port=5000, debug=False, allow_unsafe_werkzeug=True)