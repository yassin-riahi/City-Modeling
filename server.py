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
etat = {i: {"online": False, "derniere_activite": 0} for i in range(1, NB_ROBOTS + 1)}
verrou = threading.Lock()

# ------------------------- Ligne reçue d'un robot -------------------------
def traiter_ligne(ligne):
    ligne = ligne.strip()
    if not ligne:
        return

    # Format attendu :  ID CMD arg1 arg2 ...
    morceaux = ligne.split()
    if len(morceaux) < 2:
        return

    try:
        rid = int(morceaux[0])
    except ValueError:
        return

    if rid not in etat:
        return

    with verrou:
        etat[rid]["online"] = True
        etat[rid]["derniere_activite"] = time.time()

    # On relaie tel quel au navigateur (c'est lui qui interprète)
    socketio.emit("message", {"ligne": ligne, "id": rid})

# ------------------------- Connexion d'un robot -------------------------
def gerer_robot(conn, adresse):
    conn.settimeout(1.0)
    tampon = ""
    while True:
        try:
            donnees = conn.recv(1024)
        except socket.timeout:
            continue
        except OSError:
            break
        if not donnees:
            break
        tampon += donnees.decode("utf-8", errors="ignore")
        while "\n" in tampon:
            ligne, tampon = tampon.split("\n", 1)
            traiter_ligne(ligne)
    print(f"[TCP] robot déconnecté ({adresse[0]})")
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

# ------------------------- Nettoyage robots hors ligne -------------------------
def nettoyeur():
    while True:
        time.sleep(5)
        maintenant = time.time()
        with verrou:
            for rid in etat:
                e = etat[rid]
                if e["online"] and maintenant - e["derniere_activite"] > 15:
                    e["online"] = False
                    socketio.emit("message", {"ligne": f"{rid} OFF", "id": rid})

# ------------------------- Routes web -------------------------
@app.route("/")
def index():
    return render_template("index.html")

@app.route("/etat")
def etat_json():
    with verrou:
        copie = {rid: {"online": e["online"]} for rid, e in etat.items()}
    return jsonify(copie)

# ------------------------- Démarrage -------------------------
threading.Thread(target=serveur_tcp_robots, daemon=True).start()
threading.Thread(target=nettoyeur, daemon=True).start()

if __name__ == "__main__":
    socketio.run(app, host="0.0.0.0", port=5000, debug=False, allow_unsafe_werkzeug=True)