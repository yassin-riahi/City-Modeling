# ============================================================
#  ACAR — PC maître (flotte de 4 robots, les robots se connectent au PC)
#  * port TCP 8000 : les robots s'y connectent (client)
#  * port HTTP 5000 : page web + Socket.IO pour le navigateur
#
#  Sens des messages :
#    robot -> PC : "<ID> <message>"   (l'ID d'abord)
#    PC -> robot : "<message>"        (sans ID, connexion dédiée)
#    Commandes reconnues par le robot : GO n, INIT a b, VMAX n, STOP, RESUME
#
#  Heartbeat :
#    le robot envoie "PING" toutes les ~5 s ; s'il reste muet plus de
#    TIMEOUT_ROBOT secondes, il est déclaré hors ligne (éteint / perdu).
# ============================================================
import os
import time
import socket
import threading
from datetime import datetime

from flask import Flask, render_template, jsonify
from flask_socketio import SocketIO

NB_ROBOTS = 4
PORT_TCP_ROBOTS = 8000

TIMEOUT_ROBOT = 20          # secondes sans message -> hors ligne
PERIODE_SURVEILLANCE = 5    # le thread de surveillance vérifie toutes les 5 s

LOG_DIR = os.path.join(os.path.dirname(os.path.abspath(__file__)), "logs")
os.makedirs(LOG_DIR, exist_ok=True)

# ------------------------------------------------------------------
# Graphe réel du circuit (identique à main.ino : COORD_X / COORD_Y / VOISINS)
# Noeud 0 existe dans les tableaux mais est inutilisable (estNoeud() l'exclut).
# ------------------------------------------------------------------
NOEUDS = {
    1: (2, 4), 2: (0, 4), 3: (0, 2), 4: (0, 0), 5: (2, 0), 6: (2, 2),
    7: (5, 0), 8: (5, 2), 9: (7, 0), 10: (7, 2), 11: (7, 4), 12: (5, 4),
}

ARETES = [
    (1, 2), (1, 6), (1, 12),
    (2, 3),
    (3, 4), (3, 6),
    (4, 5),
    (5, 6), (5, 7),
    (6, 8),
    (7, 8), (7, 9),
    (8, 10), (8, 12),
    (9, 10),
    (10, 11),
    (11, 12),
]

app = Flask(__name__)
socketio = SocketIO(app, async_mode="threading")

# ------------------------------------------------------------------
# État de la flotte
# ------------------------------------------------------------------
def nouveau_robot():
    return {
        "socket": None,
        "online": False,
        "last_seen": 0.0,       # heure (epoch) du dernier message reçu
        "pose": None,           # {"type":"edge","a":..,"b":..} ou {"type":"node","n":..}
        "itineraire": [],
        "erreurs": [],
        "session": 0,
    }

robots = {i: nouveau_robot() for i in range(1, NB_ROBOTS + 1)}
verrou = threading.Lock()


def horodatage():
    return datetime.now().strftime("%Y-%m-%d %H:%M:%S")


def log_robot(rid, texte):
    with open(os.path.join(LOG_DIR, f"robot_{rid}.log"), "a", encoding="utf-8") as f:
        f.write(f"[{horodatage()}] {texte}\n")


def separateur_session(rid):
    with open(os.path.join(LOG_DIR, f"robot_{rid}.log"), "a", encoding="utf-8") as f:
        f.write("\n" + "=" * 70 + "\n")
        f.write("  FIN DE SESSION / DECONNEXION\n")
        f.write("=" * 70 + "\n\n")


def publier(rid):
    r = robots[rid]
    socketio.emit("etat_robot", {
        "id": rid,
        "online": r["online"],
        "pose": r["pose"],
        "itineraire": r["itineraire"],
        "erreurs": r["erreurs"],
    })


# ------------------------------------------------------------------
# Envoi d'un ordre au robot (SANS préfixe d'ID : connexion dédiée)
# ------------------------------------------------------------------
def envoyer_au_robot(rid, message):
    r = robots[rid]
    if not r["socket"]:
        return False
    try:
        r["socket"].sendall((message + "\n").encode())
        if (message.startswith("GO") or message.startswith("INIT")
                or message.startswith("VMAX") or message in ("STOP", "RESUME")):
            log_robot(rid, f"ORDRE -> {message}")
        return True
    except OSError:
        return False


# ------------------------------------------------------------------
# Réception TCP d'un robot
# ------------------------------------------------------------------
def traiter_message(rid, message):
    r = robots[rid]

    if message.startswith("POS"):
        parties = message.split()
        if len(parties) >= 3:
            a, b = int(parties[1]), int(parties[2])
            r["pose"] = {"type": "edge", "a": a, "b": b}
            log_robot(rid, f"POSITION {a} -> {b}")

    elif message.startswith("ARR"):
        parties = message.split()
        if len(parties) >= 2:
            n = int(parties[1])
            r["pose"] = {"type": "node", "n": n}
            r["itineraire"] = []
            log_robot(rid, f"ARRIVE AU NOEUD {n}")

    elif message.startswith("ITIN"):
        parties = message.split()[1:]
        r["itineraire"] = [int(x) for x in parties]
        log_robot(rid, f"ITINERAIRE {r['itineraire']}")

    elif message.startswith("DIRS"):
        r["dirs"] = message[5:].strip().split()

    elif message.startswith("ACK"):
        log_robot(rid, f"ACK {message[4:]}")

    elif message.startswith("ERR"):
        r["erreurs"].append(message)
        log_robot(rid, f"ERREUR {message[4:]}")

    elif message == "PING":
        pass  # battement de cœur : rien à loguer, juste rafraîchir last_seen

    else:
        log_robot(rid, f"MSG {message}")

    publier(rid)


def traiter_ligne(connexion, adresse, ligne):
    """Analyse une ligne TCP et renvoie le rid (ou None)."""
    texte = ligne.decode("utf-8", errors="replace").strip()
    if not texte:
        return None

    parties = texte.split(" ", 1)
    try:
        rid = int(parties[0])
    except ValueError:
        return None
    message = parties[1] if len(parties) > 1 else ""

    if rid not in robots:
        return None

    # Toute ligne reçue (même PING) prouve que le robot est vivant.
    with verrou:
        robots[rid]["last_seen"] = time.time()

    if message == "HELLO":
        with verrou:
            # Première fois qu'on voit HELLO sur CETTE connexion -> vraie session.
            premiere_fois = (robots[rid]["socket"] is not connexion)
            robots[rid]["socket"] = connexion
            robots[rid]["online"] = True
            if premiere_fois:
                robots[rid]["session"] += 1
                robots[rid]["itineraire"] = []
                robots[rid]["erreurs"] = []
                session = robots[rid]["session"]
            else:
                session = robots[rid]["session"]
        if premiere_fois:
            with open(os.path.join(LOG_DIR, f"robot_{rid}.log"), "a", encoding="utf-8") as f:
                f.write("=" * 70 + "\n")
                f.write(f"  SESSION N°{session} — CONNEXION depuis {adresse[0]}\n")
                f.write("=" * 70 + "\n")
            log_robot(rid, f"CONNEXION (session n°{session})")
            publier(rid)
        # sinon c'est un re-hello / battement : on n'écrit rien de plus
    else:
        traiter_message(rid, message)

    return rid


def gerer_client(connexion, adresse):
    connexion.settimeout(PERIODE_SURVEILLANCE)
    tampon = b""
    rid = None
    try:
        while True:
            try:
                donnees = connexion.recv(1024)
            except socket.timeout:
                continue            # rien reçu : la surveillance gère le délai long
            except OSError:
                break               # connexion cassée
            if not donnees:
                break               # le robot a fermé proprement la socket

            tampon += donnees
            while b"\n" in tampon:
                ligne, tampon = tampon.split(b"\n", 1)
                r = traiter_ligne(connexion, adresse, ligne)
                if r is not None:
                    rid = r
    finally:
        if rid is not None:
            changement = False
            with verrou:
                # Ne forcer "hors ligne" QUE si c'est bien CE robot qui utilisait
                # cette connexion (évite qu'une vieille socket ne débranche un
                # robot déjà reconnecté entre-temps).
                if robots[rid]["socket"] is connexion:
                    robots[rid]["socket"] = None
                    robots[rid]["online"] = False
                    changement = True
            if changement:
                separateur_session(rid)
                log_robot(rid, "DECONNEXION")
                publier(rid)
        connexion.close()


# ------------------------------------------------------------------
# Surveillance : un robot muet trop longtemps est déclaré éteint
# ------------------------------------------------------------------
def surveiller():
    while True:
        time.sleep(PERIODE_SURVEILLANCE)
        maintenant = time.time()
        deconnectes = []
        with verrou:
            for rid, r in robots.items():
                if r["online"] and (maintenant - r["last_seen"]) > TIMEOUT_ROBOT:
                    r["online"] = False
                    r["socket"] = None
                    deconnectes.append(rid)
        for rid in deconnectes:
            separateur_session(rid)
            log_robot(rid, "DECONNEXION (timeout heartbeat : plus de PING)")
            publier(rid)


def demarrer_tcp():
    serveur = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
    serveur.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
    serveur.bind(("0.0.0.0", PORT_TCP_ROBOTS))
    serveur.listen(5)
    print(f"[TCP] robots : écoute sur 0.0.0.0:{PORT_TCP_ROBOTS}")
    while True:
        connexion, adresse = serveur.accept()
        threading.Thread(target=gerer_client, args=(connexion, adresse), daemon=True).start()


# ------------------------------------------------------------------
# Routes HTTP + Socket.IO (page web)
# ------------------------------------------------------------------
@app.route("/")
def index():
    return render_template("flotte.html")


@app.route("/graph")
def graph_json():
    return jsonify(graphe())


def graphe():
    coord = {
        1: (2, 4), 2: (0, 4), 3: (0, 2), 4: (0, 0), 5: (2, 0), 6: (2, 2),
        7: (5, 0), 8: (5, 2), 9: (7, 0), 10: (7, 2), 11: (7, 4), 12: (5, 4),
    }
    voisins = {
        1: [2, 6, 12], 2: [1, 3], 3: [2, 4, 6], 4: [3, 5], 5: [4, 6, 7],
        6: [1, 3, 5, 8], 7: [5, 8, 9], 8: [6, 7, 10, 12], 9: [7, 10],
        10: [8, 9, 11], 11: [10, 12], 12: [1, 8, 11],
    }
    nodes = [{"id": i, "x": coord[i][0], "y": coord[i][1]} for i in sorted(coord)]
    edges = []
    for a in sorted(voisins):
        for b in voisins[a]:
            if b > a:
                edges.append([a, b])
    return {"nodes": nodes, "edges": edges, "start": [12, 1]}


@app.route("/log/<int:rid>")
def log_endpoint(rid):
    chemin = os.path.join(LOG_DIR, f"robot_{rid}.log")
    if not os.path.exists(chemin):
        return "Aucun log pour ce robot."
    with open(chemin, encoding="utf-8", errors="replace") as f:
        lignes = f.readlines()[-80:]
    return "<br>".join(l.strip() for l in lignes)


@socketio.on("connect")
def on_connect():
    etats = {}
    for rid, r in robots.items():
        etats[rid] = {
            "id": rid,
            "online": r["online"],
            "pose": r["pose"],
            "itineraire": r["itineraire"],
            "erreurs": r["erreurs"],
        }
    socketio.emit("snapshot", etats)


@socketio.on("go")
def on_go(donnees):
    envoyer_au_robot(int(donnees["id"]), f"GO {int(donnees['dest'])}")


@socketio.on("stop")
def on_stop(donnees):
    envoyer_au_robot(int(donnees["id"]), "STOP")


@socketio.on("resume")
def on_resume(donnees):
    envoyer_au_robot(int(donnees["id"]), "RESUME")


@socketio.on("init")
def on_init(donnees):
    envoyer_au_robot(int(donnees["id"]), f"INIT {int(donnees['a'])} {int(donnees['b'])}")


@socketio.on("vmax")
def on_vmax(donnees):
    envoyer_au_robot(int(donnees["id"]), f"VMAX {int(donnees['vitesse'])}")


# ------------------------------------------------------------------
if __name__ == "__main__":
    threading.Thread(target=demarrer_tcp, daemon=True).start()
    threading.Thread(target=surveiller, daemon=True).start()
    socketio.run(app, host="0.0.0.0", port=5000, debug=False)