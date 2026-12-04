# ============================================================
#  ACAR — Serveur web de contrôle (pont PC <-> Robot)
#  Flask + SocketIO + connexion TCP vers le robot
#  Dépendances :  pip install flask flask-socketio
# ============================================================
import socket
import threading
import time
from flask import Flask, render_template, jsonify
from flask_socketio import SocketIO, emit

# ------------------------- CONFIG ROBOT -------------------------
ROBOT_IP   = "192.168.4.1"   # IP du robot en point d'accès
ROBOT_PORT = 80              # port du WiFiServer dans main.ino

# ------------------------- CIRCUIT ------------------------------
# Mêmes données que COORD_X / COORD_Y / VOISINS dans main.ino
COORD = {
    1: (2, 4), 2: (0, 4), 3: (0, 2), 4: (0, 0), 5: (2, 0), 6: (2, 2),
    7: (5, 0), 8: (5, 2), 9: (7, 0), 10: (7, 2), 11: (7, 4), 12: (5, 4),
}
VOISINS = {
    1: [2, 6, 12], 2: [1, 3], 3: [2, 4, 6], 4: [3, 5], 5: [4, 6, 7], 6: [1, 3, 5, 8],
    7: [5, 8, 9], 8: [6, 7, 10, 12], 9: [7, 10], 10: [8, 9, 11], 11: [10, 12], 12: [1, 8, 11],
}
# Point 0 : sur l'arête 12 -> 1 (position par défaut du robot)
POSITION_DEPART = (12, 1)

# Conversion en pixels pour la carte (x vers la droite, y vers le bas)
ECHELLE, MARGE_X, MARGE_Y = 110, 100, 80
Y_MAX = max(y for _, y in COORD.values())
NOEUDS = {n: (MARGE_X + x * ECHELLE, MARGE_Y + (Y_MAX - y) * ECHELLE)
          for n, (x, y) in COORD.items()}
ARETES = sorted({tuple(sorted((a, b))) for a, voisins in VOISINS.items() for b in voisins})
# ----------------------------------------------------------------

app = Flask(__name__)
app.config['SECRET_KEY'] = 'acar'
socketio = SocketIO(app, cors_allowed_origins="*")

sock = None          # socket TCP vers le robot
sock_lock = threading.Lock()

# Dernier état connu du robot, renvoyé à chaque page qui s'ouvre (le robot n'envoie
# sa position et sa vitesse qu'à la connexion TCP, puis seulement quand elles changent).
etat = {}            # clé -> dernier message du robot (vmax, go, itin, dirs, position, pause)
etat_lock = threading.Lock()
ORDRE_ETAT = ['vmax', 'go', 'itin', 'dirs', 'position', 'pause']  # ordre de relecture par la page
REFUS_SIMPLES = {'VMAX', 'INIT', 'GO', 'ORDRE', 'DESTINATION', 'CHEMIN'}  # ERR qui n'arrêtent pas la navigation


def memoriser(msg):
    """Met à jour l'état connu à partir d'un message du robot."""
    p = msg.split()
    if not p:
        return
    with etat_lock:
        if p[0] == 'POS':
            etat['position'] = msg
        elif p[0] == 'ARR':                       # arrivée : fin de navigation
            etat['position'] = msg
            etat.pop('go', None)
        elif p[0] == 'VMAX':
            etat['vmax'] = msg
        elif p[0] == 'ITIN':
            etat['itin'] = msg
        elif p[0] == 'DIRS':
            etat['dirs'] = msg
        elif p[0] == 'ACK' and len(p) > 1:
            if p[1] == 'GO':
                etat['go'] = msg
                etat.pop('pause', None)
            elif p[1] == 'VMAX':
                etat['vmax'] = msg
            elif p[1] == 'INIT':
                etat['position'] = msg
            elif p[1] == 'STOP':
                etat['pause'] = msg
            elif p[1] == 'RESUME':
                etat.pop('pause', None)
        elif p[0] == 'ERR' and len(p) > 1 and p[1] not in REFUS_SIMPLES:
            etat.pop('go', None)                  # pivot ou sortie ratés : navigation arrêtée


def etat_actuel():
    with etat_lock:
        return [etat[k] for k in ORDRE_ETAT if k in etat]


# ---------------- Connexion TCP au robot ----------------
def connect_robot():
    global sock
    while True:
        try:
            s = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
            s.settimeout(5)
            s.connect((ROBOT_IP, ROBOT_PORT))
            with sock_lock:
                sock = s
            with etat_lock:
                etat.clear()  # le robot a pu redémarrer : il renvoie aussitôt position et vitesse
            print("[TCP] Connecté au robot")
            socketio.emit('status', {'connected': True}, namespace='/')
            # Boucle de lecture des réponses du robot
            buf = b""
            while True:
                try:
                    data = s.recv(1024)
                    if not data:
                        break
                    buf += data
                    while b'\n' in buf:
                        line, buf = buf.split(b'\n', 1)
                        msg = line.decode('utf-8', 'ignore').strip()
                        if msg:
                            print(f"[ROBOT] {msg}")
                            memoriser(msg)
                            socketio.emit('robot_msg', {'msg': msg}, namespace='/')
                except socket.timeout:
                    continue
                except Exception:
                    break
        except Exception as e:
            print(f"[TCP] connexion échouée ({e}), nouvel essai...")
        with sock_lock:
            sock = None
        socketio.emit('status', {'connected': False}, namespace='/')
        time.sleep(3)


def send_to_robot(cmd):
    """Envoie une commande au robot (terminée par \\n)."""
    with sock_lock:
        if sock is None:
            return False
        try:
            sock.sendall((cmd + "\n").encode())
            return True
        except Exception:
            return False


# ---------------- Routes web ----------------
@app.route('/')
def index():
    return render_template('index.html')


@app.route('/graph')
def graph():
    """Envoie le circuit (noeuds, arêtes, position de départ) au navigateur."""
    nodes = [{'id': k, 'x': v[0], 'y': v[1]} for k, v in NOEUDS.items()]
    return jsonify({'nodes': nodes, 'edges': ARETES, 'start': POSITION_DEPART})


# ---------------- Événements SocketIO ----------------
@socketio.on('connect', namespace='/')
def on_connect():
    """Un navigateur ouvert après la connexion au robot reçoit tout de suite l'état actuel."""
    with sock_lock:
        connecte = sock is not None
    emit('status', {'connected': connecte})
    emit('etat', {'msgs': etat_actuel()})  # position, vitesse, itinéraire, navigation, pause


@socketio.on('cmd', namespace='/')
def on_cmd(data):
    cmd = data.get('cmd', '').strip()
    if not cmd:
        return
    if send_to_robot(cmd):
        emit('log', {'dir': 'PC -> ROBOT', 'msg': cmd}, broadcast=True)
    else:
        emit('log', {'dir': 'ERREUR', 'msg': 'Robot non connecté'}, broadcast=True)


if __name__ == '__main__':
    t = threading.Thread(target=connect_robot, daemon=True)
    t.start()
    # host=0.0.0.0 pour y accéder depuis le téléphone aussi
    socketio.run(app, host='0.0.0.0', port=5000, debug=False)