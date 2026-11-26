import socket
import threading

HOTE = "192.168.4.1"   # IP du robot en point d'accès
PORT = 80              # port du WiFiServer dans main.ino

sock = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
sock.connect((HOTE, PORT))
print("✅ Connecté au robot !")
print("Commandes : GO <n>, GO, INIT <a> <b>, STOP, RESUME  (quit pour sortir)\n")

# Thread qui écoute les réponses du robot en continu
def ecouter():
    tampon = ""
    while True:
        try:
            data = sock.recv(1024)
            if not data:
                print("\n[connexion fermée par le robot]")
                break
            tampon += data.decode(errors="ignore")
            # On n'affiche que les lignes complètes (un message peut arriver en deux morceaux)
            while "\n" in tampon:
                ligne, tampon = tampon.split("\n", 1)
                if ligne.strip():
                    print(f"🤖 {ligne.strip()}")
        except Exception as e:
            print(f"[écoute terminée : {e}]")
            break

threading.Thread(target=ecouter, daemon=True).start()

# Boucle principale : attend ce que tu tapes
try:
    while True:
        cmd = input("> ").strip()
        if cmd.lower() == "quit":
            break
        if cmd:
            sock.sendall((cmd + "\n").encode())
except KeyboardInterrupt:
    pass
finally:
    sock.close()
print("Fini.")