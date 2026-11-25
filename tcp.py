import socket
import threading

HOTE = "192.168.4.1"   # ← ton IP robot
PORT = 80              # ← ton port

sock = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
sock.connect((HOTE, PORT))
print("✅ Connecté au robot !")
print("Tape une commande : STOP, RESUME, GO 12, BFS 8...  (quit pour sortir)\n")

# Thread qui écoute les réponses du robot en continu
def ecouter():
    while True:
        try:
            data = sock.recv(1024)
            if not data:
                print("\n[connexion fermée par le robot]")
                break
            for ligne in data.decode(errors="ignore").splitlines():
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