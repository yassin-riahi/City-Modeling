/*
 * ACAR – Suiveur de ligne 5 capteurs + navigation sur graphe + communication Wi-Fi
 * Uno R4 WiFi + Grove Base Shield (5 V) + Grove I2C Motor Driver V1.3 + Sharp GP2Y0A21
 *
 * Navigation (phase 4)
 *   - Circuit = graphe non orienté de 12 noeuds numérotés de 1 à 12, double sens partout.
 *   - Position du robot = arête orientée origine -> cible :
 *       surArete = true  : le robot roule sur l'arête, vers la cible ;
 *       surArete = false : le robot est arrêté au centre de la cible (après ARR).
 *   - Point 0 du sujet = sur l'arête 12 -> 1 (il n'est pas un noeud du graphe).
 *   - Itinéraire = le moins de noeuds, puis le moins de virages (demi-tour = 2 virages).
 *   - Demi-tour autorisé, toujours exécuté sur une arête (recul d'abord si le robot est sur un noeud).
 *
 * Signalisation
 *   - LED avant gauche / droite : clignotant pendant un pivot ; LED arrière : marche arrière.
 *   - Les 3 LED en warning à l'arrivée. Klaxon : bips de recul, bips aléatoires devant un obstacle.
 *
 * Protocole Wi-Fi (lignes texte terminées par \n)
 *   PC -> robot : GO [n], INIT a b, VMAX n, STOP, RESUME
 *   robot -> PC : ITIN, DIRS, POS a b, ARR n, VMAX n, ACK ..., ERR ...
 */

#include "Grove_I2C_Motor_Driver.h"
#include <SharpIR.h>
#include <WiFiS3.h>

// ===================== Matériel =====================
#define ADRESSE_I2C_DRIVER 0x0F
const int PINS_CAPTEURS[5] = { 2, 5, 6, 7, 8 };  // G2, G1, C, D1, D2 (vu depuis la voiture)
SharpIR sharp(SharpIR::GP2Y0A21YK0F, A0);
const int LED_GAUCHE = 3, LED_DROITE = 9, LED_ARRIERE = 10;
const int BUZZER_PIN = 4;  // base du transistor NPN (via résistance 1 kΩ)

// Bits de l'état capteurs (1 = noir). Préfixe BIT_ : D1/D2 sont déjà des noms de broches sur l'Uno R4.
const byte BIT_G2 = 0b10000, BIT_G1 = 0b01000, BIT_C = 0b00100, BIT_D1 = 0b00010, BIT_D2 = 0b00001;
const int VALEUR_NOIR = 1;

// ===================== Vitesses (-100..100) =====================
// Vitesse max réglable depuis le PC (VMAX n, robot à l'arrêt). Les valeurs de référence
// ci-dessous sont celles réglées à VITESSE_MAX_DEFAUT ; appliquerVitesseMax() en déduit les valeurs courantes.
const int VITESSE_MAX_DEFAUT = 40;
const int VITESSE_MAX_MIN = 20, VITESSE_MAX_LIMITE = 80;
const int VITESSE_INTERSECTION = 10;                           // avance au centre et recul (fixe)
const int ECART_VITESSE_ROUES_REF[5] = { 0, 25, 55, 80, 95 };  // réduction roue côté ligne selon |écart|, à 40

// ===================== Suivi de ligne =====================
const unsigned long DELAI_PERTE_LIGNE = 1000;       // ms sans ligne avant arrêt
const unsigned long INTERVALLE_RENVOI_ORDRE = 200;  // ms : renvoi périodique (le driver peut perdre un ordre)

// ===================== Intersection =====================
// Durées de référence à VITESSE_MAX_DEFAUT : ce sont en fait des distances, donc elles
// sont divisées par 2 quand la vitesse double (voir appliquerVitesseMax)
const unsigned long FENETRE_INTERSECTION_REF = 90;        // ms : écart max entre G2 (ou D2) et C
const unsigned long DELAI_IGNORE_INTERSECTION_REF = 400;  // ms : pas de détection juste après un virage
const unsigned long TIMEOUT_TRAVERSEE_REF = 500;          // ms max à ignorer les branches en passant tout droit

// Centrage sur le noeud (avance lente) avant un virage, un demi-tour ou l'arrivée
const unsigned long VITESSE_LENTE_MM_S = 100;           // vitesse réelle à VITESSE_INTERSECTION
const unsigned long DISTANCE_CENTRAGE_MM = 130;         // barrette -> centre de rotation
const unsigned long DISTANCE_LECTURE_BRANCHES_MM = 40;  // on relève les branches sur cette distance
const unsigned long DUREE_LECTURE_BRANCHES = DISTANCE_LECTURE_BRANCHES_MM * 1000 / VITESSE_LENTE_MM_S;
const unsigned long DUREE_ARRET = 200;                  // ms d'immobilisation avant une manœuvre
// Au-dessus de VITESSE_MAX_DEFAUT, l'élan fait dépasser le centre du noeud. Pour chaque point de vitesse en plus :
const unsigned long DUREE_FREIN_MS_PAR_POINT = 3;  // contre-impulsion de freinage (ms) dès la détection
const unsigned long GLISSEMENT_MM_PAR_POINT = 1;   // glissement restant (mm), retiré de l'avance de centrage

// ===================== Pivot et demi-tour =====================
const int VITESSE_PIVOT = 60;
const int VITESSE_PIVOT_DEMARRAGE = 70;  // coup de démarrage (frottements 4WD)
const unsigned long DUREE_DEMARRAGE_PIVOT = 80;
const unsigned long DUREE_PIVOT_MIN = 200;  // pivot 90° : évite de reprendre la ligne tout droit
const unsigned long TIMEOUT_PIVOT = 2500;
const unsigned long DUREE_DEMI_TOUR_MIN = 600;  // demi-tour : ignore la ligne au début du pivot
const unsigned long TIMEOUT_DEMI_TOUR = 5000;
const unsigned long DISTANCE_RECUL_MM = 250;  // recul depuis un noeud pour revenir sur l'arête
const unsigned long DUREE_RECUL = DISTANCE_RECUL_MM * 1000 / VITESSE_LENTE_MM_S;
const unsigned long DISTANCE_MARGE_RECUL_MM = 60;  // recul en plus une fois la branche gauche repassée par G2
const unsigned long DUREE_MARGE_RECUL = DISTANCE_MARGE_RECUL_MM * 1000 / VITESSE_LENTE_MM_S;
const unsigned long TIMEOUT_RECUL = 3 * DUREE_RECUL;  // branche gauche jamais repassée : abandon

// ===================== Obstacle =====================
const int SEUIL_ARRET = 40;              // cm
const int SEUIL_REPART = 25;             // cm (hystérésis)
const unsigned long PERIODE_SHARP = 20;  // ms
const int NB_MESURES_POUR_ARRET = 4;     // 4 × 50 ms = 200 ms de confirmation

// ===================== Signalisation =====================
const unsigned long PERIODE_CLIGNO = 150;     // demi-période ON/OFF du clignotement
const unsigned long PERIODE_BIP_RECUL = 300;  // demi-période des bips de marche arrière

// ===================== Graphe du circuit =====================
#define NB_NOEUDS 13  // noeuds 1..12, case 0 inutilisée
#define MAX_VOISINS 4
#define NB_ETATS (NB_NOEUDS * MAX_VOISINS)  // état = arête orientée (u -> v)
#define AUCUN -1

// Coordonnées des noeuds (noeud 4 à l'origine, unité = côté de carré). À remplacer par celles du vrai circuit.
const int COORD_X[NB_NOEUDS] = { 0, 2, 0, 0, 0, 2, 2, 5, 5, 7, 7, 7, 5 };
const int COORD_Y[NB_NOEUDS] = { 0, 4, 4, 2, 0, 0, 2, 0, 2, 0, 2, 4, 4 };

// Voisins de chaque noeud (arêtes du graphe, double sens). AUCUN = pas de voisin.
const int VOISINS[NB_NOEUDS][MAX_VOISINS] = {
  { AUCUN, AUCUN, AUCUN, AUCUN },  // 0 : pas un noeud (le point 0 est sur l'arête 12 - 1)
  { 2, 6, 12, AUCUN },             // 1
  { 1, 3, AUCUN, AUCUN },          // 2
  { 2, 4, 6, AUCUN },              // 3
  { 3, 5, AUCUN, AUCUN },          // 4
  { 4, 6, 7, AUCUN },              // 5
  { 1, 3, 5, 8 },                  // 6
  { 5, 8, 9, AUCUN },              // 7
  { 6, 7, 10, 12 },                // 8
  { 7, 10, AUCUN, AUCUN },         // 9
  { 8, 9, 11, AUCUN },             // 10
  { 10, 12, AUCUN, AUCUN },        // 11
  { 1, 8, 11, AUCUN },             // 12
};

// Départ et arrivée réglables dans le code
const int DEPART_ORIGINE = 12;  // point 0 : sur l'arête 12 -> 1, en direction du noeud 1
const int DEPART_CIBLE = 1;
const int ARRIVEE_PAR_DEFAUT = 5;  // destination de « GO » sans numéro

// Directions / actions (GAUCHE et DROITE servent aussi de sens de pivot)
const int GAUCHE = -1, TOUT_DROIT = 0, DROITE = 1, DEMI_TOUR = 2, AUCUNE_ACTION = 3, ARRIVEE = 4;
const long COUT_NOEUD = 100;  // 1 noeud pèse plus que tous les virages possibles

// ===================== Wi-Fi =====================
#define ID_VOITURE 1 
#define HAS_BUZZER true
#define HAS_LEDS true

const char *SSID_AP = "ACAR-Robot";
const char *PASS_AP = "acarpass123";  // >= 8 caractères
const char *IP_SERVEUR   = "192.168.137.1"; // IP FIXE du PC serveur
const int   PORT_SERVEUR = 8000;

WiFiClient pc;                 // connexion SORTANTE vers le PC
String tamponReception = "";

void gererConnexion() {
  // 1) Reconnexion automatique au réseau et au PC
  if (WiFi.status() != WL_CONNECTED) {
    WiFi.begin(SSID_RESEAU, PASS_RESEAU);
    delay(2000);
    return;   // on réessaiera au prochain tour de loop()
  }

  if (!pc || !pc.connected()) {
    pc.stop();
    if (pc.connect(IP_SERVEUR, PORT_SERVEUR)) {
      Serial.println(">>> Connecté au PC !");
      pc.print(ID_VOITURE);
      pc.println(" HELLO");          // la voiture se présente
    } else {
      Serial.println("Échec connexion PC, nouvel essai...");
    }
    return;
  }

  // 2) Lecture des commandes (lignes terminées par \n)
  while (pc.available()) {
    char c = pc.read();
    if (c == '\n') {
      // ⚠️ remplace ce qui suit par ton nom réel de fonction SI différent
      // ex. traiterLigne(tamponReception);
      tamponReception = "";
    } else {
      tamponReception += c;
    }
  }
}


// Heartbeat / reconnexion
const unsigned long PERIODE_HEARTBEAT = 2000;  // envoi périodique de l'état
unsigned long dernierHeartbeat = 0;
unsigned long dernierEssaiCo = 0;
const unsigned long INTERVALLE_RECONNEXION = 3000;


// WiFiServer serveur(80);
// WiFiClient pc;
// String tamponReception = "";

// ===================== État =====================
// Position
int noeudOrigine = DEPART_ORIGINE;
int noeudCible = DEPART_CIBLE;
bool surArete = true;

// Itinéraire (calculé au GO)
int chemin[NB_ETATS];   // noeuds à atteindre, dans l'ordre (le dernier = destination)
int actions[NB_ETATS];  // action à chaque noeud du chemin (ARRIVEE pour le dernier)
int longueurChemin = 0;
int indexChemin = 0;       // prochain noeud à atteindre dans chemin[]
int departChemin = AUCUN;  // noeud quitté au départ (affichage et position)
int actionDepart = AUCUNE_ACTION;
bool navigationEnCours = false;  // le robot attend un GO

// Vitesse courante et valeurs qui en dépendent (calculées par appliquerVitesseMax)
int vitesseMax = VITESSE_MAX_DEFAUT;
int vitesseRecherche;
int ecartVitesseRoues[5];
unsigned long fenetreIntersection, delaiIgnoreIntersection, timeoutTraversee;
unsigned long dureeFrein, dureeAvanceCentrage;  // arrêt au centre du noeud (virage, arrivée)

// Suivi de ligne
const int ORDRE_ARRET = 100, ORDRE_RECHERCHE = 50, ORDRE_AUCUN = -999;
int ordreMoteurPrecedent = ORDRE_AUCUN;
unsigned long horodatageOrdre = 0;
int positionLigne = 0;  // -4 (gauche) .. +4 (droite)
unsigned long derniereDetectionLigne = 0;

// Intersection
unsigned long horodatageG2 = 0, horodatageC = 0, horodatageD2 = 0;  // dernier passage sur le noir
unsigned long horodatageFinVirage = 0;
bool enTraversee = false;  // noeud « tout droit » en cours de traversée
unsigned long debutTraversee = 0;

// Arrêts
bool obstacle = false;  // arrêt dû au Sharp
bool enPause = false;   // arrêt demandé par STOP
bool enManoeuvre = false;  // commandes reçues pendant une manœuvre bloquante (GO y est refusé)
unsigned long horodatageSharp = 0;
int compteurProche = 0;  // mesures consécutives < SEUIL_ARRET

// Signalisation
unsigned long dernierClignoG = 0, dernierClignoD = 0, dernierClignoA = 0, dernierClignoT = 0;
bool warningEtat = false;      // état commun des 3 LED pendant le warning
bool arriveeSignalee = false;  // arrivée atteinte : warning jusqu'au prochain GO
bool bipObstacleOn = false;    // état courant du klaxon devant un obstacle
unsigned long prochainBip = 0; // date du prochain changement d'état du klaxon

// ===================== Moteurs =====================
void appliquerVitessesMoteurs(int gauche, int droite) {
  Motor.speed(MOTOR1, constrain(droite, -100, 100));  // MOTOR1 = droite
  Motor.speed(MOTOR2, constrain(gauche, -100, 100));  // MOTOR2 = gauche
}

void arreterMoteurs() {
  Motor.stop(MOTOR1);
  Motor.stop(MOTOR2);
}

// sens GAUCHE (-1) ou DROITE (+1)
void pivoter(int sens, int vitesse) {
  appliquerVitessesMoteurs(sens * vitesse, -sens * vitesse);
}

// Renvoie l'ordre courant toutes les INTERVALLE_RENVOI_ORDRE ms
void renvoyerSiBesoin(int gauche, int droite, unsigned long &dernierEnvoi) {
  if (millis() - dernierEnvoi >= INTERVALLE_RENVOI_ORDRE) {
    appliquerVitessesMoteurs(gauche, droite);
    dernierEnvoi = millis();
  }
}

// ===================== Vitesse réglable =====================
// Recalcule tout ce qui dépend de la vitesse max (v entre VITESSE_MAX_MIN et VITESSE_MAX_LIMITE) :
//  - recherche = 80 % de v ;
//  - réduction des roues proportionnelle à v (même géométrie de virage à toutes les vitesses) ;
//  - durées inversement proportionnelles à v (elles représentent des distances parcourues) ;
//  - au-dessus de VITESSE_MAX_DEFAUT : freinage plus long et avance de centrage plus courte.
// À v <= VITESSE_MAX_DEFAUT, l'arrêt au noeud est inchangé (pas de frein, centrage de 130 mm).
void appliquerVitesseMax(int v) {
  vitesseMax = v;
  vitesseRecherche = v * 8 / 10;
  for (int i = 0; i < 5; i++)
    ecartVitesseRoues[i] = (ECART_VITESSE_ROUES_REF[i] * v + VITESSE_MAX_DEFAUT / 2) / VITESSE_MAX_DEFAUT;
  fenetreIntersection = FENETRE_INTERSECTION_REF * VITESSE_MAX_DEFAUT / v;
  delaiIgnoreIntersection = DELAI_IGNORE_INTERSECTION_REF * VITESSE_MAX_DEFAUT / v;
  timeoutTraversee = TIMEOUT_TRAVERSEE_REF * VITESSE_MAX_DEFAUT / v;

  unsigned long exces = (v > VITESSE_MAX_DEFAUT) ? v - VITESSE_MAX_DEFAUT : 0;
  dureeFrein = exces * DUREE_FREIN_MS_PAR_POINT;
  unsigned long glissement = min(exces * GLISSEMENT_MM_PAR_POINT, DISTANCE_CENTRAGE_MM - DISTANCE_LECTURE_BRANCHES_MM);
  dureeAvanceCentrage = (DISTANCE_CENTRAGE_MM - glissement) * 1000 / VITESSE_LENTE_MM_S;  // au moins la lecture des branches
}

// ===================== Signalisation (LED, klaxon) =====================
// Inverse une LED toutes les PERIODE_CLIGNO ms (dernier = horodatage propre à cette LED)
void clignoter(int led, unsigned long &dernier) {
  if (millis() - dernier >= PERIODE_CLIGNO) {
    dernier = millis();
    digitalWrite(led, !digitalRead(led));
  }
}

// Les 3 LED ensemble, même état (warning à l'arrivée)
void warning() {
  if (millis() - dernierClignoT >= PERIODE_CLIGNO) {
    dernierClignoT = millis();
    warningEtat = !warningEtat;
    digitalWrite(LED_GAUCHE, warningEtat);
    digitalWrite(LED_DROITE, warningEtat);
    digitalWrite(LED_ARRIERE, warningEtat);
  }
}

void eteindreToutesLesLed() {
  digitalWrite(LED_GAUCHE, LOW);
  digitalWrite(LED_DROITE, LOW);
  digitalWrite(LED_ARRIERE, LOW);
  warningEtat = false;
}

// Bips de durées aléatoires tant qu'un obstacle est présent (appelé à chaque loop)
void bipObstacleAleatoire() {
  if (!obstacle || millis() < prochainBip) return;

  bipObstacleOn = !bipObstacleOn;
  digitalWrite(BUZZER_PIN, bipObstacleOn ? HIGH : LOW);
  prochainBip = millis() + (bipObstacleOn ? random(60, 180)     // bip
                                          : random(120, 550));  // silence
}

// ===================== Capteurs =====================
byte lireCapteursBruts() {
  byte etat = 0;
  for (int i = 0; i < 5; i++)
    etat = (etat << 1) | (digitalRead(PINS_CAPTEURS[i]) == VALEUR_NOIR);
  return etat;
}

// Deux lectures identiques à 2 ms d'écart, sinon 0xFF (lecture douteuse)
byte lireCapteursConfirmes() {
  byte a = lireCapteursBruts();
  delay(2);
  byte b = lireCapteursBruts();
  return (a == b) ? a : 0xFF;
}

// Moyenne pondérée des capteurs actifs : -4..+4
int calculerPositionLigne(byte etat) {
  const int POIDS[5] = { -4, -2, 0, 2, 4 };
  int somme = 0, nombre = 0;
  for (int i = 0; i < 5; i++)
    if (etat & (1 << (4 - i))) {
      somme += POIDS[i];
      nombre++;
    }
  return nombre ? somme / nombre : 0;
}

// Médiane de 5 mesures : rejette les pics isolés (haut ou bas)
int lireDistance() {
  const int N = 5;
  int e[N];
  for (int i = 0; i < N; i++) e[i] = sharp.getDistance();

  for (int i = 1; i < N; i++) {  // tri par insertion
    int v = e[i], j = i - 1;
    while (j >= 0 && e[j] > v) {
      e[j + 1] = e[j];
      j--;
    }
    e[j + 1] = v;
  }
  return e[N / 2];
}

// ===================== Graphe : outils =====================
bool estNoeud(int n) {
  return n >= 1 && n < NB_NOEUDS;
}

// Indice de l'état « arête u -> v », ou AUCUN si u et v ne sont pas voisins
int indiceEtat(int u, int v) {
  if (!estNoeud(u)) return AUCUN;
  for (int k = 0; k < MAX_VOISINS; k++)
    if (VOISINS[u][k] == v && v != AUCUN) return u * MAX_VOISINS + k;
  return AUCUN;
}

int origineEtat(int s) {
  return s / MAX_VOISINS;
}
int cibleEtat(int s) {
  return VOISINS[s / MAX_VOISINS][s % MAX_VOISINS];
}

// Direction à prendre en « courant » pour aller vers « suivant », en arrivant de « precedent ».
// Produit vectoriel : gauche / droite. S'il est nul, produit scalaire : tout droit / demi-tour.
int directionAuNoeud(int precedent, int courant, int suivant) {
  long ax = COORD_X[courant] - COORD_X[precedent];
  long ay = COORD_Y[courant] - COORD_Y[precedent];
  long bx = COORD_X[suivant] - COORD_X[courant];
  long by = COORD_Y[suivant] - COORD_Y[courant];

  long vectoriel = ax * by - ay * bx;
  if (vectoriel > 0) return GAUCHE;
  if (vectoriel < 0) return DROITE;
  return (ax * bx + ay * by >= 0) ? TOUT_DROIT : DEMI_TOUR;
}

int coutVirage(int direction) {
  if (direction == TOUT_DROIT) return 0;
  if (direction == DEMI_TOUR) return 2;
  return 1;
}

// ===================== Calcul de l'itinéraire =====================
// Dijkstra sur les arêtes orientées. Coût = noeuds * COUT_NOEUD + virages :
// le moins de noeuds d'abord, puis le moins de virages. Part de la position actuelle.
bool calculerItineraire(int destination) {
  long coutEtat[NB_ETATS];
  int parent[NB_ETATS];
  bool fige[NB_ETATS];
  for (int i = 0; i < NB_ETATS; i++) {
    coutEtat[i] = -1;
    parent[i] = AUCUN;
    fige[i] = false;
  }

  int etatInitial = indiceEtat(noeudOrigine, noeudCible);
  int etatInverse = indiceEtat(noeudCible, noeudOrigine);
  if (etatInitial == AUCUN) return false;

  if (surArete) {
    coutEtat[etatInitial] = COUT_NOEUD;                          // continuer vers la cible
    coutEtat[etatInverse] = COUT_NOEUD + coutVirage(DEMI_TOUR);  // demi-tour sur l'arête
  } else {
    coutEtat[etatInitial] = 0;  // déjà au centre de la cible
  }

  int etatFinal = AUCUN;
  while (true) {
    // État non figé le moins coûteux
    int s = AUCUN;
    for (int i = 0; i < NB_ETATS; i++)
      if (coutEtat[i] >= 0 && !fige[i] && (s == AUCUN || coutEtat[i] < coutEtat[s])) s = i;
    if (s == AUCUN) break;
    fige[s] = true;

    int u = origineEtat(s), v = cibleEtat(s);
    if (v == destination) {
      etatFinal = s;
      break;
    }

    for (int k = 0; k < MAX_VOISINS; k++) {
      int w = VOISINS[v][k];
      if (w == AUCUN) continue;
      int t = v * MAX_VOISINS + k;
      long c = coutEtat[s] + COUT_NOEUD + coutVirage(directionAuNoeud(u, v, w));
      if (!fige[t] && (coutEtat[t] < 0 || c < coutEtat[t])) {
        coutEtat[t] = c;
        parent[t] = s;
      }
    }
  }
  if (etatFinal == AUCUN) return false;

  // Remontée des parents : pile[n-1] = premier état, pile[0] = état final
  int pile[NB_ETATS];
  int n = 0;
  for (int s = etatFinal; s != AUCUN; s = parent[s]) pile[n++] = s;

  int debut;  // indice (dans pile) du premier noeud à atteindre
  if (surArete) {
    actionDepart = (pile[n - 1] == etatInverse) ? DEMI_TOUR : AUCUNE_ACTION;
    departChemin = origineEtat(pile[n - 1]);
    debut = n - 1;
  } else {
    actionDepart = directionAuNoeud(noeudOrigine, noeudCible, cibleEtat(pile[n - 2]));
    departChemin = noeudCible;
    debut = n - 2;
  }

  longueurChemin = 0;
  for (int i = debut; i >= 0; i--) {
    int u = origineEtat(pile[i]), v = cibleEtat(pile[i]);
    chemin[longueurChemin] = v;
    actions[longueurChemin] = (i > 0) ? directionAuNoeud(u, v, cibleEtat(pile[i - 1])) : ARRIVEE;
    longueurChemin++;
  }
  indexChemin = 0;
  return true;
}

// ===================== Wi-Fi : envoi =====================
void envoyer(const String &msg) {
  if (pc && pc.connected()) {
    pc.println(msg);
    pc.flush();
  }
}

void envoyerPosition() {
  if (surArete) envoyer("POS " + String(noeudOrigine) + " " + String(noeudCible));
  else envoyer("ARR " + String(noeudCible));
}

char lettreAction(int action) {
  switch (action) {
    case GAUCHE: return 'G';
    case DROITE: return 'D';
    case TOUT_DROIT: return 'T';
    case DEMI_TOUR: return 'U';
    case ARRIVEE: return 'A';
    default: return '-';
  }
}

void envoyerItineraire() {
  String noeuds = "ITIN " + String(departChemin);
  String dirs = "DIRS ";
  dirs += lettreAction(actionDepart);
  for (int i = 0; i < longueurChemin; i++) {
    noeuds += " " + String(chemin[i]);
    dirs += " ";
    dirs += lettreAction(actions[i]);
  }
  envoyer(noeuds);
  envoyer(dirs);
}

// ===================== Détection d'intersection =====================
bool vuRecemment(unsigned long h, unsigned long maintenant) {
  return h && maintenant - h < fenetreIntersection;
}

// Branche = capteur extrême (G2/D2) + C sur le noir à moins de fenetreIntersection d'écart.
// Impossible par simple dérive : G2 et C sont à 65 mm, le ruban fait 19 mm.
// gauche / droite : branches vues (valides seulement si la fonction renvoie vrai).
bool detecteIntersection(byte etat, bool &gauche, bool &droite) {
  unsigned long maintenant = millis();
  if (horodatageFinVirage && maintenant - horodatageFinVirage < delaiIgnoreIntersection)
    return false;

  if (etat & BIT_G2) horodatageG2 = maintenant;
  if (etat & BIT_C) horodatageC = maintenant;
  if (etat & BIT_D2) horodatageD2 = maintenant;

  gauche = vuRecemment(horodatageG2, maintenant) && vuRecemment(horodatageC, maintenant);
  droite = vuRecemment(horodatageD2, maintenant) && vuRecemment(horodatageC, maintenant);
  return gauche || droite;
}

// Ajoute les branches visibles sous G2 / D2 à celles déjà relevées
void releverBranches(byte etat, bool &gauche, bool &droite) {
  if (etat == 0xFF) return;
  if (etat & BIT_G2) gauche = true;
  if (etat & BIT_D2) droite = true;
}

// ===================== Manœuvres =====================
// Les manœuvres sont des boucles bloquantes : elles appellent gererInterruptions() à chaque tour
// pour rester à l'écoute du Wi-Fi (STOP / RESUME) et, en marche avant, du Sharp (obstacle).

// Traite le Wi-Fi, et le Sharp si avecObstacle (mouvement vers l'avant : le Sharp regarde devant ;
// pendant un recul ou un pivot, il ne voit pas la direction du mouvement).
// En cas de STOP ou d'obstacle : arrêt des moteurs, puis attente jusqu'à la fin de l'interruption.
// Renvoie la durée de l'arrêt en ms (0 si pas d'arrêt), pour que la manœuvre décale son chronomètre
// et renvoie son ordre moteur.
unsigned long gererInterruptions(bool avecObstacle) {
  enManoeuvre = true;
  gererWifi();
  if (avecObstacle) gererObstacle();

  unsigned long debutArret = millis();
  bool interrompue = (avecObstacle && obstacle) || enPause;
  if (interrompue) {
    arreterMoteurs();
    if (!obstacle) digitalWrite(BUZZER_PIN, LOW);  // STOP pendant un bip de recul : silence
    while ((avecObstacle && obstacle) || enPause) {
      gererWifi();
      if (avecObstacle) {
        gererObstacle();
        bipObstacleAleatoire();
      }
      delay(5);
    }
  }
  enManoeuvre = false;
  return interrompue ? millis() - debutArret : 0;
}

// Avance jusqu'au centre du carrefour en relevant les sorties présentes :
// 1. au-dessus de 40, brève marche arrière pour casser l'élan (sinon la voiture dépasse le noeud) ;
// 2. avance lente sur la distance de centrage restante.
void avancerAuCentre(bool &gauche, bool &droite) {
  if (dureeFrein > 0) {
    appliquerVitessesMoteurs(-vitesseMax / 2, -vitesseMax / 2);
    unsigned long debutFrein = millis();
    while (millis() - debutFrein < dureeFrein) {  // la barrette continue de glisser sur les branches
      releverBranches(lireCapteursConfirmes(), gauche, droite);
      if (gererInterruptions(true)) break;  // arrêt complet : l'élan est déjà cassé, fin du freinage
      delay(3);
    }
  }

  appliquerVitessesMoteurs(VITESSE_INTERSECTION, VITESSE_INTERSECTION);
  unsigned long debut = millis(), dernierEnvoi = debut;

  while (millis() - debut < dureeAvanceCentrage) {
    byte e = lireCapteursConfirmes();
    if (millis() - debut < DUREE_LECTURE_BRANCHES) releverBranches(e, gauche, droite);  // branche de l'autre côté (T, croix)
    renvoyerSiBesoin(VITESSE_INTERSECTION, VITESSE_INTERSECTION, dernierEnvoi);

    unsigned long arret = gererInterruptions(true);
    if (arret) {  // reprise : le temps d'arrêt ne compte pas dans l'avance
      debut += arret;
      appliquerVitessesMoteurs(VITESSE_INTERSECTION, VITESSE_INTERSECTION);
      dernierEnvoi = millis();
    }
    delay(3);
  }
}

// Recul lent en ligne droite, avec bips et LED arrière clignotante (marche arrière), pendant au moins dureeMin.
// passerBrancheGauche : le noeud a une branche à gauche. Le demi-tour pivote à gauche et la barrette décrit
// un cercle de DISTANCE_CENTRAGE_MM autour du centre de rotation : tant qu'elle n'a pas repassé cette branche,
// le pivot la croiserait. Le recul continue donc jusqu'à voir G2 passer sur la branche, plus une marge.
// Retourne faux si la branche n'est pas repassée avant TIMEOUT_RECUL.
bool reculerAvecBip(unsigned long dureeMin, bool passerBrancheGauche) {
  appliquerVitessesMoteurs(-VITESSE_INTERSECTION, -VITESSE_INTERSECTION);
  unsigned long debut = millis(), dernierEnvoi = debut, dernierBip = 0;
  bool bipOn = false;
  bool brancheSousG2 = false, branchePassee = !passerBrancheGauche;
  unsigned long reculAuPassage = 0;  // ms de recul (hors arrêts) quand G2 a quitté la branche
  bool reussi = true;
  digitalWrite(LED_ARRIERE, LOW);

  while (true) {
    unsigned long ecoule = millis() - debut;  // durée de recul, arrêts exclus (debut est décalé)
    if (ecoule >= dureeMin && branchePassee && ecoule - reculAuPassage >= DUREE_MARGE_RECUL) break;
    if (ecoule >= TIMEOUT_RECUL) {
      reussi = false;
      break;
    }

    byte e = lireCapteursConfirmes();
    if (e != 0xFF && !branchePassee) {
      if (e & BIT_G2) brancheSousG2 = true;
      else if (brancheSousG2) {  // G2 vient de quitter la branche : la barrette est repassée derrière le noeud
        branchePassee = true;
        reculAuPassage = ecoule;
      }
    }

    renvoyerSiBesoin(-VITESSE_INTERSECTION, -VITESSE_INTERSECTION, dernierEnvoi);
    if (millis() - dernierBip >= PERIODE_BIP_RECUL) {
      dernierBip = millis();
      bipOn = !bipOn;
      digitalWrite(BUZZER_PIN, bipOn ? HIGH : LOW);
    }
    clignoter(LED_ARRIERE, dernierClignoA);

    unsigned long arret = gererInterruptions(false);
    if (arret) {  // reprise : le temps d'arrêt ne compte pas dans le recul
      debut += arret;
      bipOn = false;
      appliquerVitessesMoteurs(-VITESSE_INTERSECTION, -VITESSE_INTERSECTION);
      dernierEnvoi = millis();
    }
    delay(3);
  }
  arreterMoteurs();
  digitalWrite(BUZZER_PIN, LOW);
  digitalWrite(LED_ARRIERE, LOW);
  return reussi;
}

// Le noeud où se trouve le robot (noeudCible, atteint depuis noeudOrigine) a-t-il une branche à gauche ?
bool brancheAGaucheAuNoeud() {
  for (int k = 0; k < MAX_VOISINS; k++) {
    int v = VOISINS[noeudCible][k];
    if (v != AUCUN && v != noeudOrigine && directionAuNoeud(noeudOrigine, noeudCible, v) == GAUCHE) return true;
  }
  return false;
}

// Pivot sur place jusqu'à ce que C quitte la ligne puis en retrouve une, clignotant du côté du pivot.
// Retourne faux si aucune ligne n'est retrouvée avant le timeout.
bool pivoterJusquALigne(int sens, unsigned long dureeMin, unsigned long timeout) {
  int led = (sens == GAUCHE) ? LED_GAUCHE : LED_DROITE;
  unsigned long &dernierCligno = (sens == GAUCHE) ? dernierClignoG : dernierClignoD;
  digitalWrite(led, LOW);

  unsigned long debut = millis();
  pivoter(sens, VITESSE_PIVOT_DEMARRAGE);
  delay(DUREE_DEMARRAGE_PIVOT);
  pivoter(sens, VITESSE_PIVOT);
  unsigned long dernierEnvoi = millis();
  bool ligneQuittee = false, ligneTrouvee = false;

  while (millis() - debut < timeout) {
    byte e = lireCapteursConfirmes();
    if (e != 0xFF) {
      bool centreSurNoir = (e & BIT_C) != 0;
      if (!centreSurNoir) ligneQuittee = true;
      if (ligneQuittee && centreSurNoir && millis() - debut >= dureeMin) {
        ligneTrouvee = true;
        break;
      }
    }
    clignoter(led, dernierCligno);
    renvoyerSiBesoin(sens * VITESSE_PIVOT, -sens * VITESSE_PIVOT, dernierEnvoi);

    unsigned long arret = gererInterruptions(false);
    if (arret) {  // reprise : nouveau coup de démarrage, le temps d'arrêt ne compte pas
      debut += arret;
      pivoter(sens, VITESSE_PIVOT_DEMARRAGE);
      delay(DUREE_DEMARRAGE_PIVOT);
      pivoter(sens, VITESSE_PIVOT);
      dernierEnvoi = millis();
    }
    delay(3);
  }
  arreterMoteurs();
  digitalWrite(led, LOW);
  delay(100);
  return ligneTrouvee;
}

// Exécute une action. depuisNoeud = robot arrêté au centre d'un noeud.
// Un demi-tour se fait toujours sur une arête : depuis un noeud, on recule d'abord.
bool executerAction(int action, bool depuisNoeud) {
  if (action == DEMI_TOUR) {
    if (depuisNoeud) {
      if (!reculerAvecBip(DUREE_RECUL, brancheAGaucheAuNoeud())) return false;
      delay(DUREE_ARRET);
    }
    return pivoterJusquALigne(GAUCHE, DUREE_DEMI_TOUR_MIN, TIMEOUT_DEMI_TOUR);
  }
  if (action == GAUCHE || action == DROITE)
    return pivoterJusquALigne(action, DUREE_PIVOT_MIN, TIMEOUT_PIVOT);
  return true;  // TOUT_DROIT ou AUCUNE_ACTION
}

// Le suivi repart d'un ordre neuf, sans faux « ligne perdue »
void relancerSuivi() {
  ordreMoteurPrecedent = ORDRE_AUCUN;
  derniereDetectionLigne = millis();
}

// Remise à zéro du suivi après une manœuvre
void reinitialiserApresVirage() {
  positionLigne = 0;
  derniereDetectionLigne = millis();
  ordreMoteurPrecedent = ORDRE_AUCUN;
  horodatageOrdre = 0;
  horodatageG2 = horodatageC = horodatageD2 = 0;
  horodatageFinVirage = millis();
  enTraversee = false;
}

// ===================== Position =====================
void placerSurArete(int origine, int cible) {
  noeudOrigine = origine;
  noeudCible = cible;
  surArete = true;
}

// Noeud chemin[indexChemin] atteint : le robot repart vers le suivant
void passerAuNoeudSuivant() {
  int noeud = chemin[indexChemin];
  indexChemin++;
  placerSurArete(noeud, chemin[indexChemin]);
}

// ===================== Navigation =====================
void arreterNavigation(const String &raison) {
  navigationEnCours = false;
  arreterMoteurs();
  envoyer("ERR " + raison);
}

// Quitte le point de départ : action de départ, puis le robot roule vers chemin[0]
void quitterDepart() {
  if (!executerAction(actionDepart, !surArete)) {
    arreterNavigation("PIVOT AU DEPART");
    return;
  }
  placerSurArete(departChemin, chemin[0]);
  envoyerPosition();
  reinitialiserApresVirage();
}

void demarrerNavigation(int destination) {
  if (!estNoeud(destination)) {
    envoyer("ERR DESTINATION " + String(destination));
    return;
  }
  if (!surArete && destination == noeudCible) {  // déjà sur place
    envoyer("ARR " + String(destination));
    return;
  }
  if (!calculerItineraire(destination)) {
    envoyer("ERR CHEMIN " + String(destination));
    return;
  }
  arriveeSignalee = false;  // fin du warning d'arrivée
  eteindreToutesLesLed();
  envoyer("ACK GO " + String(destination));
  envoyerItineraire();
  navigationEnCours = true;
  enPause = false;
  quitterDepart();
}

// Noeud traversé tout droit : pas d'arrêt, le suivi continue à pleine vitesse.
// Pendant la traversée, suivreLigne() ignore les lectures où une branche est visible.
void traverserToutDroit() {
  passerAuNoeudSuivant();
  enTraversee = true;
  debutTraversee = millis();
  horodatageG2 = horodatageC = horodatageD2 = 0;
  horodatageFinVirage = millis();  // pas de nouvelle détection pendant delaiIgnoreIntersection
  envoyerPosition();
}

// Intersection détectée (gauche / droite = branches déjà vues) : tout droit = traversée sans arrêt ;
// sinon avance au centre, arrêt, puis action prévue au noeud (virage, demi-tour ou arrivée)
void traiterIntersection(bool gauche, bool droite) {
  if (actions[indexChemin] == TOUT_DROIT) {
    traverserToutDroit();
    return;
  }

  avancerAuCentre(gauche, droite);
  arreterMoteurs();
  delay(DUREE_ARRET);

  int noeud = chemin[indexChemin];  // = noeudCible
  int action = actions[indexChemin];
  surArete = false;  // au centre du noeud, en venant de noeudOrigine

  if (action == ARRIVEE) {
    navigationEnCours = false;
    eteindreToutesLesLed();
    arriveeSignalee = true;  // warning jusqu'au prochain GO
    envoyer("ARR " + String(noeud));
    reinitialiserApresVirage();
    return;
  }
  bool sortieVue = (action == GAUCHE) ? gauche : (action == DROITE) ? droite : true;
  if (!sortieVue) {
    arreterNavigation("NOEUD " + String(noeud) + " SORTIE " + lettreAction(action) + " NON VUE");
    return;
  }
  if (!executerAction(action, true)) {
    arreterNavigation("PIVOT AU NOEUD " + String(noeud));
    return;
  }

  passerAuNoeudSuivant();
  envoyerPosition();
  reinitialiserApresVirage();
}

// ===================== Suivi de ligne =====================
void suivreLigne() {
  byte etat = lireCapteursConfirmes();
  if (etat == 0xFF) return;  // lecture douteuse : on garde l'action

  bool gauche = false, droite = false;
  if (detecteIntersection(etat, gauche, droite)) {
    traiterIntersection(gauche, droite);
    return;
  }

  // Traversée d'un noeud tout droit : tant qu'une branche est sous G2 ou D2,
  // on garde l'ordre en cours (sinon la branche ferait braquer la voiture)
  if (enTraversee) {
    bool brancheSousBarrette = (etat & (BIT_G2 | BIT_D2)) != 0;
    if (brancheSousBarrette && millis() - debutTraversee < timeoutTraversee) return;
    enTraversee = false;
  }

  int ordre;
  if (etat != 0) {  // ligne vue
    positionLigne = calculerPositionLigne(etat);
    derniereDetectionLigne = millis();
    ordre = positionLigne;
  } else if (millis() - derniereDetectionLigne > DELAI_PERTE_LIGNE) {
    ordre = ORDRE_ARRET;  // ligne perdue
  } else {
    ordre = (positionLigne == 0) ? ORDRE_RECHERCHE : positionLigne;  // trou : garde la dernière correction
  }

  // N'envoie que si l'ordre change, ou périodiquement
  if (ordre == ordreMoteurPrecedent && millis() - horodatageOrdre < INTERVALLE_RENVOI_ORDRE) return;
  ordreMoteurPrecedent = ordre;
  horodatageOrdre = millis();

  if (ordre == ORDRE_ARRET) {
    arreterMoteurs();
  } else if (ordre == ORDRE_RECHERCHE) {
    appliquerVitessesMoteurs(vitesseRecherche, vitesseRecherche);
  } else {
    // Roue opposée à vitesseMax, roue côté ligne ralentie selon l'écart
    int lente = vitesseMax - ecartVitesseRoues[abs(positionLigne)];
    if (positionLigne < 0) appliquerVitessesMoteurs(lente, vitesseMax);
    else appliquerVitessesMoteurs(vitesseMax, lente);
  }
}

// ===================== Obstacle =====================
// Sharp lu toutes les 50 ms : arrêt après NB_MESURES_POUR_ARRET mesures < 20 cm, reprise > 25 cm
void gererObstacle() {
  if (millis() - horodatageSharp < PERIODE_SHARP) return;
  horodatageSharp = millis();

  int d = lireDistance();
  if (d < SEUIL_ARRET) {
    if (compteurProche < NB_MESURES_POUR_ARRET) compteurProche++;
  } else {
    compteurProche = 0;
  }

  if (!obstacle && compteurProche >= NB_MESURES_POUR_ARRET) {
    obstacle = true;
    arreterMoteurs();
    bipObstacleOn = false;
    digitalWrite(BUZZER_PIN, LOW);
    prochainBip = millis() + random(120, 500);  // silence initial aléatoire
  } else if (obstacle && d > SEUIL_REPART) {
    obstacle = false;
    compteurProche = 0;
    digitalWrite(BUZZER_PIN, LOW);
    relancerSuivi();
  }
}

// ===================== Wi-Fi : réception =====================
void traiterInit(String arguments) {
  arguments.trim();
  int espace = arguments.indexOf(' ');
  int a = arguments.substring(0, espace).toInt();
  String suite = arguments.substring(espace + 1);
  suite.trim();
  int b = suite.toInt();

  if (navigationEnCours) {
    envoyer("ERR INIT PENDANT LA NAVIGATION");
  } else if (espace < 0 || indiceEtat(a, b) == AUCUN) {
    envoyer("ERR INIT " + arguments);
  } else {
    placerSurArete(a, b);
    envoyer("ACK INIT " + String(a) + " " + String(b));
    envoyerPosition();
  }
}

// VMAX n : nouvelle vitesse max, seulement robot à l'arrêt (pas de trajet en cours)
void traiterVitesseMax(String argument) {
  argument.trim();
  int v = argument.toInt();

  if (navigationEnCours) {
    envoyer("ERR VMAX PENDANT LA NAVIGATION");
  } else if (v < VITESSE_MAX_MIN || v > VITESSE_MAX_LIMITE) {
    envoyer("ERR VMAX " + argument);
  } else {
    appliquerVitesseMax(v);
    envoyer("ACK VMAX " + String(vitesseMax));
  }
}

void traiterLigne(String ligne) {
  ligne.trim();
  if (ligne.length() == 0) return;

  if (ligne.startsWith("GO") && enManoeuvre) {
    envoyer("ERR GO PENDANT UNE MANOEUVRE");  // l'itinéraire en cours est utilisé par la manœuvre
  } else if (ligne.startsWith("GO")) {
    String argument = ligne.substring(2);
    argument.trim();
    demarrerNavigation(argument.length() ? argument.toInt() : ARRIVEE_PAR_DEFAUT);
  } else if (ligne.startsWith("INIT")) {
    traiterInit(ligne.substring(4));
  } else if (ligne.startsWith("VMAX")) {
    traiterVitesseMax(ligne.substring(4));
  } else if (ligne == "STOP") {
    enPause = true;
    arreterMoteurs();
    envoyer("ACK STOP");
  } else if (ligne == "RESUME") {
    enPause = false;
    relancerSuivi();
    envoyer("ACK RESUME");
  } else {
    envoyer("ERR ORDRE " + ligne);
  }
}

void gererWifi() {
  if (!pc || !pc.connected()) {
    WiFiClient nouveau = serveur.available();
    if (nouveau) {
      pc = nouveau;
      envoyerPosition();                      // le PC connaît tout de suite la position...
      envoyer("VMAX " + String(vitesseMax));  // ... et la vitesse max en cours
    }
  }
  if (!pc || !pc.connected()) return;

  while (pc.available() > 0) {
    char c = pc.read();
    if (c == '\n') {
      // Tampon vidé AVANT traitement : un GO lance une manœuvre qui relit le Wi-Fi (gererInterruptions)
      String ligne = tamponReception;
      tamponReception = "";
      traiterLigne(ligne);
    } else if (c != '\r') {
      tamponReception += c;
      if (tamponReception.length() > 32) tamponReception = "";
    }
  }
}

void envoyer(String msg) {
  if (pc.connected()) {
    pc.println(String(ID_VOITURE) + " " + msg);
  }
}


// ===================== Programme =====================
void setup() {
  Serial.begin(9600);

  pinMode(BUZZER_PIN, OUTPUT);
  digitalWrite(BUZZER_PIN, LOW);  // klaxon éteint au démarrage
  const int LEDS[3] = { LED_GAUCHE, LED_DROITE, LED_ARRIERE };
  for (int i = 0; i < 3; i++) {
    pinMode(LEDS[i], OUTPUT);
    digitalWrite(LEDS[i], HIGH);  // LED allumées jusqu'au premier GO
  }
  randomSeed(analogRead(A1) + millis());

  for (int i = 0; i < 5; i++) pinMode(PINS_CAPTEURS[i], INPUT);
  appliquerVitesseMax(VITESSE_MAX_DEFAUT);  // retour à 40 à chaque allumage

  delay(2000);  // laisse le driver moteur démarrer avant l'I2C
  Motor.begin(ADRESSE_I2C_DRIVER);
  delay(500);

WiFi.disconnect();
WiFi.begin(SSID_RESEAU, PASS_RESEAU);
Serial.print("Connexion au hotspot...");
unsigned long t = millis();
while (WiFi.status() != WL_CONNECTED && millis() - t < 15000) {
  delay(500); Serial.print(".");
}
if (WiFi.status() == WL_CONNECTED) {
  Serial.print(" OK, IP robot : ");
  Serial.println(WiFi.localIP());          // ex. 192.168.137.x
} else {
  Serial.println(" ECHEC (verifie le hotspot)");
}

  derniereDetectionLigne = millis();  // le robot attend un GO (navigationEnCours = false)
}

void loop() {
    // reconnexion auto au hotspot si on le perd
  if (WiFi.status() != WL_CONNECTED) {
    WiFi.disconnect();
    WiFi.begin(SSID_RESEAU, PASS_RESEAU);
  }

  gererConnexion();
  gererObstacle();
  bipObstacleAleatoire();
  if (arriveeSignalee) warning();

  if (navigationEnCours && !obstacle && !enPause) {
    suivreLigne();
  }
}