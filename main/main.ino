/*
 * ACAR – Suiveur de ligne 5 capteurs + navigation sur graphe + communication Wi-Fi
 * Uno R4 WiFi + Grove Base Shield (5 V) + Grove I2C Motor Driver V1.3 + Sharp GP2Y0A21
 *
 * Navigation
 *   - Circuit = graphe non orienté de 12 noeuds, double sens partout.
 *   - Position du robot = arête orientée origine -> cible :
 *       surArete = true  : le robot roule sur l'arête, vers la cible ;
 *       surArete = false : le robot est arrêté au centre de la cible (après ARR).
 *   - Point 0 du sujet = sur l'arête 12 -> 1 (il n'est pas un noeud du graphe).
 *   - Itinéraire = le moins de noeuds, puis le moins de virages (demi-tour = 2 virages).
 *   - Demi-tour autorisé, toujours exécuté sur une arête (recul d'abord si le robot est sur un noeud).
 *
 * Protocole Wi-Fi (lignes texte terminées par \n)
 *   PC -> robot : GO <n>     aller au noeud n (GO seul = ARRIVEE_PAR_DEFAUT)
 *                 INIT <a> <b>  le robot est sur l'arête a -> b (robot à l'arrêt)
 *                 STOP / RESUME
 *   robot -> PC : ITIN <départ> <n1> ... <dest>   noeuds de l'itinéraire
 *                 DIRS <d0> <d1> ... A            action au départ puis à chaque noeud :
 *                                                 G gauche, D droite, T tout droit,
 *                                                 U demi-tour, - rien, A arrivée
 *                 POS <a> <b>                     sur l'arête a -> b
 *                 ARR <n>                         arrêté au centre du noeud n
 *                 ACK ... / ERR ...
 */

#include "Grove_I2C_Motor_Driver.h"
#include <SharpIR.h>
#include <WiFiS3.h>

// ===================== Matériel =====================
#define ADRESSE_I2C_DRIVER 0x0F
const int PINS_CAPTEURS[5] = {2, 5, 6, 7, 8};   // G2, G1, C, D1, D2 (vu depuis la voiture)
SharpIR sharp(SharpIR::GP2Y0A21YK0F, A0);

// Bits de l'état capteurs (1 = noir). Préfixe BIT_ : D1/D2 sont déjà des noms de broches sur l'Uno R4.
const byte BIT_G2 = 0b10000, BIT_G1 = 0b01000, BIT_C = 0b00100, BIT_D1 = 0b00010, BIT_D2 = 0b00001;
const int  VALEUR_NOIR = 1;


// ===================== LED PHARE =====================
#define LED_DROITE 9
#define LED_GAUCHE 3
#define LED_ARRIERE 10

unsigned long dernierClignoG = 0, dernierClignoD = 0, dernierClignoA = 0, dernierClignoT = 0;
bool warningEtat     = false;   // état commun des 3 LED pendant le warning
bool arriveeSignalee = false;   // true = arrivée atteinte → toutes les LED clignotent
const unsigned long PERIODE_CLIGNO = 150;   // demi-période ON/OFF du clignotement

// ===================== Klaxon =====================
#define BUZZER_PIN  4        // borne transistor NPN (via résistance 1 kΩ)

// Bip d'obstacle (aléatoire)
bool          bipObstacleOn = false;      // état HIGH/LOW courant
unsigned long prochainBip   = 0;          // date du prochain changement d'état

// Anti-rebond obstacle
int  compteurProche = 0;                  // échantillons consécutifs < SEUIL_ARRET
const int NBS_POUR_ARRET = 4;             // 4 × 50 ms = 200 ms de confirmation



// ===================== Vitesses (-100..100) =====================
const int VITESSE_MAX          = 40;
const int VITESSE_RECHERCHE    = VITESSE_MAX * 8 / 10;
const int VITESSE_INTERSECTION = 10;                      // avance au centre et recul
const int ECART_VITESSE_ROUES[5] = {0, 25, 55, 80, 95};   // réduction roue côté ligne selon |écart|

// ===================== Suivi de ligne =====================
const unsigned long DELAI_PERTE_LIGNE       = 1000;  // ms sans ligne avant arrêt
const unsigned long INTERVALLE_RENVOI_ORDRE = 200;   // ms : renvoi périodique (le driver peut perdre un ordre)

// ===================== Intersection =====================
const unsigned long FENETRE_INTERSECTION      = 90;   // ms : écart max entre G2 (ou D2) et C
const unsigned long DELAI_IGNORE_INTERSECTION = 400;  // ms : pas de détection juste après un virage
const unsigned long DISTANCE_CENTRAGE_MM         = 130;  // barrette -> centre de rotation
const unsigned long DISTANCE_LECTURE_BRANCHES_MM = 40;   // on relève les branches sur cette distance
const unsigned long VITESSE_LENTE_MM_S           = 100;  // vitesse réelle à VITESSE_INTERSECTION
const unsigned long DUREE_AVANCE_CENTRAGE  = DISTANCE_CENTRAGE_MM * 1000 / VITESSE_LENTE_MM_S;
const unsigned long DUREE_LECTURE_BRANCHES = DISTANCE_LECTURE_BRANCHES_MM * 1000 / VITESSE_LENTE_MM_S;
const unsigned long DUREE_ARRET = 100;                // ms d'immobilisation avant une manœuvre
const bool VERIFIER_SORTIES = true;                   // ERR si la sortie prévue n'est pas vue au noeud
const unsigned long TIMEOUT_TRAVERSEE = 500;          // ms max à ignorer les branches en passant tout droit

// ===================== Pivot et demi-tour =====================
const int VITESSE_PIVOT           = 60;
const int VITESSE_PIVOT_DEMARRAGE = 70;               // coup de démarrage (frottements 4WD)
const unsigned long DUREE_DEMARRAGE_PIVOT = 80;
const unsigned long DUREE_PIVOT_MIN       = 200;      // pivot 90° : évite de reprendre la ligne tout droit
const unsigned long TIMEOUT_PIVOT         = 2500;
const unsigned long DUREE_DEMI_TOUR_MIN   = 1200;      // demi-tour : ignore la ligne au début du pivot
const unsigned long TIMEOUT_DEMI_TOUR     = 5000;
const unsigned long DISTANCE_RECUL_MM     = 250;      // recul depuis un noeud pour revenir sur l'arête
const unsigned long DUREE_RECUL = DISTANCE_RECUL_MM * 1000 / VITESSE_LENTE_MM_S;

// ===================== Obstacle =====================
const int SEUIL_ARRET  = 20;                          // cm
const int SEUIL_REPART = 25;                          // cm (hystérésis)
const unsigned long PERIODE_SHARP = 50;               // ms

// ===================== Graphe du circuit =====================
#define NB_NOEUDS   13                  // noeuds 1..12, case 0 inutilisée (numéros du PDF)
#define MAX_VOISINS 4
#define NB_ETATS    (NB_NOEUDS * MAX_VOISINS)   // état = arête orientée (u -> v)
#define AUCUN       -1

// Coordonnées (PDF : noeud 4 à l'origine, unité = côté de carré). À remplacer par celles du vrai circuit.
const int COORD_X[NB_NOEUDS] = {0, 2, 0, 0, 0, 2, 2, 5, 5, 7, 7, 7, 5};
const int COORD_Y[NB_NOEUDS] = {0, 4, 4, 2, 0, 0, 2, 0, 2, 0, 2, 4, 4};

// Voisins de chaque noeud (arêtes du graphe, double sens). AUCUN = pas de voisin.
const int VOISINS[NB_NOEUDS][MAX_VOISINS] = {
  {AUCUN, AUCUN, AUCUN, AUCUN},   // 0 : pas un noeud (le point 0 est sur l'arête 12 - 1)
  { 2,  6, 12, AUCUN},            // 1
  { 1,  3, AUCUN, AUCUN},         // 2
  { 2,  4,  6, AUCUN},            // 3
  { 3,  5, AUCUN, AUCUN},         // 4
  { 4,  6,  7, AUCUN},            // 5
  { 1,  3,  5,  8},               // 6
  { 5,  8,  9, AUCUN},            // 7
  { 6,  7, 10, 12},               // 8
  { 7, 10, AUCUN, AUCUN},         // 9
  { 8,  9, 11, AUCUN},            // 10
  {10, 12, AUCUN, AUCUN},         // 11
  { 1,  8, 11, AUCUN},            // 12
};

// Départ et arrivée réglables dans le code
const int DEPART_ORIGINE     = 12;   // point 0 : sur l'arête 12 -> 1, en direction du noeud 1
const int DEPART_CIBLE       = 1;
const int ARRIVEE_PAR_DEFAUT = 5;    // destination de « GO » sans numéro

// Directions / actions (GAUCHE et DROITE servent aussi de sens de pivot)
const int GAUCHE = -1, TOUT_DROIT = 0, DROITE = 1, DEMI_TOUR = 2, AUCUNE_ACTION = 3, ARRIVEE = 4;
const long COUT_NOEUD = 100;         // 1 noeud pèse plus que tous les virages possibles

// ===================== Wi-Fi =====================
const char* SSID_AP = "ACAR-Robot";
const char* PASS_AP = "acarpass123";  // >= 8 caractères
WiFiServer serveur(80);
WiFiClient pc;
String tamponReception = "";

// ===================== État =====================
// Position
int  noeudOrigine = DEPART_ORIGINE;
int  noeudCible   = DEPART_CIBLE;
bool surArete     = true;

// Itinéraire (calculé au GO)
int chemin[NB_ETATS];        // noeuds à atteindre, dans l'ordre (le dernier = destination)
int actions[NB_ETATS];       // action à chaque noeud du chemin (ARRIVEE pour le dernier)
int longueurChemin = 0;
int indexChemin    = 0;      // prochain noeud à atteindre dans chemin[]
int departChemin   = AUCUN;  // noeud quitté au départ (affichage et position)
int actionDepart   = AUCUNE_ACTION;
bool navigationEnCours = false;   // le robot attend un GO

// Suivi de ligne
const int ORDRE_ARRET = 100, ORDRE_RECHERCHE = 50, ORDRE_AUCUN = -999;
int ordreMoteurPrecedent = ORDRE_AUCUN;
unsigned long horodatageOrdre = 0;
int positionLigne = 0;                                // -4 (gauche) .. +4 (droite)
unsigned long derniereDetectionLigne = 0;

// Intersection
unsigned long horodatageG2 = 0, horodatageC = 0, horodatageD2 = 0;  // dernier passage sur le noir
unsigned long horodatageFinVirage = 0;
bool brancheGaucheVue = false, brancheDroiteVue = false;
bool enTraversee = false;                             // noeud « tout droit » en cours de traversée
unsigned long debutTraversee = 0;

// Arrêts
bool obstacle = false;                                // arrêt dû au Sharp
bool enPause  = false;                                // arrêt demandé par STOP
unsigned long horodatageSharp = 0;

// ===================== Moteurs =====================
void appliquerVitessesMoteurs(int gauche, int droite) {
  Motor.speed(MOTOR1, constrain(droite, -100, 100));   // MOTOR1 = droite
  Motor.speed(MOTOR2, constrain(gauche, -100, 100));   // MOTOR2 = gauche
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

// Roule en ligne droite (sans suivi) pendant une durée donnée
void rouler(int vitesse, unsigned long duree) {
  appliquerVitessesMoteurs(vitesse, vitesse);
  unsigned long debut = millis(), dernierEnvoi = debut;
  while (millis() - debut < duree) {
    renvoyerSiBesoin(vitesse, vitesse, dernierEnvoi);
    delay(5);
  }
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
  const int POIDS[5] = {-4, -2, 0, 2, 4};
  int somme = 0, nombre = 0;
  for (int i = 0; i < 5; i++)
    if (etat & (1 << (4 - i))) { somme += POIDS[i]; nombre++; }
  return nombre ? somme / nombre : 0;
}

int lireDistance() {
  const int N = 5;
  int e[N];
  for (int i = 0; i < N; i++) e[i] = sharp.getDistance();

  // tri (insertion simple) pour prendre la médiane
  for (int i = 1; i < N; i++) {
    int v = e[i], j = i - 1;
    while (j >= 0 && e[j] > v) { e[j + 1] = e[j]; j--; }
    e[j + 1] = v;
  }
  return e[N / 2];   // la médiane rejette les pics isolés (haut OU bas)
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

int origineEtat(int s) { return s / MAX_VOISINS; }
int cibleEtat(int s)   { return VOISINS[s / MAX_VOISINS][s % MAX_VOISINS]; }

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
  if (direction == DEMI_TOUR)  return 2;
  return 1;
}

// ===================== Calcul de l'itinéraire =====================
// Dijkstra sur les arêtes orientées. Coût = noeuds * COUT_NOEUD + virages :
// le moins de noeuds d'abord, puis le moins de virages. Part de la position actuelle.
bool calculerItineraire(int destination) {
  long coutEtat[NB_ETATS];
  int  parent[NB_ETATS];
  bool fige[NB_ETATS];
  for (int i = 0; i < NB_ETATS; i++) { coutEtat[i] = -1; parent[i] = AUCUN; fige[i] = false; }

  int etatInitial = indiceEtat(noeudOrigine, noeudCible);
  int etatInverse = indiceEtat(noeudCible, noeudOrigine);
  if (etatInitial == AUCUN) return false;

  if (surArete) {
    coutEtat[etatInitial] = COUT_NOEUD;                          // continuer vers la cible
    coutEtat[etatInverse] = COUT_NOEUD + coutVirage(DEMI_TOUR);  // demi-tour sur l'arête
  } else {
    coutEtat[etatInitial] = 0;                                   // déjà au centre de la cible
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
    if (v == destination) { etatFinal = s; break; }

    for (int k = 0; k < MAX_VOISINS; k++) {
      int w = VOISINS[v][k];
      if (w == AUCUN) continue;
      int t = v * MAX_VOISINS + k;
      long c = coutEtat[s] + COUT_NOEUD + coutVirage(directionAuNoeud(u, v, w));
      if (!fige[t] && (coutEtat[t] < 0 || c < coutEtat[t])) { coutEtat[t] = c; parent[t] = s; }
    }
  }
  if (etatFinal == AUCUN) return false;

  // Remontée des parents : pile[n-1] = premier état, pile[0] = état final
  int pile[NB_ETATS];
  int n = 0;
  for (int s = etatFinal; s != AUCUN; s = parent[s]) pile[n++] = s;

  int debut;   // indice (dans pile) du premier noeud à atteindre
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
    chemin[longueurChemin]  = v;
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
  else          envoyer("ARR " + String(noeudCible));
}

char lettreAction(int action) {
  switch (action) {
    case GAUCHE:     return 'G';
    case DROITE:     return 'D';
    case TOUT_DROIT: return 'T';
    case DEMI_TOUR:  return 'U';
    case ARRIVEE:    return 'A';
    default:         return '-';
  }
}

void envoyerItineraire() {
  String noeuds = "ITIN " + String(departChemin);
  String dirs   = "DIRS ";
  dirs += lettreAction(actionDepart);
  for (int i = 0; i < longueurChemin; i++) {
    noeuds += " " + String(chemin[i]);
    dirs   += " ";
    dirs   += lettreAction(actions[i]);
  }
  envoyer(noeuds);
  envoyer(dirs);
}

// ===================== Détection d'intersection =====================
bool vuRecemment(unsigned long h, unsigned long maintenant) {
  return h && maintenant - h < FENETRE_INTERSECTION;
}

// Branche = capteur extrême (G2/D2) + C sur le noir à moins de FENETRE_INTERSECTION d'écart.
// Impossible par simple dérive : G2 et C sont à 65 mm, le ruban fait 19 mm.
bool detecteIntersection(byte etat) {
  unsigned long maintenant = millis();
  if (horodatageFinVirage && maintenant - horodatageFinVirage < DELAI_IGNORE_INTERSECTION)
    return false;

  if (etat & BIT_G2) horodatageG2 = maintenant;
  if (etat & BIT_C)  horodatageC  = maintenant;
  if (etat & BIT_D2) horodatageD2 = maintenant;

  brancheGaucheVue = vuRecemment(horodatageG2, maintenant) && vuRecemment(horodatageC, maintenant);
  brancheDroiteVue = vuRecemment(horodatageD2, maintenant) && vuRecemment(horodatageC, maintenant);
  return brancheGaucheVue || brancheDroiteVue;
}

// ===================== Manœuvres =====================
// Avance lente jusqu'au centre du carrefour en relevant les sorties présentes.
// Retourne vrai si la ligne continue tout droit.
bool avancerAuCentre(bool &gauche, bool &droite) {
  appliquerVitessesMoteurs(VITESSE_INTERSECTION, VITESSE_INTERSECTION);
  unsigned long debut = millis(), dernierEnvoi = debut;
  byte dernierEtat = 0;

  while (millis() - debut < DUREE_AVANCE_CENTRAGE) {
    byte e = lireCapteursConfirmes();
    if (e != 0xFF) {
      if (millis() - debut < DUREE_LECTURE_BRANCHES) {   // branche de l'autre côté (T, croix)
        if (e & BIT_G2) gauche = true;
        if (e & BIT_D2) droite = true;
      }
      dernierEtat = e;
    }
    renvoyerSiBesoin(VITESSE_INTERSECTION, VITESSE_INTERSECTION, dernierEnvoi);
    delay(3);
  }
  return (dernierEtat & (BIT_G1 | BIT_C | BIT_D1)) != 0;   // barrette au-delà du carrefour : ligne encore vue ?
}

// Pivot sur place jusqu'à ce que C quitte la ligne puis en retrouve une.
// Retourne faux si aucune ligne n'est retrouvée avant le timeout.
bool pivoterJusquALigne(int sens, unsigned long dureeMin, unsigned long timeout) {
  unsigned long debut = millis();
  int ledPivot = (sens == GAUCHE) ? LED_GAUCHE : LED_DROITE;
  digitalWrite(ledPivot, LOW);               // état initial propre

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
      if (ligneQuittee && centreSurNoir && millis() - debut >= dureeMin) { ligneTrouvee = true; break; }
    }

    if (sens == GAUCHE) clignotantGauche();   // ← LED gauche clignote en pivot gauche
    else                clignotantDroite();   // ← LED droite clignote en pivot droit

    renvoyerSiBesoin(sens * VITESSE_PIVOT, -sens * VITESSE_PIVOT, dernierEnvoi);
    delay(3);
  }
  arreterMoteurs();
  digitalWrite(ledPivot, LOW);               // LED éteinte en fin de pivot
  delay(100);
  return ligneTrouvee;
}

// Exécute une action. depuisNoeud = robot arrêté au centre d'un noeud.
// Un demi-tour se fait toujours sur une arête : depuis un noeud, on recule d'abord.
bool executerAction(int action, bool depuisNoeud) {
  if (action == DEMI_TOUR) {
    if (depuisNoeud) {
      reculerAvecBip(DUREE_RECUL);
      arreterMoteurs();
      delay(DUREE_ARRET);
    }
    return pivoterJusquALigne(GAUCHE, DUREE_DEMI_TOUR_MIN, TIMEOUT_DEMI_TOUR);
  }
  if (action == GAUCHE || action == DROITE)
    return pivoterJusquALigne(action, DUREE_PIVOT_MIN, TIMEOUT_PIVOT);
  return true;   // TOUT_DROIT ou AUCUNE_ACTION
}

// La sortie prévue a-t-elle été vue en traversant le noeud ?
bool sortieVue(int action, bool gauche, bool droite, bool toutDroit) {
  if (action == GAUCHE)     return gauche;
  if (action == DROITE)     return droite;
  if (action == TOUT_DROIT) return toutDroit;
  return true;
}

// Remise à zéro du suivi après une manœuvre
void reinitialiserApresVirage() {
  positionLigne = 0;
  derniereDetectionLigne = millis();
  ordreMoteurPrecedent = ORDRE_AUCUN;
  horodatageOrdre = 0;
  horodatageG2 = horodatageC = horodatageD2 = 0;
  brancheGaucheVue = brancheDroiteVue = false;
  horodatageFinVirage = millis();
  enTraversee = false;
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
  noeudOrigine = departChemin;
  noeudCible   = chemin[0];
  surArete     = true;
  envoyerPosition();
  reinitialiserApresVirage();
}

void demarrerNavigation(int destination) {
  if (!estNoeud(destination)) {
    envoyer("ERR DESTINATION " + String(destination));
    return;
  }
  if (!surArete && destination == noeudCible) {   // déjà sur place
    envoyer("ARR " + String(destination));
    return;
  }
  if (!calculerItineraire(destination)) {
    envoyer("ERR CHEMIN " + String(destination));
    return;
  }
  arriveeSignalee = false;                   // ← arrête le warning au nouveau GO
  eteindreToutesLesLed();
  envoyer("ACK GO " + String(destination));
  envoyerItineraire();
  navigationEnCours = true;
  enPause = false;
  quitterDepart();
}

// noeud traversé tout droit : pas d'arrêt, le suivi continue à pleine vitesse.
// Pendant la traversée, suivreLigne() ignore les lectures où une branche est visible.
void traverserToutDroit() {
  int noeud = chemin[indexChemin];
  indexChemin++;
  noeudOrigine = noeud;
  noeudCible   = chemin[indexChemin];
  surArete     = true;
  enTraversee    = true;
  debutTraversee = millis();
  horodatageG2 = horodatageC = horodatageD2 = 0;
  brancheGaucheVue = brancheDroiteVue = false;
  horodatageFinVirage = millis();      // pas de nouvelle détection pendant DELAI_IGNORE_INTERSECTION
  envoyerPosition();
}

// Intersection détectée : tout droit = traversée sans arrêt ;
// sinon avance au centre, arrêt, puis action prévue au noeud (virage ou arrivée)
void traiterIntersection() {
  if (actions[indexChemin] == TOUT_DROIT) {
    traverserToutDroit();
    return;
  }

  bool gauche = brancheGaucheVue, droite = brancheDroiteVue;
  bool toutDroit = avancerAuCentre(gauche, droite);
  arreterMoteurs();
  delay(DUREE_ARRET);

  int noeud  = chemin[indexChemin];   // = noeudCible
  int action = actions[indexChemin];
  surArete = false;                   // au centre du noeud, en venant de noeudOrigine

  if (action == ARRIVEE) {
    navigationEnCours = false;
        eteindreToutesLesLed();
        arriveeSignalee = true;                  // ← déclenche le warning
    envoyer("ARR " + String(noeud));
    reinitialiserApresVirage();
    return;
  }
  if (VERIFIER_SORTIES && !sortieVue(action, gauche, droite, toutDroit)) {
    arreterNavigation("NOEUD " + String(noeud) + " SORTIE " + lettreAction(action) + " NON VUE");
    return;
  }
  if (!executerAction(action, true)) {
    arreterNavigation("PIVOT AU NOEUD " + String(noeud));
    return;
  }

  indexChemin++;
  noeudOrigine = noeud;
  noeudCible   = chemin[indexChemin];
  surArete     = true;
  envoyerPosition();
  reinitialiserApresVirage();
}

// ===================== Suivi de ligne =====================
void suivreLigne() {
  byte etat = lireCapteursConfirmes();
  if (etat == 0xFF) return;                               // lecture douteuse : on garde l'action

  if (detecteIntersection(etat)) { traiterIntersection(); return; }

  // Traversée d'un noeud tout droit : tant qu'une branche est sous G2 ou D2,
  // on garde l'ordre en cours (sinon la branche ferait braquer la voiture)
  if (enTraversee) {
    bool brancheSousBarrette = (etat & (BIT_G2 | BIT_D2)) != 0;
    if (brancheSousBarrette && millis() - debutTraversee < TIMEOUT_TRAVERSEE) return;
    enTraversee = false;
  }

  int ordre;
  if (etat != 0) {                                        // ligne vue
    positionLigne = calculerPositionLigne(etat);
    derniereDetectionLigne = millis();
    ordre = positionLigne;
  } else if (millis() - derniereDetectionLigne > DELAI_PERTE_LIGNE) {
    ordre = ORDRE_ARRET;                                  // ligne perdue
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
    appliquerVitessesMoteurs(VITESSE_RECHERCHE, VITESSE_RECHERCHE);
  } else {
    // Roue opposée à VITESSE_MAX, roue côté ligne ralentie selon l'écart
    int lente = VITESSE_MAX - ECART_VITESSE_ROUES[abs(positionLigne)];
    if (positionLigne < 0) appliquerVitessesMoteurs(lente, VITESSE_MAX);
    else                   appliquerVitessesMoteurs(VITESSE_MAX, lente);
  }
}

// ===================== Obstacle =====================
// Sharp lu toutes les 50 ms, arrêt < 20 cm, reprise > 25 cm
void gererObstacle() {
  if (millis() - horodatageSharp < PERIODE_SHARP) return;
  horodatageSharp = millis();

  int d = lireDistance();

  // Anti-rebond : on compte les lectures consécutives sous le seuil
  if (d < SEUIL_ARRET) {
    if (compteurProche < NBS_POUR_ARRET) compteurProche++;
  } else {
    compteurProche = 0;
  }

  if (!obstacle && compteurProche >= NBS_POUR_ARRET) {
    obstacle = true;
    arreterMoteurs();
    bipObstacleOn = false;
    digitalWrite(BUZZER_PIN, LOW);
    prochainBip = millis() + random(120, 500);   // silence initial aléatoire
  } else if (obstacle && d > SEUIL_REPART) {
    obstacle = false;
    compteurProche = 0;
    digitalWrite(BUZZER_PIN, LOW);
    ordreMoteurPrecedent = ORDRE_AUCUN;    // renvoi immédiat d'un ordre
    derniereDetectionLigne = millis();
  }
}

// Bip aléatoire tant qu'un obstacle est présent (appelé à chaque loop)
void bipObstacleAleatoire() {
  if (!obstacle) return;
  if (millis() < prochainBip) return;

  bipObstacleOn = !bipObstacleOn;
  digitalWrite(BUZZER_PIN, bipObstacleOn ? HIGH : LOW);

  // Durées de son et de silence aléatoires → rythme irrégulier
  if (bipObstacleOn) prochainBip = millis() + random( 60, 180);  // bip
  else               prochainBip = millis() + random(120, 550);  // silence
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
    noeudOrigine = a;
    noeudCible   = b;
    surArete     = true;
    envoyer("ACK INIT " + String(a) + " " + String(b));
    envoyerPosition();
  }
}

void traiterLigne(String ligne) {
  ligne.trim();
  if (ligne.length() == 0) return;

  if (ligne.startsWith("GO")) {
    String argument = ligne.substring(2);
    argument.trim();
    demarrerNavigation(argument.length() ? argument.toInt() : ARRIVEE_PAR_DEFAUT);
  } else if (ligne.startsWith("INIT")) {
    traiterInit(ligne.substring(4));
  } else if (ligne == "STOP") {
    enPause = true;
    arreterMoteurs();
    envoyer("ACK STOP");
  } else if (ligne == "RESUME") {
    enPause = false;
    ordreMoteurPrecedent = ORDRE_AUCUN;
    derniereDetectionLigne = millis();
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
      envoyerPosition();                   // le PC connaît tout de suite la position
    }
  }
  if (!pc || !pc.connected()) return;

  while (pc.available() > 0) {
    char c = pc.read();
    if (c == '\n') {
      traiterLigne(tamponReception);
      tamponReception = "";
    } else if (c != '\r') {
      tamponReception += c;
      if (tamponReception.length() > 32) tamponReception = "";
    }
  }
}



// Recule lentement en émettant des bips courts de « marche arrière ».
void reculerAvecBip(unsigned long duree) {
  appliquerVitessesMoteurs(-VITESSE_INTERSECTION, -VITESSE_INTERSECTION);
  unsigned long debut = millis(), dernierEnvoi = debut;
  unsigned long dernierBip = 0;
  bool bipOn = false;

  digitalWrite(LED_ARRIERE, LOW);            // départ éteint

  while (millis() - debut < duree) {
    renvoyerSiBesoin(-VITESSE_INTERSECTION, -VITESSE_INTERSECTION, dernierEnvoi);

    if (millis() - dernierBip >= 300) {      // bip sonore
      dernierBip = millis();
      bipOn = !bipOn;
      digitalWrite(BUZZER_PIN, bipOn ? HIGH : LOW);
    }

    marcheArriereLed();                      // ← LED arrière clignote

    delay(5);
  }
  digitalWrite(BUZZER_PIN, LOW);             // silence en fin de recul
  digitalWrite(LED_ARRIERE, LOW);            // LED arrière éteinte
}



// ===================== Programme =====================
void setup() {
  Serial.begin(9600);
  pinMode(BUZZER_PIN, OUTPUT);
  pinMode(LED_DROITE, OUTPUT);
  pinMode(LED_GAUCHE, OUTPUT);
  pinMode(LED_ARRIERE, OUTPUT);

  digitalWrite(LED_DROITE, HIGH);
  digitalWrite(LED_GAUCHE, HIGH);
  digitalWrite(LED_ARRIERE, HIGH);


  digitalWrite(BUZZER_PIN, LOW);   // klaxon éteint au démarrage


  randomSeed(analogRead(A1) + millis()); 


  for (int i = 0; i < 5; i++) pinMode(PINS_CAPTEURS[i], INPUT);

  delay(2000);                             // laisse le driver moteur démarrer avant l'I2C
  Motor.begin(ADRESSE_I2C_DRIVER);
  delay(500);

  WiFi.disconnect();
  int statut = WiFi.beginAP(SSID_AP, PASS_AP);
  serveur.begin();
  Serial.print(statut == WL_AP_LISTENING ? "AP OK, IP " : "AP en erreur, IP ");
  Serial.println(WiFi.localIP());

  derniereDetectionLigne = millis();       // le robot attend un GO (navigationEnCours = false)
}

// ===================== Clignotants LED =====================
void clignotantGauche() {
  if (millis() - dernierClignoG >= PERIODE_CLIGNO) {
    dernierClignoG = millis();
    digitalWrite(LED_GAUCHE, !digitalRead(LED_GAUCHE));
  }
}

void clignotantDroite() {
  if (millis() - dernierClignoD >= PERIODE_CLIGNO) {
    dernierClignoD = millis();
    digitalWrite(LED_DROITE, !digitalRead(LED_DROITE));
  }
}

void marcheArriereLed() {
  if (millis() - dernierClignoA >= PERIODE_CLIGNO) {
    dernierClignoA = millis();
    digitalWrite(LED_ARRIERE, !digitalRead(LED_ARRIERE));
  }
}

// Toutes les LED ensemble, même état (warning à l'arrivée)
void warning() {
  if (millis() - dernierClignoT >= PERIODE_CLIGNO) {
    dernierClignoT = millis();
    warningEtat = !warningEtat;
    digitalWrite(LED_GAUCHE,  warningEtat);
    digitalWrite(LED_DROITE,  warningEtat);
    digitalWrite(LED_ARRIERE, warningEtat);
  }
}

// Éteint toutes les LED (début de manœuvre, nouvelle commande)
void eteindreToutesLesLed() {
  digitalWrite(LED_GAUCHE,  LOW);
  digitalWrite(LED_DROITE,  LOW);
  digitalWrite(LED_ARRIERE, LOW);
  warningEtat = false;
}

void loop() {

  gererWifi();
  gererObstacle();
  bipObstacleAleatoire();
  
    if (arriveeSignalee) warning();            // ← toutes les LED clignotent à l'arrivée


  if (navigationEnCours && !obstacle && !enPause) {
    suivreLigne();
  }
}