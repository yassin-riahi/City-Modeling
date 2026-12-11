#include <WiFiS3.h>

/*
 * ACAR – Suiveur de ligne 5 capteurs + navigation sur graphe + communication Wi-Fi
 * Uno R4 WiFi + Grove Base Shield (5 V) + Grove I2C Motor Driver V1.3 + Sharp GP2Y0A21
 *
 * Mode « flotte » : les robots se connectent en client TCP au PC (hotspot Windows).
 *   PC -> robot : GO [n], INIT a b, VMAX n, STOP, RESUME
 *   robot -> PC : HELLO, ITIN, DIRS, POS a b, ARR n, ACK ..., ERR ... (préfixés par l'ID)
 */

#include "Grove_I2C_Motor_Driver.h"
#include <SharpIR.h>
#include <WiFiS3.h>

// ===================== Matériel =====================
#define ADRESSE_I2C_DRIVER 0x0F
const int PINS_CAPTEURS[5] = { 2, 5, 6, 7, 8 };
SharpIR sharp(SharpIR::GP2Y0A21YK0F, A0);
const int LED_GAUCHE = 3, LED_DROITE = 9, LED_ARRIERE = 10;
const int BUZZER_PIN = 4;

const byte BIT_G2 = 0b10000, BIT_G1 = 0b01000, BIT_C = 0b00100, BIT_D1 = 0b00010, BIT_D2 = 0b00001;
const int VALEUR_NOIR = 1;

// ===================== Vitesses (-100..100) =====================
const int VITESSE_MAX_DEFAUT = 40;
const int VITESSE_MAX_MIN = 20, VITESSE_MAX_LIMITE = 80;
const int VITESSE_INTERSECTION = 10;
const int ECART_VITESSE_ROUES_REF[5] = { 0, 25, 55, 80, 95 };

// ===================== Suivi de ligne =====================
const unsigned long DELAI_PERTE_LIGNE = 1000;
const unsigned long INTERVALLE_RENVOI_ORDRE = 200;

// ===================== Intersection =====================
const unsigned long FENETRE_INTERSECTION_REF = 90;
const unsigned long DELAI_IGNORE_INTERSECTION_REF = 400;
const unsigned long TIMEOUT_TRAVERSEE_REF = 500;
const unsigned long VITESSE_LENTE_MM_S = 100;
const unsigned long DISTANCE_CENTRAGE_MM = 130;
const unsigned long DISTANCE_LECTURE_BRANCHES_MM = 40;
const unsigned long DUREE_LECTURE_BRANCHES = DISTANCE_LECTURE_BRANCHES_MM * 1000 / VITESSE_LENTE_MM_S;
const unsigned long DUREE_ARRET = 200;
const unsigned long DUREE_FREIN_MS_PAR_POINT = 3;
const unsigned long GLISSEMENT_MM_PAR_POINT = 1;

// ===================== Pivot et demi-tour =====================
const int VITESSE_PIVOT = 60;
const int VITESSE_PIVOT_DEMARRAGE = 70;
const unsigned long DUREE_DEMARRAGE_PIVOT = 80;
const unsigned long DUREE_PIVOT_MIN = 200;
const unsigned long TIMEOUT_PIVOT = 2500;
const unsigned long DUREE_DEMI_TOUR_MIN = 600;
const unsigned long TIMEOUT_DEMI_TOUR = 5000;
const unsigned long DISTANCE_RECUL_MM = 250;
const unsigned long DUREE_RECUL = DISTANCE_RECUL_MM * 1000 / VITESSE_LENTE_MM_S;
const unsigned long DISTANCE_MARGE_RECUL_MM = 60;
const unsigned long DUREE_MARGE_RECUL = DISTANCE_MARGE_RECUL_MM * 1000 / VITESSE_LENTE_MM_S;
const unsigned long TIMEOUT_RECUL = 3 * DUREE_RECUL;

// ===================== Obstacle =====================
const int SEUIL_ARRET = 40;
const int SEUIL_REPART = 25;
const unsigned long PERIODE_SHARP = 20;
const int NB_MESURES_POUR_ARRET = 4;

// ===================== Signalisation =====================
const unsigned long PERIODE_CLIGNO = 150;
const unsigned long PERIODE_BIP_RECUL = 300;

// ===================== Graphe du circuit =====================
#define NB_NOEUDS 13
#define MAX_VOISINS 4
#define NB_ETATS (NB_NOEUDS * MAX_VOISINS)
#define AUCUN -1

const int COORD_X[NB_NOEUDS] = { 0, 2, 0, 0, 0, 2, 2, 5, 5, 7, 7, 7, 5 };
const int COORD_Y[NB_NOEUDS] = { 0, 4, 4, 2, 0, 0, 2, 0, 2, 0, 2, 4, 4 };

const int VOISINS[NB_NOEUDS][MAX_VOISINS] = {
  { AUCUN, AUCUN, AUCUN, AUCUN },
  { 2, 6, 12, AUCUN },
  { 1, 3, AUCUN, AUCUN },
  { 2, 4, 6, AUCUN },
  { 3, 5, AUCUN, AUCUN },
  { 4, 6, 7, AUCUN },
  { 1, 3, 5, 8 },
  { 5, 8, 9, AUCUN },
  { 6, 7, 10, 12 },
  { 7, 10, AUCUN, AUCUN },
  { 8, 9, 11, AUCUN },
  { 10, 12, AUCUN, AUCUN },
  { 1, 8, 11, AUCUN },
};

const int DEPART_ORIGINE = 12;
const int DEPART_CIBLE = 1;
const int ARRIVEE_PAR_DEFAUT = 5;

const int GAUCHE = -1, TOUT_DROIT = 0, DROITE = 1, DEMI_TOUR = 2, AUCUNE_ACTION = 3, ARRIVEE = 4;
const long COUT_NOEUD = 100;

// ===================== Wi-Fi =====================
#define ID_VOITURE 3
#define HAS_BUZZER false
#define HAS_LEDS false

const char *SSID_RESEAU = "MSI-YASSIN";
const char *PASS_RESEAU = "ACAR-MDP";
const char *IP_SERVEUR = "192.168.137.1";
const int PORT_SERVEUR = 8000;

WiFiClient pc;
String tamponReception = "";
unsigned long dernierEssaiWifi = 0;
unsigned long dernierEssaiCo = 0;
const unsigned long INTERVALLE_RECONNEXION = 3000;

// ---- Heartbeat (prévient le PC que le robot est encore vivant) ----
unsigned long dernierHeartbeat = 0;
const unsigned long PERIODE_HEARTBEAT = 5000;   // un PING toutes les 5 s

// ===================== État =====================
int noeudOrigine = DEPART_ORIGINE;
int noeudCible = DEPART_CIBLE;
bool surArete = true;

int chemin[NB_ETATS];
int actions[NB_ETATS];
int longueurChemin = 0;
int indexChemin = 0;
int departChemin = AUCUN;
int actionDepart = AUCUNE_ACTION;
bool navigationEnCours = false;

int vitesseMax = VITESSE_MAX_DEFAUT;
int vitesseRecherche;
int ecartVitesseRoues[5];
unsigned long fenetreIntersection, delaiIgnoreIntersection, timeoutTraversee;
unsigned long dureeFrein, dureeAvanceCentrage;

const int ORDRE_ARRET = 100, ORDRE_RECHERCHE = 50, ORDRE_AUCUN = -999;
int ordreMoteurPrecedent = ORDRE_AUCUN;
unsigned long horodatageOrdre = 0;
int positionLigne = 0;
unsigned long derniereDetectionLigne = 0;

unsigned long horodatageG2 = 0, horodatageC = 0, horodatageD2 = 0;
unsigned long horodatageFinVirage = 0;
bool enTraversee = false;
unsigned long debutTraversee = 0;

bool obstacle = false;
bool enPause = false;
bool enManoeuvre = false;
unsigned long horodatageSharp = 0;
int compteurProche = 0;

unsigned long dernierClignoG = 0, dernierClignoD = 0, dernierClignoA = 0, dernierClignoT = 0;
bool warningEtat = false;
bool arriveeSignalee = false;
bool bipObstacleOn = false;
unsigned long prochainBip = 0;

// ===================== Moteurs =====================
void appliquerVitessesMoteurs(int gauche, int droite) {
  Motor.speed(MOTOR1, constrain(droite, -100, 100));
  Motor.speed(MOTOR2, constrain(gauche, -100, 100));
}

void arreterMoteurs() {
  Motor.stop(MOTOR1);
  Motor.stop(MOTOR2);
}

void pivoter(int sens, int vitesse) {
  appliquerVitessesMoteurs(sens * vitesse, -sens * vitesse);
}

void renvoyerSiBesoin(int gauche, int droite, unsigned long &dernierEnvoi) {
  if (millis() - dernierEnvoi >= INTERVALLE_RENVOI_ORDRE) {
    appliquerVitessesMoteurs(gauche, droite);
    dernierEnvoi = millis();
  }
}

// ===================== Vitesse réglable =====================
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
  dureeAvanceCentrage = (DISTANCE_CENTRAGE_MM - glissement) * 1000 / VITESSE_LENTE_MM_S;
}

// ===================== Signalisation =====================
void clignoter(int led, unsigned long &dernier) {
  if (millis() - dernier >= PERIODE_CLIGNO) {
    dernier = millis();
    digitalWrite(led, !digitalRead(led));
  }
}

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

void bipObstacleAleatoire() {
  if (!obstacle || millis() < prochainBip) return;
  bipObstacleOn = !bipObstacleOn;
  digitalWrite(BUZZER_PIN, bipObstacleOn ? HIGH : LOW);
  prochainBip = millis() + (bipObstacleOn ? random(60, 180) : random(120, 550));
}

// ===================== Capteurs =====================
byte lireCapteursBruts() {
  byte etat = 0;
  for (int i = 0; i < 5; i++)
    etat = (etat << 1) | (digitalRead(PINS_CAPTEURS[i]) == VALEUR_NOIR);
  return etat;
}

byte lireCapteursConfirmes() {
  byte a = lireCapteursBruts();
  delay(2);
  byte b = lireCapteursBruts();
  return (a == b) ? a : 0xFF;
}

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

int lireDistance() {
  const int N = 5;
  int e[N];
  for (int i = 0; i < N; i++) e[i] = sharp.getDistance();
  for (int i = 1; i < N; i++) {
    int v = e[i], j = i - 1;
    while (j >= 0 && e[j] > v) { e[j + 1] = e[j]; j--; }
    e[j + 1] = v;
  }
  return e[N / 2];
}

// ===================== Graphe : outils =====================
bool estNoeud(int n) { return n >= 1 && n < NB_NOEUDS; }

int indiceEtat(int u, int v) {
  if (!estNoeud(u)) return AUCUN;
  for (int k = 0; k < MAX_VOISINS; k++)
    if (VOISINS[u][k] == v && v != AUCUN) return u * MAX_VOISINS + k;
  return AUCUN;
}

int origineEtat(int s) { return s / MAX_VOISINS; }
int cibleEtat(int s) { return VOISINS[s / MAX_VOISINS][s % MAX_VOISINS]; }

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
bool calculerItineraire(int destination) {
  long coutEtat[NB_ETATS];
  int parent[NB_ETATS];
  bool fige[NB_ETATS];
  for (int i = 0; i < NB_ETATS; i++) { coutEtat[i] = -1; parent[i] = AUCUN; fige[i] = false; }

  int etatInitial = indiceEtat(noeudOrigine, noeudCible);
  int etatInverse = indiceEtat(noeudCible, noeudOrigine);
  if (etatInitial == AUCUN) return false;

  if (surArete) {
    coutEtat[etatInitial] = COUT_NOEUD;
    coutEtat[etatInverse] = COUT_NOEUD + coutVirage(DEMI_TOUR);
  } else {
    coutEtat[etatInitial] = 0;
  }

  int etatFinal = AUCUN;
  while (true) {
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

  int pile[NB_ETATS];
  int n = 0;
  for (int s = etatFinal; s != AUCUN; s = parent[s]) pile[n++] = s;

  int debut;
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
// Préfixe automatiquement chaque ligne par l'ID de la voiture.
void envoyer(String msg) {
  if (pc.connected()) {
    pc.println(String(ID_VOITURE) + " " + msg);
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

void releverBranches(byte etat, bool &gauche, bool &droite) {
  if (etat == 0xFF) return;
  if (etat & BIT_G2) gauche = true;
  if (etat & BIT_D2) droite = true;
}

// ===================== Manœuvres =====================
unsigned long gererInterruptions(bool avecObstacle) {
  enManoeuvre = true;
  gererWifi();
  if (avecObstacle) gererObstacle();

  unsigned long debutArret = millis();
  bool interrompue = (avecObstacle && obstacle) || enPause;
  if (interrompue) {
    arreterMoteurs();
    if (!obstacle) digitalWrite(BUZZER_PIN, LOW);
    while ((avecObstacle && obstacle) || enPause) {
      gererWifi();
      if (avecObstacle) { gererObstacle(); bipObstacleAleatoire(); }
      delay(5);
    }
  }
  enManoeuvre = false;
  return interrompue ? millis() - debutArret : 0;
}

void avancerAuCentre(bool &gauche, bool &droite) {
  if (dureeFrein > 0) {
    appliquerVitessesMoteurs(-vitesseMax / 2, -vitesseMax / 2);
    unsigned long debutFrein = millis();
    while (millis() - debutFrein < dureeFrein) {
      releverBranches(lireCapteursConfirmes(), gauche, droite);
      if (gererInterruptions(true)) break;
      delay(3);
    }
  }

  appliquerVitessesMoteurs(VITESSE_INTERSECTION, VITESSE_INTERSECTION);
  unsigned long debut = millis(), dernierEnvoi = debut;

  while (millis() - debut < dureeAvanceCentrage) {
    byte e = lireCapteursConfirmes();
    if (millis() - debut < DUREE_LECTURE_BRANCHES) releverBranches(e, gauche, droite);
    renvoyerSiBesoin(VITESSE_INTERSECTION, VITESSE_INTERSECTION, dernierEnvoi);

    unsigned long arret = gererInterruptions(true);
    if (arret) {
      debut += arret;
      appliquerVitessesMoteurs(VITESSE_INTERSECTION, VITESSE_INTERSECTION);
      dernierEnvoi = millis();
    }
    delay(3);
  }
}

bool reculerAvecBip(unsigned long dureeMin, bool passerBrancheGauche) {
  appliquerVitessesMoteurs(-VITESSE_INTERSECTION, -VITESSE_INTERSECTION);
  unsigned long debut = millis(), dernierEnvoi = debut, dernierBip = 0;
  bool bipOn = false;
  bool brancheSousG2 = false, branchePassee = !passerBrancheGauche;
  unsigned long reculAuPassage = 0;
  bool reussi = true;
  digitalWrite(LED_ARRIERE, LOW);

  while (true) {
    unsigned long ecoule = millis() - debut;
    if (ecoule >= dureeMin && branchePassee && ecoule - reculAuPassage >= DUREE_MARGE_RECUL) break;
    if (ecoule >= TIMEOUT_RECUL) { reussi = false; break; }

    byte e = lireCapteursConfirmes();
    if (e != 0xFF && !branchePassee) {
      if (e & BIT_G2) brancheSousG2 = true;
      else if (brancheSousG2) { branchePassee = true; reculAuPassage = ecoule; }
    }

    renvoyerSiBesoin(-VITESSE_INTERSECTION, -VITESSE_INTERSECTION, dernierEnvoi);
    if (millis() - dernierBip >= PERIODE_BIP_RECUL) {
      dernierBip = millis();
      bipOn = !bipOn;
      digitalWrite(BUZZER_PIN, bipOn ? HIGH : LOW);
    }
    clignoter(LED_ARRIERE, dernierClignoA);

    unsigned long arret = gererInterruptions(false);
    if (arret) {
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

bool brancheAGaucheAuNoeud() {
  for (int k = 0; k < MAX_VOISINS; k++) {
    int v = VOISINS[noeudCible][k];
    if (v != AUCUN && v != noeudOrigine && directionAuNoeud(noeudOrigine, noeudCible, v) == GAUCHE) return true;
  }
  return false;
}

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
      if (ligneQuittee && centreSurNoir && millis() - debut >= dureeMin) { ligneTrouvee = true; break; }
    }
    clignoter(led, dernierCligno);
    renvoyerSiBesoin(sens * VITESSE_PIVOT, -sens * VITESSE_PIVOT, dernierEnvoi);

    unsigned long arret = gererInterruptions(false);
    if (arret) {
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
  return true;
}

void relancerSuivi() {
  ordreMoteurPrecedent = ORDRE_AUCUN;
  derniereDetectionLigne = millis();
}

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
  if (!surArete && destination == noeudCible) {
    envoyer("ARR " + String(destination));
    return;
  }
  if (!calculerItineraire(destination)) {
    envoyer("ERR CHEMIN " + String(destination));
    return;
  }
  arriveeSignalee = false;
  eteindreToutesLesLed();
  envoyer("ACK GO " + String(destination));
  envoyerItineraire();
  navigationEnCours = true;
  enPause = false;
  quitterDepart();
}

void traverserToutDroit() {
  passerAuNoeudSuivant();
  enTraversee = true;
  debutTraversee = millis();
  horodatageG2 = horodatageC = horodatageD2 = 0;
  horodatageFinVirage = millis();
  envoyerPosition();
}

void traiterIntersection(bool gauche, bool droite) {
  if (actions[indexChemin] == TOUT_DROIT) {
    traverserToutDroit();
    return;
  }

  avancerAuCentre(gauche, droite);
  arreterMoteurs();
  delay(DUREE_ARRET);

  int noeud = chemin[indexChemin];
  int action = actions[indexChemin];
  surArete = false;

  if (action == ARRIVEE) {
    navigationEnCours = false;
    eteindreToutesLesLed();
    arriveeSignalee = true;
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
  if (etat == 0xFF) return;

  bool gauche = false, droite = false;
  if (detecteIntersection(etat, gauche, droite)) {
    traiterIntersection(gauche, droite);
    return;
  }

  if (enTraversee) {
    bool brancheSousBarrette = (etat & (BIT_G2 | BIT_D2)) != 0;
    if (brancheSousBarrette && millis() - debutTraversee < timeoutTraversee) return;
    enTraversee = false;
  }

  int ordre;
  if (etat != 0) {
    positionLigne = calculerPositionLigne(etat);
    derniereDetectionLigne = millis();
    ordre = positionLigne;
  } else if (millis() - derniereDetectionLigne > DELAI_PERTE_LIGNE) {
    ordre = ORDRE_ARRET;
  } else {
    ordre = (positionLigne == 0) ? ORDRE_RECHERCHE : positionLigne;
  }

  if (ordre == ordreMoteurPrecedent && millis() - horodatageOrdre < INTERVALLE_RENVOI_ORDRE) return;
  ordreMoteurPrecedent = ordre;
  horodatageOrdre = millis();

  if (ordre == ORDRE_ARRET) {
    arreterMoteurs();
  } else if (ordre == ORDRE_RECHERCHE) {
    appliquerVitessesMoteurs(vitesseRecherche, vitesseRecherche);
  } else {
    int lente = vitesseMax - ecartVitesseRoues[abs(positionLigne)];
    if (positionLigne < 0) appliquerVitessesMoteurs(lente, vitesseMax);
    else appliquerVitessesMoteurs(vitesseMax, lente);
  }
}

// ===================== Obstacle =====================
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
    prochainBip = millis() + random(120, 500);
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
    envoyer("ERR GO PENDANT UNE MANOEUVRE");
  } else if (ligne.startsWith("GO")) {
    String argument = ligne.substring(2);
    argument.trim();
    demarrerNavigation(argument.length() ? argument.toInt() : ARRIVEE_PAR_DEFAUT);
  } else if (ligne.startsWith("INIT")) {
    traiterInit(ligne.substring(4));
  } else if (ligne.startsWith("VMAX")) {
    traiterVitesseMax(ligne.substring(4));
    } else if (ligne == "STOP") {
    navigationEnCours = false;   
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

// ===================== Wi-Fi : gestion unique =====================
// S'occupe de : (1) reconnexion WiFi périodique, (2) reconnexion TCP au PC,
// (3) lecture des ordres. Non bloquant. Appelé dans loop() et dans les manœuvres.
void gererWifi() {
  // 1) WiFi : reconnexion ANTI-RAFALE (une fois toutes les ~3 s, jamais en continu)
  if (WiFi.status() != WL_CONNECTED) {
    if (millis() - dernierEssaiWifi >= INTERVALLE_RECONNEXION) {
      dernierEssaiWifi = millis();
      WiFi.disconnect();
      WiFi.begin(SSID_RESEAU, PASS_RESEAU);
      Serial.println(">>> Reconnexion WiFi...");
    }
    return;  // pas d'IP : on ne tente pas le TCP
  }

  // IP encore invalide (DHCP pas terminé) : attendre
  if (WiFi.localIP() == IPAddress(0, 0, 0, 0)) {
    return;
  }

  // 2) TCP vers le PC, anti-rafale
  if (!pc.connected()) {
    if (millis() - dernierEssaiCo >= INTERVALLE_RECONNEXION) {
      dernierEssaiCo = millis();
      pc.stop();
      if (pc.connect(IP_SERVEUR, PORT_SERVEUR)) {
        Serial.println(">>> Connecté au PC !");
        envoyer("HELLO");          // → ligne « 1 HELLO » (envoyer préfixe l'ID)
      } else {
        Serial.println("Échec connexion PC, nouvel essai...");
      }
    }
    return;
  }

  // 3) Lecture des ordres
  while (pc.available() > 0) {
    char c = pc.read();
    if (c == '\n') {
      traiterLigne(tamponReception);
      tamponReception = "";
    } else if (c != '\r') {
      tamponReception += c;
      if (tamponReception.length() > 64) tamponReception = "";
    }
  }
}

// ===================== Programme =====================
void setup() {
  Serial.begin(9600);
  WiFi.end();
  delay(500);
  Serial.print(F(">>> Version firmware WiFi : "));
  Serial.println(WiFi.firmwareVersion());

  pinMode(BUZZER_PIN, OUTPUT);
  digitalWrite(BUZZER_PIN, LOW);
  const int LEDS[3] = { LED_GAUCHE, LED_DROITE, LED_ARRIERE };
  for (int i = 0; i < 3; i++) {
    pinMode(LEDS[i], OUTPUT);
    digitalWrite(LEDS[i], HIGH);
  }
  randomSeed(analogRead(A1) + millis());

  for (int i = 0; i < 5; i++) pinMode(PINS_CAPTEURS[i], INPUT);
  appliquerVitesseMax(VITESSE_MAX_DEFAUT);

  delay(2000);
  Motor.begin(ADRESSE_I2C_DRIVER);
  delay(500);

  // Connexion au hotspot : UNE seule tentative, avec attente du DHCP
  WiFi.disconnect();
  delay(200);
  WiFi.begin(SSID_RESEAU, PASS_RESEAU);
  Serial.print("Connexion au hotspot [");
  Serial.print(SSID_RESEAU);
  Serial.print("]...");

  unsigned long t = millis();
  while (WiFi.status() != WL_CONNECTED && millis() - t < 15000) {
    delay(500);
    Serial.print(".");
  }

  if (WiFi.status() == WL_CONNECTED) {
    // Attente de l'IP (le DHCP peut arriver juste après WL_CONNECTED)
    unsigned long t2 = millis();
    while ((WiFi.localIP() == IPAddress(0, 0, 0, 0)) && millis() - t2 < 5000) {
      delay(200);
    }
    Serial.println(" OK, IP robot : " + String(WiFi.localIP()));
  } else {
    Serial.println(" ECHEC (verifie le hotspot)");
  }

  dernierEssaiWifi = millis();
  dernierEssaiCo = millis();
  derniereDetectionLigne = millis();
}

void loop() {
  gererWifi();       // WiFi + connexion PC + lecture ordres (non bloquant)

  // Battement de cœur : signale au PC qu'on est toujours en vie.
  // Sans lui, un robot brutalement coupé resterait « connecté » côté PC.
  if (pc.connected() && millis() - dernierHeartbeat >= PERIODE_HEARTBEAT) {
    dernierHeartbeat = millis();
    envoyer("PING");
  }

  gererObstacle();
  bipObstacleAleatoire();
  if (arriveeSignalee) warning();

  if (navigationEnCours && !obstacle && !enPause) {
    suivreLigne();
  }
}