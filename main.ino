/*
 * ACAR – Suiveur de ligne 5 capteurs + navigation BFS + communication Wi-Fi
 * Uno R4 WiFi + Grove Base Shield (5 V) + Grove I2C Motor Driver V1.3 + Sharp GP2Y0A21
 *
 * Phase 4 : le robot se met en point d'accès Wi-Fi.
 *   - Le PC maître envoie  GO <nœud>  /  BFS <nœud>  /  STOP  /  RESUME
 *   - Le robot renvoie      POS <nœud>  (à chaque intersection)
 *                          ARR <nœud>  (destination atteinte)
 *                          ITIN ...    (itinéraire calculé, pour le check)
 *
 * Circuit : 13 nœuds (0 = départ), voir PDF « City modeling » Phase 3.
 */

#include "Grove_I2C_Motor_Driver.h"
#include <SharpIR.h>
#include <WiFiS3.h>                 // lib Wi-Fi intégrée de l'Uno R4 WiFi

// ===================== Matériel =====================
#define ADRESSE_I2C_DRIVER 0x0F
const int PINS_CAPTEURS[5] = {2, 5, 6, 7, 8};   // G2, G1, C, D1, D2 (vu depuis la voiture)
SharpIR sharp(SharpIR::GP2Y0A21YK0F, A0);

const byte BIT_G2 = 0b10000, BIT_G1 = 0b01000, BIT_C = 0b00100, BIT_D1 = 0b00010, BIT_D2 = 0b00001;
const int  VALEUR_NOIR = 1;

// ===================== Vitesses (-100..100) =====================
const int VITESSE_MAX          = 40;
const int VITESSE_RECHERCHE    = VITESSE_MAX * 8 / 10;
const int VITESSE_INTERSECTION = 10;
const int ECART_VITESSE_ROUES[5] = {0, 25, 55, 80, 95};

// ===================== Suivi de ligne =====================
const unsigned long DELAI_PERTE_LIGNE       = 1000;
const unsigned long INTERVALLE_RENVOI_ORDRE = 200;

// ===================== Intersection =====================
const unsigned long FENETRE_INTERSECTION      = 90;
const unsigned long DELAI_IGNORE_INTERSECTION = 400;
const unsigned long DISTANCE_CENTRAGE_MM         = 130;
const unsigned long DISTANCE_LECTURE_BRANCHES_MM = 40;
const unsigned long VITESSE_LENTE_MM_S           = 100;
const unsigned long DUREE_AVANCE_CENTRAGE  = DISTANCE_CENTRAGE_MM * 1000 / VITESSE_LENTE_MM_S;
const unsigned long DUREE_LECTURE_BRANCHES = DISTANCE_LECTURE_BRANCHES_MM * 1000 / VITESSE_LENTE_MM_S;
const unsigned long DUREE_ARRET = 200;
const int VITESSE_PIVOT           = 60;
const int VITESSE_PIVOT_DEMARRAGE = 70;
const unsigned long DUREE_DEMARRAGE_PIVOT = 80;
const unsigned long DUREE_PIVOT_MIN       = 200;
const unsigned long TIMEOUT_PIVOT         = 2500;

// ===================== Obstacle =====================
const int SEUIL_ARRET  = 20;
const int SEUIL_REPART = 25;
const unsigned long PERIODE_SHARP = 50;

// ===================== Navigation (BFS / Pathfinding) =====================
// ── Valeurs par défaut (remplacées par les ordres Wi-Fi) ───────
#define DEPART  0     // point de départ (toujours 0, orienté vers le nœud 1)
#define ARRIVEE 5     // destination par défaut au démarrage autonome
// ─────────────────────────────────────────────────────────────────

#define NB_NOEUDS 13

// Coordonnées (abscisses, ordonnées). Le nœud 0 est à l'EST du nœud 1
// (le véhicule démarre en 0 « en direction du nœud 1 », donc cap initial = ouest).
const int COORD_X[NB_NOEUDS] = {3, 2, 0, 0, 0, 2, 2, 5, 5, 7, 7, 7, 5};
const int COORD_Y[NB_NOEUDS] = {4, 4, 4, 2, 0, 0, 2, 0, 2, 0, 2, 4, 4};

// Voisins de chaque nœud (= arêtes du graphe). -1 = pas de voisin.
const int VOISINS[NB_NOEUDS][4] = {
  { 1, -1, -1, -1},   // 0
  { 2,  6, 12, -1},   // 1
  { 1,  3, -1, -1},   // 2
  { 2,  4,  6, -1},   // 3
  { 3,  5, -1, -1},   // 4
  { 4,  6,  7, -1},   // 5
  { 1,  3,  5,  8},   // 6
  { 5,  8,  9, -1},   // 7
  { 6,  7, 10, 12},   // 8
  { 7, 10, -1, -1},   // 9
  { 8,  9, 11, -1},   // 10
  {10, 12, -1, -1},   // 11
  { 1,  8, 11, -1},   // 12
};

int chemin[NB_NOEUDS];      // nœuds successifs de l'itinéraire
int longueurChemin = 0;
int indexChemin = 0;
bool destinationAtteinte = false;
int  destinationCourante = ARRIVEE;   // modifiable par Wi-Fi
bool navigationEnCours   = true;       // false si le PC n'a pas encore ordonné

// ===================== Wi-Fi =====================
const char* SSID_AP   = "ACAR-Robot";     // nom du point d'accès
const char* PASS_AP   = "acarpass123";    // mot de passe (>= 8 caractères)
WiFiServer serveur(80);                   // serveur TCP
WiFiClient pc;                            // connexion persistante vers le PC maître
String tamponReception = "";              // buffer de ligne entrante

// ===================== État =====================
const int ORDRE_ARRET = 100, ORDRE_RECHERCHE = 50, ORDRE_AUCUN = -999;
int ordreMoteurPrecedent = ORDRE_AUCUN;
unsigned long horodatageOrdre = 0;
int positionLigne = 0;
unsigned long derniereDetectionLigne = 0;

unsigned long horodatageG2 = 0, horodatageC = 0, horodatageD2 = 0;
unsigned long horodatageFinVirage = 0;
bool brancheGaucheVue = false, brancheDroiteVue = false;

bool arrete = false;
unsigned long horodatageSharp = 0;

// ===================== BFS (parcours en largeur) =====================
bool creerItineraire(int depart, int arrivee) {
  int parent[NB_NOEUDS];
  bool visite[NB_NOEUDS];
  for (int i = 0; i < NB_NOEUDS; i++) { parent[i] = -1; visite[i] = false; }

  int file[NB_NOEUDS];
  int debut = 0, fin = 0;
  file[fin++] = depart;
  visite[depart] = true;

  while (debut < fin) {
    int courant = file[debut++];
    if (courant == arrivee) break;
    for (int i = 0; i < 4; i++) {
      int v = VOISINS[courant][i];
      if (v != -1 && !visite[v]) {
        visite[v] = true;
        parent[v] = courant;
        file[fin++] = v;
      }
    }
  }

  if (!visite[arrivee]) return false;

  longueurChemin = 0;
  for (int n = arrivee; n != -1; n = parent[n])
    chemin[longueurChemin++] = n;
  for (int i = 0; i < longueurChemin / 2; i++) {
    int tmp = chemin[i];
    chemin[i] = chemin[longueurChemin - 1 - i];
    chemin[longueurChemin - 1 - i] = tmp;
  }
  return true;
}

// ===================== Décision de direction (vecteurs) =====================
int directionAuNoeud(int precedent, int courant, int suivant) {
  int ax = COORD_X[courant] - COORD_X[precedent];
  int ay = COORD_Y[courant] - COORD_Y[precedent];
  int bx = COORD_X[suivant] - COORD_X[courant];
  int by = COORD_Y[suivant] - COORD_Y[courant];

  long croise = (long)ax * by - (long)ay * bx;
  if (croise > 0) return -1;
  if (croise < 0) return  1;
  return 0;
}

// ===================== Moteurs =====================
void appliquerVitessesMoteurs(int gauche, int droite) {
  Motor.speed(MOTOR1, constrain(droite, -100, 100));   // MOTOR1 = droite
  Motor.speed(MOTOR2, constrain(gauche, -100, 100));   // MOTOR2 = gauche
}

void arreterMoteurs() {
  Motor.stop(MOTOR1);
  Motor.stop(MOTOR2);
}

void pivoter(int sens, int vitesse) {
  appliquerVitessesMoteurs(sens * vitesse, -sens * vitesse);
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
  const int POIDS[5] = {-4, -2, 0, 2, 4};
  int somme = 0, nombre = 0;
  for (int i = 0; i < 5; i++)
    if (etat & (1 << (4 - i))) { somme += POIDS[i]; nombre++; }
  return nombre ? somme / nombre : 0;
}

int lireDistance() {
  return max(sharp.getDistance(), sharp.getDistance());
}

// ===================== Détection d'intersection =====================
bool vuRecemment(unsigned long h, unsigned long maintenant) {
  return h && maintenant - h < FENETRE_INTERSECTION;
}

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

// ===================== Manœuvre d'intersection =====================
void renvoyerSiBesoin(int gauche, int droite, unsigned long &dernierEnvoi) {
  if (millis() - dernierEnvoi >= INTERVALLE_RENVOI_ORDRE) {
    appliquerVitessesMoteurs(gauche, droite);
    dernierEnvoi = millis();
  }
}

bool avancerAuCentre(bool &gauche, bool &droite) {
  appliquerVitessesMoteurs(VITESSE_INTERSECTION, VITESSE_INTERSECTION);
  unsigned long debut = millis(), dernierEnvoi = debut;
  byte dernierEtat = 0;

  while (millis() - debut < DUREE_AVANCE_CENTRAGE) {
    byte e = lireCapteursConfirmes();
    if (e != 0xFF) {
      if (millis() - debut < DUREE_LECTURE_BRANCHES) {
        if (e & BIT_G2) gauche = true;
        if (e & BIT_D2) droite = true;
      }
      dernierEtat = e;
    }
    renvoyerSiBesoin(VITESSE_INTERSECTION, VITESSE_INTERSECTION, dernierEnvoi);
    delay(3);
  }
  return (dernierEtat & (BIT_G1 | BIT_C | BIT_D1)) != 0;
}

void pivoterVersBranche(int sens) {
  unsigned long debut = millis();
  pivoter(sens, VITESSE_PIVOT_DEMARRAGE);
  delay(DUREE_DEMARRAGE_PIVOT);
  pivoter(sens, VITESSE_PIVOT);
  unsigned long dernierEnvoi = millis();
  bool ligneQuittee = false;

  while (millis() - debut < TIMEOUT_PIVOT) {
    byte e = lireCapteursConfirmes();
    if (e != 0xFF) {
      bool centreSurNoir = (e & BIT_C) != 0;
      if (!centreSurNoir) ligneQuittee = true;
      if (ligneQuittee && centreSurNoir && millis() - debut >= DUREE_PIVOT_MIN) break;
    }
    renvoyerSiBesoin(sens * VITESSE_PIVOT, -sens * VITESSE_PIVOT, dernierEnvoi);
    delay(3);
  }
  arreterMoteurs();
  delay(100);
}

void reinitialiserApresVirage() {
  positionLigne = 0;
  derniereDetectionLigne = millis();
  ordreMoteurPrecedent = ORDRE_AUCUN;
  horodatageOrdre = 0;
  horodatageG2 = horodatageC = horodatageD2 = 0;
  brancheGaucheVue = brancheDroiteVue = false;
  horodatageFinVirage = millis();
}

void tournerAIntersection() {
  bool gauche = brancheGaucheVue, droite = brancheDroiteVue;
  avancerAuCentre(gauche, droite);
  arreterMoteurs();
  delay(DUREE_ARRET);

  indexChemin++;
  int sens = 0;

  if (indexChemin >= longueurChemin - 1) {
    destinationAtteinte = true;
    arreterMoteurs();
    envoyer("ARR " + String(chemin[indexChemin]));       
  } else {
    int precedent = chemin[indexChemin - 1];
    int courant   = chemin[indexChemin];
    int suivant   = chemin[indexChemin + 1];
    sens = directionAuNoeud(precedent, courant, suivant);
    if (sens != 0) pivoterVersBranche(sens);
    envoyer("POS " + String(courant));                    
  }

  reinitialiserApresVirage();
}

// ===================== Suivi de ligne =====================
void suivreLigne() {
  byte etat = lireCapteursConfirmes();
  if (etat == 0xFF) return;

  if (detecteIntersection(etat)) { tournerAIntersection(); return; }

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
    appliquerVitessesMoteurs(VITESSE_RECHERCHE, VITESSE_RECHERCHE);
  } else {
    int lente = VITESSE_MAX - ECART_VITESSE_ROUES[abs(positionLigne)];
    if (positionLigne < 0) appliquerVitessesMoteurs(lente, VITESSE_MAX);
    else                   appliquerVitessesMoteurs(VITESSE_MAX, lente);
  }
}

// ===================== Obstacle =====================
void gererObstacle() {
  if (millis() - horodatageSharp < PERIODE_SHARP) return;
  horodatageSharp = millis();

  int d = lireDistance();
  if (!arrete && d < SEUIL_ARRET) {
    arrete = true;
    arreterMoteurs();
  } else if (arrete && d > SEUIL_REPART && navigationEnCours) {
    arrete = false;
    ordreMoteurPrecedent = ORDRE_AUCUN;
    derniereDetectionLigne = millis();
  }
}

// ===================== Wi-Fi : envoi / réception =====================
void envoyer(String msg) {
  if (pc.connected()) {
    pc.println(msg);
    pc.flush();          
  }
}


void demarrerNavigation(int dest) {
  destinationCourante = dest;
  indexChemin = 0;
  destinationAtteinte = false;
  navigationEnCours = true;
  arrete = false;
  ordreMoteurPrecedent = ORDRE_AUCUN;
  derniereDetectionLigne = millis();

  if (!creerItineraire(DEPART, dest)) {
    destinationAtteinte = true;          
    arreterMoteurs();
    envoyer("ERR pas de chemin vers " + String(dest));
    return;
  }
}


void envoyerItineraire() {
  String it = "ITIN";
  for (int i = 0; i < longueurChemin; i++) {
    it += " " + String(chemin[i]);
  }
  envoyer(it);
}

void traiterLigne(String ligne) {
  ligne.trim();
  Serial.print(">>> ordre reçu : "); Serial.println(ligne);
  if (ligne.length() == 0) return;

  if (ligne.startsWith("GO")) {
    int dest = ligne.substring(2).toInt();
    demarrerNavigation(dest);
    envoyer("ACK GO " + String(dest));
    envoyerItineraire();
  }
  else if (ligne.startsWith("BFS")) {
    int dest = ligne.substring(3).toInt();
    demarrerNavigation(dest);
    envoyerItineraire();
  }
  else if (ligne == "STOP") {
    arrete = true;
    navigationEnCours = false;
    arreterMoteurs();
    envoyer("ACK STOP");
  }
  else if (ligne == "RESUME") {
    arrete = false;
    navigationEnCours = true;
    ordreMoteurPrecedent = ORDRE_AUCUN;
    derniereDetectionLigne = millis();
    envoyer("ACK RESUME");
  }
}


void gererWifi() {
  if (!pc || !pc.connected()) {          
    WiFiClient nouveau = serveur.available();
    if (nouveau) pc = nouveau;           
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
// ===================== Programme =====================
void setup() {
  Serial.begin(9600);
  delay(2000);
  Serial.println("Boot ACAR Phase 4");
  Serial.println("1 - capteurs");          

  for (int i = 0; i < 5; i++) pinMode(PINS_CAPTEURS[i], INPUT);
  Serial.println("2 - capteurs OK");

  Serial.println("3 - Motor.begin...");
  delay(2000); 
  Motor.begin(ADRESSE_I2C_DRIVER);

  Serial.println("4 - Motor.begin OK");

  delay(500);
  derniereDetectionLigne = millis();

  Serial.println("5 - WiFi.disconnect...");
  WiFi.disconnect();
  Serial.println("6 - disconnect OK");

  Serial.println("7 - WiFi.beginAP...");
  int statut = WiFi.beginAP(SSID_AP, PASS_AP);
  Serial.print("8 - Statut AP : ");
  Serial.println(statut);

  Serial.print("IP robot : ");
  Serial.println(WiFi.localIP());
  serveur.begin();
  Serial.println("9 - serveur OK");

  demarrerNavigation(ARRIVEE);
  envoyerItineraire();
  Serial.println("10 - pret");
}
void loop() {
  gererWifi();      
  gererObstacle();

  if (!arrete && navigationEnCours && !destinationAtteinte) {
    suivreLigne();
  }
}