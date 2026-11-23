/*
 * ACAR – Suiveur de ligne 5 capteurs, intersections à direction aléatoire, arrêt sur obstacle
 * Uno R4 WiFi + Grove Base Shield (5 V) + Grove I2C Motor Driver V1.3 + Sharp GP2Y0A21
 */
 
#include "Grove_I2C_Motor_Driver.h"
#include <SharpIR.h>
 
// ===================== Matériel =====================
#define ADRESSE_I2C_DRIVER 0x0f
const int PINS_CAPTEURS[5] = {2, 5, 6, 7, 8};   // G2, G1, C, D1, D2 (vu depuis la voiture)
const int PIN_ALEATOIRE    = A1;                // entrée analogique libre (graine du hasard)
SharpIR sharp(SharpIR::GP2Y0A21YK0F, A0);
 
// Bits de l'état capteurs (1 = noir). Préfixe BIT_ : D1/D2 sont déjà des noms de broches sur l'Uno R4.
const byte BIT_G2 = 0b10000, BIT_G1 = 0b01000, BIT_C = 0b00100, BIT_D1 = 0b00010, BIT_D2 = 0b00001;
const int  VALEUR_NOIR = 1;
 
// ===================== Vitesses (-100..100) =====================
const int VITESSE_MAX          = 40;
const int VITESSE_RECHERCHE    = VITESSE_MAX * 8 / 10;
const int VITESSE_INTERSECTION = 10;
const int ECART_VITESSE_ROUES[5] = {0, 25, 55, 80, 95};   // réduction roue côté ligne selon |écart|
 
// ===================== Suivi de ligne =====================
const unsigned long DELAI_PERTE_LIGNE       = 1000;  // ms sans ligne avant arrêt
const unsigned long INTERVALLE_RENVOI_ORDRE = 200;   // ms : renvoi périodique (le driver peut perdre un ordre)
 
// ===================== Intersection =====================
const bool AUTORISER_TOUT_DROIT = true;               // false = toujours tourner aux T / croix
const unsigned long FENETRE_INTERSECTION      = 90;   // ms : écart max entre G2 (ou D2) et C
const unsigned long DELAI_IGNORE_INTERSECTION = 400;  // ms : pas de détection juste après un virage
// Avance de centrage (calculée en distance)
const unsigned long DISTANCE_CENTRAGE_MM         = 130;  // barrette -> centre de rotation
const unsigned long DISTANCE_LECTURE_BRANCHES_MM = 40;   // on cherche encore l'autre branche sur cette distance
const unsigned long VITESSE_LENTE_MM_S           = 100;  // vitesse réelle à VITESSE_INTERSECTION
const unsigned long DUREE_AVANCE_CENTRAGE  = DISTANCE_CENTRAGE_MM * 1000 / VITESSE_LENTE_MM_S;
const unsigned long DUREE_LECTURE_BRANCHES = DISTANCE_LECTURE_BRANCHES_MM * 1000 / VITESSE_LENTE_MM_S;
const unsigned long DUREE_ARRET = 200;                // ms d'immobilisation avant le pivot
// Pivot
const int VITESSE_PIVOT           = 60;
const int VITESSE_PIVOT_DEMARRAGE = 70;               // coup de démarrage (frottements 4WD)
const unsigned long DUREE_DEMARRAGE_PIVOT = 80;
const unsigned long DUREE_PIVOT_MIN       = 200;      // évite d'accepter la ligne tout droit (croix)
const unsigned long TIMEOUT_PIVOT         = 2500;
 
// ===================== Obstacle =====================
const int SEUIL_ARRET  = 20;                          // cm
const int SEUIL_REPART = 25;                          // cm (hystérésis)
const unsigned long PERIODE_SHARP = 50;               // ms
 
// ===================== État =====================
const int ORDRE_ARRET = 100, ORDRE_RECHERCHE = 50, ORDRE_AUCUN = -999;
int ordreMoteurPrecedent = ORDRE_AUCUN;
unsigned long horodatageOrdre = 0;
int positionLigne = 0;                                // -4 (gauche) .. +4 (droite)
unsigned long derniereDetectionLigne = 0;
 
unsigned long horodatageG2 = 0, horodatageC = 0, horodatageD2 = 0;  // dernier passage sur le noir
unsigned long horodatageFinVirage = 0;
bool brancheGaucheVue = false, brancheDroiteVue = false;
 
bool arrete = false;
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
 
// sens -1 = gauche, +1 = droite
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
  return max(sharp.getDistance(), sharp.getDistance());   // 2 mesures proches requises pour s'arrêter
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
 
// ===================== Manœuvre d'intersection =====================
// Renvoie l'ordre courant toutes les INTERVALLE_RENVOI_ORDRE ms
void renvoyerSiBesoin(int gauche, int droite, unsigned long &dernierEnvoi) {
  if (millis() - dernierEnvoi >= INTERVALLE_RENVOI_ORDRE) {
    appliquerVitessesMoteurs(gauche, droite);
    dernierEnvoi = millis();
  }
}
 
// Étape 2 : avance lente jusqu'au centre du carrefour en relevant les sorties disponibles.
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
 
// Tirage équiprobable parmi les sorties présentes : -1 gauche, +1 droite, 0 tout droit
int choisirDirection(bool gauche, bool droite, bool toutDroit) {
  int choix[3], n = 0;
  if (gauche) choix[n++] = -1;
  if (droite) choix[n++] = 1;
  if (toutDroit && AUTORISER_TOUT_DROIT) choix[n++] = 0;
  return n ? choix[random(n)] : 0;
}
 
// Étape 4 : pivot jusqu'à ce que C quitte la ligne puis retrouve une branche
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
 
// Étape 5 : remise à zéro avant la reprise du suivi
void reinitialiserApresVirage() {
  positionLigne = 0;
  derniereDetectionLigne = millis();
  ordreMoteurPrecedent = ORDRE_AUCUN;
  horodatageOrdre = 0;
  horodatageG2 = horodatageC = horodatageD2 = 0;
  brancheGaucheVue = brancheDroiteVue = false;
  horodatageFinVirage = millis();
}
 
// Détection -> avance au centre -> arrêt -> tirage -> pivot -> reprise
void tournerAIntersection() {
  bool gauche = brancheGaucheVue, droite = brancheDroiteVue;
  bool toutDroit = avancerAuCentre(gauche, droite);
 
  arreterMoteurs();                      // étape 3
  delay(DUREE_ARRET);
 
  int sens = choisirDirection(gauche, droite, toutDroit);
  if (sens != 0) pivoterVersBranche(sens);
 
  reinitialiserApresVirage();
}
 
// ===================== Suivi de ligne =====================
void suivreLigne() {
  byte etat = lireCapteursConfirmes();
  if (etat == 0xFF) return;                               // lecture douteuse : on garde l'action
 
  if (detecteIntersection(etat)) { tournerAIntersection(); return; }
 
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
  if (!arrete && d < SEUIL_ARRET) {
    arrete = true;
    arreterMoteurs();
  } else if (arrete && d > SEUIL_REPART) {
    arrete = false;
    ordreMoteurPrecedent = ORDRE_AUCUN;    // renvoi immédiat d'un ordre
    derniereDetectionLigne = millis();     // pas de faux « ligne perdue » à la reprise
  }
}
 
// ===================== Programme =====================
void setup() {
  for (int i = 0; i < 5; i++) pinMode(PINS_CAPTEURS[i], INPUT);
  randomSeed(analogRead(PIN_ALEATOIRE) ^ micros());
  Motor.begin(ADRESSE_I2C_DRIVER);
  delay(500);
  derniereDetectionLigne = millis();
}
 
void loop() {
  gererObstacle();
  if (!arrete) suivreLigne();
}
 