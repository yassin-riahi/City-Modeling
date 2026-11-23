/*
 * ACAR – Suiveur de ligne à 5 capteurs + détection d'intersection
 * Uno R4 WiFi + Base Shield (5 V) + Grove I2C Motor Driver V1.3
 */

#include "Grove_I2C_Motor_Driver.h"   // fournit l'objet `Motor`, MOTOR1, MOTOR2
#include <Wire.h>

#define ADRESSE_I2C_DRIVER 0x0f      // adresse I2C par défaut du driver moteur

// ---- Ports des 5 capteurs (gauche -> droite, vu depuis la voiture) ----
const int PINS_CAPTEURS[5] = {2, 5, 6, 7, 8};

// ---- Réglages du suivi de ligne ----
const int VALEUR_NOIR = 1;                 // valeur lue quand le capteur est sur le ruban
const int VITESSE_RECHERCHE = 25;          // vitesse en ligne droite (recherche de ligne)
const unsigned long DELAI_PERTE_LIGNE = 1200;      // ms sans ligne avant arrêt complet
const unsigned long INTERVALLE_RENVOI_ORDRE = 200; // ms min avant de renvoyer le même ordre


// écart :                                    0    1    2    3    4
const int VITESSE_ROUE_COTE_LIGNE[5] = { 30, 15, -10, -30, -40 };
const int VITESSE_ROUE_OPPOSEE[5]    = { 30, 40,  45,  50,  55 };

// ---- Intersection ----
const int   SENS_INTERSECTION    = 1;    // 1 = tourner à droite, -1 = à gauche
const int   VITESSE_PIVOT        = 40;   // vitesse des roues pendant la rotation
const float TEMPS_AVANCE_CENTRAGE = 0.12; // s : avance pour placer la barrette sur l'intersection
const int   TIMEOUT_PIVOT        = 2500; // ms : sécurité si la ligne n'est jamais retrouvée

// ---- État global ----
int ordreMoteurPrecedent = -999;         // dernier ordre moteur envoyé (évite les répétitions)
unsigned long horodatageOrdre = 0;       // moment du dernier envoi d'ordre
int positionLigne = 0;                   // position de la ligne sur la barrette (-4 à +4)
unsigned long derniereDetectionLigne = 0; // moment où la ligne a été vue pour la dernière fois

// ---- État de l'intersection ----
bool pivotEnCours = false;               // vrai pendant la rotation sur place
unsigned long horodatageFinPivot = 0;    // instant limite de fin de rotation

// ================= Moteurs =================
// Envoie une vitesse à chaque roue, bornée entre -100 et +100.
//   gauche / droite = vitesse demandée pour chaque roue.
void appliquerVitessesMoteurs(int gauche, int droite) {
  Motor.speed(MOTOR1, constrain(droite, -100, 100)); 
  Motor.speed(MOTOR2, constrain(gauche, -100, 100)); 
}

void arreterMoteurs() {
  Motor.stop(MOTOR1);
  Motor.stop(MOTOR2);
}

// ================= Capteurs =================
// Lit les 5 capteurs et code le résultat en binaire :
//   bit 4 = G2 (extrême gauche), bit 3 = G1, bit 2 = C (centre),
//   bit 1 = D1, bit 0 = D2 (extrême droite).
//   Un bit à 1 = le capteur voit le noir.
byte lireCapteursBruts() {
  byte etat = 0;
  for (int i = 0; i < 5; i++)
    etat = (etat << 1) | (digitalRead(PINS_CAPTEURS[i]) == VALEUR_NOIR);
  return etat;
}

// Deux lectures à 5 ms d'intervalle : on ne garde le résultat que si les deux
// sont identiques. Sinon on renvoie 0xFF (= "lecture douteuse") pour ne pas
// réagir au bruit / aux reflets.
byte lireCapteursConfirmes() {
  byte a = lireCapteursBruts();
  delay(5);
  byte b = lireCapteursBruts();
  return (a == b) ? a : 0xFF;
}

// ---- Intersection : détection du carrefour ----
// Malin à comprendre : on détecte une intersection quand les capteurs
// G1 G2 C = HIGH .

bool detecteIntersection(byte etatCapteurs) {
  bool extremiteGauche = (etatCapteurs & 0b10000) != 0; // G2 voit le noir
  bool centre         = (etatCapteurs & 0b00100) != 0; // C  voit le noir
  bool extremiteDroite = (etatCapteurs & 0b00001) != 0; // D2 voit le noir
  return extremiteGauche && centre && extremiteDroite;
}

// ---- Intersection : sortie de virage ----
// Renvoie true si le capteur C est le seul à voir la ligne. Condition de
// sortie : on est de nouveau aligné sur une ligne droite (le centre actif,
// tous les autres inactifs), donc on peut reprendre le suivi normal.
// `0b11011` = tous les bits sauf le centre ; si « centre && aucun autre »,
// alors c'est bon.
bool estRecentre(byte etatCapteurs) {
  bool centreActif = (etatCapteurs & 0b00100) != 0;
  bool autreActif  = (etatCapteurs & 0b11011) != 0; // au moins un autre capteur
  return centreActif && !autreActif;
}

// Calcule la position de la ligne : moyenne pondérée des capteurs actifs,
// de -4 (extrême gauche) à +4 (extrême droite). Plusieurs capteurs peuvent
// voir le ruban à la fois (ligne épaisse) ; on moyenne leurs poids.
// Renvoie 0 si aucun capteur ne voit la ligne.
int calculerPositionLigne(byte etatCapteurs) {
  const int POIDS[5] = {-4, -2, 0, 2, 4};  // poids symétrique de chaque capteur
  int somme = 0;
  int nombre = 0;
  for (int i = 0; i < 5; i++) {
    // `1 << (4 - i)` : bit du capteur i (i=0 → bit 4 = G2, … i=4 → bit 0 = D2)
    if (etatCapteurs & (1 << (4 - i))) {
      somme += POIDS[i];
      nombre++;
    }
  }
  return nombre ? somme / nombre : 0;
}

// ================= Suivi de ligne =================
void suivreLigne() {
  byte etat = lireCapteursConfirmes();

  // Détection d'intersection PRIORITAIRE : on tourne avant de corriger.
  if (detecteIntersection(etat)) {
    tournerAIntersection();
    return;
  }

  // Lecture douteuse (bruit) : on ne change rien à l'action en cours.
  if (etat == 0xFF) return;

  int ordre; // valeur qui décidera de l'action des moteurs

  if (etat != 0) {
    // La ligne est visible : mise à jour de la position et de l'horodatage.
    positionLigne = calculerPositionLigne(etat);
    derniereDetectionLigne = millis();
    ordre = positionLigne;
  } else if (millis() - derniereDetectionLigne > DELAI_PERTE_LIGNE) {
    // Ligne absente depuis trop longtemps → arrêt.
    ordre = 100;
  } else if (positionLigne == 0) {
    // Ligne perdue mais pas encore au-delà du délai, et position inconnue
    // → on avance doucement tout droit pour tenter de la retrouver.
    ordre = 50;
  } else {
    // Ligne perdue ponctuellement : on conserve la dernière correction.
    ordre = positionLigne;
  }

  // Anti-répétition : ne renvoie pas le même ordre avant l'intervalle min.
  if (ordre == ordreMoteurPrecedent &&
      millis() - horodatageOrdre < INTERVALLE_RENVOI_ORDRE) return;
  ordreMoteurPrecedent = ordre;
  horodatageOrdre = millis();

  // Application de l'ordre décidé.
  if (ordre == 100) {
    arreterMoteurs();
  } else if (ordre == 50) {
    appliquerVitessesMoteurs(VITESSE_RECHERCHE, VITESSE_RECHERCHE);
  } else {
    int ecart = abs(positionLigne);
    if (positionLigne < 0) {
      // Ligne à gauche : la roue gauche (côté ligne) ralentit / recule.
      appliquerVitessesMoteurs(VITESSE_ROUE_COTE_LIGNE[ecart],
                               VITESSE_ROUE_OPPOSEE[ecart]);
    } else {
      // Ligne à droite : la roue droite (côté ligne) ralentit / recule.
      appliquerVitessesMoteurs(VITESSE_ROUE_OPPOSEE[ecart],
                               VITESSE_ROUE_COTE_LIGNE[ecart]);
    }
  }
}

// ---- Intersection : avancer puis pivoter ----
// 4 étapes : (1) avancer pour centrer, (2) pivoter sur place, (3) attendre
// d'être recentré, (4) reprendre le suivi normal.
void tournerAIntersection() {
  // 1) Avance pour amener la barrette pile sur le carrefour.
  appliquerVitessesMoteurs(VITESSE_PIVOT, VITESSE_PIVOT);
  delay((unsigned long)(TEMPS_AVANCE_CENTRAGE * 1000));
  arreterMoteurs();
  delay(150); // petite pause de stabilisation

  // 2) Pivot sur place : roues en opposition pour tourner sans avancer.
  pivotEnCours = true;
  horodatageFinPivot = millis() + TIMEOUT_PIVOT;
  int sens = SENS_INTERSECTION; // 1 = droite, -1 = gauche
  appliquerVitessesMoteurs(-sens * VITESSE_PIVOT, sens * VITESSE_PIVOT);

  // 3) Polling : on laisse le moteur tourner pendant qu'on surveille les
  //    capteurs. On sort dès que la barrette est recentrée, ou par sécurité
  //    si le délai est dépassé.
  while (pivotEnCours) {
    if (millis() > horodatageFinPivot) break; // timeout de sécurité
    if (estRecentre(lireCapteursConfirmes())) break;
    delay(5);
  }

  // 4) Reprise du suivi sur la nouvelle ligne.
  arreterMoteurs();
  pivotEnCours = false;
  positionLigne = 0;
  derniereDetectionLigne = millis(); // évite le faux « ligne perdue »
  ordreMoteurPrecedent = -999;       // force un ré-envoi d'ordre
  horodatageOrdre = 0;

  suivreLigne();
}

// ================= Programme =================
void setup() {
  for (int i = 0; i < 5; i++) pinMode(PINS_CAPTEURS[i], INPUT);
  Motor.begin(ADRESSE_I2C_DRIVER);
  delay(500);
  derniereDetectionLigne = millis();
}

void loop() {
  suivreLigne();
}