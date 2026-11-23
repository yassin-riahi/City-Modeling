/*
 * ACAR – Suiveur de ligne à 5 capteurs
 * Uno R4 WiFi + Base Shield (5 V) + Grove I2C Motor Driver V1.3 (lib 1.0.1)
 * Principe : position de la ligne (-4 à +4) -> correction des vitesses.
 * Ruban (19 mm) plus étroit que l'écart des capteurs (32,5 mm) :
 * si aucun capteur ne voit la ligne, on garde la dernière correction.
 */

#include <Grove_I2C_Motor_Driver.h>

#define I2C_ADDRESS 0x0f   // adresse par défaut du driver

// ---- Ports : G2, G1, C, D1, D2 (de gauche à droite, vu depuis la voiture) ----
const int PINS[5] = {2, 5, 6, 7, 8};

// ---- Réglages ----
const int NOIR   = 1;                 // valeur lue sur le ruban (LED éteinte)
const int V_LENT = 25;                // tout droit quand la ligne quitte le centre
const unsigned long T_PERDUE = 1200;   // ms sans ligne avant l'arrêt
const unsigned long T_RENVOI = 200;   // ms : renvoi de l'ordre (le driver peut en perdre)

// Vitesses selon l'écart à la ligne (0 = centre, 4 = bord) ; négatif = marche arrière
//                    écart :   0    1    2    3    4
const int V_INT[5] =        { 30,  15, -10, -30, -40 };  // roue côté ligne
const int V_EXT[5] =        { 30,  40,  45,  50,  55 };  // roue opposée

// ---- État ----
int  ordrePrec = -999;          // dernier ordre envoyé
unsigned long tOrdre = 0;       // instant de cet envoi
int  position = 0;              // dernière position connue (-4 à +4)
unsigned long tDerniereVue = 0; // dernière fois où la ligne a été vue

// ================= Moteurs =================

void moteurs(int gauche, int droite) {
  Motor.speed(MOTOR1, constrain(droite, -100, 100)); // MOTOR1 = droite
  Motor.speed(MOTOR2, constrain(gauche, -100, 100)); // MOTOR2 = gauche
}

void stopper() {
  Motor.stop(MOTOR1);
  Motor.stop(MOTOR2);
}

// ================= Capteurs =================

// 5 capteurs -> 1 octet (bit 4 = G2 ... bit 0 = D2), 1 = ligne vue
byte lireCapteurs() {
  byte e = 0;
  for (int i = 0; i < 5; i++) e = (e << 1) | (digitalRead(PINS[i]) == NOIR);
  return e;
}

// Anti-parasites : deux lectures identiques à 10 ms d'intervalle, sinon 0xFF
byte lireEtatConfirme() {
  byte a = lireCapteurs();
  delay(5); // TEST
  byte b = lireCapteurs();
  return (a == b) ? a : 0xFF;
}

// Capteurs actifs côte à côte ? (10100 = reflet, ignoré)
bool contigus(byte e) {
  if (e == 0) return true;
  while ((e & 1) == 0) e >>= 1;
  return (e & (e + 1)) == 0;
}

// Position = moyenne des capteurs actifs (G2 = -4, G1 = -2, C = 0, D1 = +2, D2 = +4)
int calculerPosition(byte e) {
  const int POIDS[5] = {-4, -2, 0, 2, 4};
  int somme = 0, n = 0;
  for (int i = 0; i < 5; i++)
    if (e & (1 << (4 - i))) { somme += POIDS[i]; n++; }
  return somme / n;
}

// ================= Suivi de ligne =================

void suivreLigne() {
  byte e = lireEtatConfirme();
  if (e == 0xFF || !contigus(e)) return;   // lecture douteuse : on garde l'action en cours

  // ordre : -4..+4 = correction, 50 = tout droit lent, 100 = arrêt
  int ordre;
  if (e != 0) {                                   // ligne vue
    position = calculerPosition(e);
    tDerniereVue = millis();
    ordre = position;
  }
  else if (millis() - tDerniereVue > T_PERDUE) ordre = 100;  // ligne perdue
  else if (position == 0)                      ordre = 50;   // côté inconnu
  else                                         ordre = position; // garde la correction

  // Envoi seulement si l'ordre change, ou toutes les 200 ms
  if (ordre == ordrePrec && millis() - tOrdre < T_RENVOI) return;
  ordrePrec = ordre;
  tOrdre = millis();

  if (ordre == 100)     stopper();
  else if (ordre == 50) moteurs(V_LENT, V_LENT);
  else {
    int ecart = abs(position);
    if (position < 0) moteurs(V_INT[ecart], V_EXT[ecart]);  // ligne à gauche
    else              moteurs(V_EXT[ecart], V_INT[ecart]);  // ligne à droite / centre
  }
}

// ================= Programme =================

void setup() {
  for (int i = 0; i < 5; i++) pinMode(PINS[i], INPUT);
  Motor.begin(I2C_ADDRESS);
  delay(500);
  tDerniereVue = millis();   // évite un faux "ligne perdue" au démarrage
}

void loop() {
  suivreLigne();
}