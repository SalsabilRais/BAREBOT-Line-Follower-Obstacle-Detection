#include <Servo.h>
// ==========================================
// 1. RÉGLAGES COMPÉTITION (CONTOURNEMENT EN BIAIS)
// ==========================================
const int ETAT_NOIR          = HIGH; // 1 sur le noir, 0 sur le blanc 
const int VITESSE_LIGNE      = 95;   // Vitesse en ligne droite
const int VITESSE_VIRAGE     = 215;  // Couple élevé pour éviter de caler sur carrelage
const int VITESSE_RECHERCHE  = 95;   // Approche lente pour attraper la ligne noire
const int SEUIL_OBSTACLE     = 28;   // Arrêt devant l'obstacle à <= 28 cm
const int SEUIL_COTE_LIBRE   = 25;   // Espace minimal libre sur le côté (en cm)
const int TEMPS_PIVOT_30     = 260;  // Angle de départ pour s'écarter
const int TEMPS_ECART_BIAIS  = 650;  // Avance en biais pour dégager l'obstacle
const int TEMPS_DEPASSEMENT  = 650;  // Avance parallèle pour dépasser l'obstacle
const int TEMPS_RETOUR_ANGLE = 420;  // Angle plus grand pour revenir franchement vers la ligne
const int TEMPS_REALIGNEMENT = 180;  // Petit redressement final sur la ligne
// ==========================================
// 2. BRANCHEMENTS
// ==========================================
const int ENA = 11, IN1 = 10, IN2 = 9; // Moteurs Gauche
const int ENB = 3,  IN3 = 6,  IN4 = 5; // Moteurs Droite
const int IR_GAUCHE  = 4;
const int IR_DROIT   = 2;
const int TRIG_PIN   = A0;
const int ECHO_PIN   = A1;
Servo servoTete;
const int SERVO_PIN  = A2;
const int BOUTON_PIN = 12;
const int LED_BLEUE  = 8;
bool robotActif = false;
bool dernierEtatBouton = HIGH;
unsigned long dernierPing = 0;
void setup() {
  pinMode(ENA, OUTPUT); pinMode(IN1, OUTPUT); pinMode(IN2, OUTPUT);
  pinMode(ENB, OUTPUT); pinMode(IN3, OUTPUT); pinMode(IN4, OUTPUT);
  pinMode(IR_GAUCHE, INPUT);
  pinMode(IR_DROIT, INPUT);
  pinMode(TRIG_PIN, OUTPUT);
  pinMode(ECHO_PIN, INPUT);
  pinMode(BOUTON_PIN, INPUT_PULLUP);
  pinMode(LED_BLEUE, OUTPUT);
  digitalWrite(LED_BLEUE, LOW);
  servoTete.attach(SERVO_PIN);
  servoTete.write(90); // Centre
  stopper();
}
void loop() {
  // 1. Bouton Marche / Arrêt
  if (boutonAppuye()) {
    robotActif = !robotActif;
    digitalWrite(LED_BLEUE, robotActif ? HIGH : LOW);
    if (!robotActif) {
      stopper();
      servoTete.write(90);
    }
    delay(250);
  }
  if (!robotActif) {
    stopper();
    return;
  }
  // 2. Vérification d'obstacle rapide (toutes les 80 ms)
  if (millis() - dernierPing >= 80) {
    dernierPing = millis();
    long dist = mesurerDistance();
    if (dist > 0 && dist <= SEUIL_OBSTACLE) {
      gererObstacle();
      return;
    }
  }
  // 3. Suivi de ligne noire (IR encadrant la ligne)
  bool gNoir = (digitalRead(IR_GAUCHE) == ETAT_NOIR);
  bool dNoir = (digitalRead(IR_DROIT)  == ETAT_NOIR);
  if (!gNoir && !dNoir) {
    avancer(VITESSE_LIGNE);        // 0 | 0 -> tout droit
  } else if (gNoir && !dNoir) {
    pivoterGauche(VITESSE_VIRAGE); // 1 | 0 -> tourne à gauche
  } else if (!gNoir && dNoir) {
    pivoterDroite(VITESSE_VIRAGE); // 0 | 1 -> tourne à droite
  } else {
    avancer(VITESSE_RECHERCHE);    // 1 | 1 -> avance doucement
  }
}
// ==========================================
// GESTION DE L'OBSTACLE : DROITE -> SINON GAUCHE -> SINON STOP
// ==========================================
void gererObstacle() {
  stopper();
  // Clignotement rapide LED bleue = obstacle confirmé
  for (int i = 0; i < 2; i++) {
    digitalWrite(LED_BLEUE, LOW);  delay(100);
    digitalWrite(LED_BLEUE, HIGH); delay(100);
  }
  // 1. Balayage à DROITE (20° pour préserver le servo SG90)
  servoTete.write(20);
  delay(450);
  long distDroite = mesurerDistanceFiable();
  if (distDroite > SEUIL_COTE_LIBRE) {
    servoTete.write(90);
    delay(300);
    contournerObstacle(true);
    return;
  }
  // 2. Droite occupée -> Balayage à GAUCHE (160°)
  servoTete.write(160);
  delay(650);
  long distGauche = mesurerDistanceFiable();
  servoTete.write(90);
  delay(350);
  if (distGauche > SEUIL_COTE_LIBRE) {
    contournerObstacle(false);
  } else {
    // 3. Droite ET gauche occupées -> Arrêt
    stopper();
    robotActif = false;
    digitalWrite(LED_BLEUE, LOW);
  }
}
// ==========================================
// CONTOURNEMENT (true = DROITE, false = GAUCHE)
// ==========================================
void contournerObstacle(bool parLaDroite) {
  // 1. Pivot de départ vers le côté libre
  if (parLaDroite) pivoterDroite(VITESSE_VIRAGE);
  else             pivoterGauche(VITESSE_VIRAGE);
  if (!attendre(TEMPS_PIVOT_30)) return;
 // 2. Avancer en biais pour dégager l'obstacle
  avancer(VITESSE_LIGNE);
  if (!attendre(TEMPS_ECART_BIAIS)) return;
  // 3. Pivot dans le sens opposé (parallèle à la piste)
  if (parLaDroite) pivoterGauche(VITESSE_VIRAGE);
  else             pivoterDroite(VITESSE_VIRAGE);
  if (!attendre(TEMPS_PIVOT_30)) return;
  // 4. Avancer pour dépasser l'obstacle
  avancer(VITESSE_LIGNE);
  if (!attendre(TEMPS_DEPASSEMENT)) return;
  // 5. Pivot PLUS GRAND vers la ligne noire pour être sûr de la retrouver
  if (parLaDroite) pivoterGauche(VITESSE_VIRAGE);
  else             pivoterDroite(VITESSE_VIRAGE);
  if (!attendre(TEMPS_RETOUR_ANGLE)) return;
  // 6. Recherche active de la ligne noire (max 2,5 secondes)
  unsigned long debutRecherche = millis();
  while (millis() - debutRecherche < 2500) {
    if (boutonAppuye()) {
      robotActif = false;
      digitalWrite(LED_BLEUE, LOW);
      stopper();
      return;
    }
    if (digitalRead(IR_GAUCHE) == ETAT_NOIR || digitalRead(IR_DROIT) == ETAT_NOIR) {
      break;
    }
    avancer(VITESSE_RECHERCHE);
    delay(5);
  }
  // 7. Ligne retrouvée -> Petit redressement dans l'axe de la ligne
  stopper();
  delay(60);
  if (parLaDroite) pivoterDroite(VITESSE_VIRAGE);
  else             pivoterGauche(VITESSE_VIRAGE);
  attendre(TEMPS_REALIGNEMENT);
  stopper();
}
// ==========================================
// FONCTIONS UTILITAIRES
// ==========================================
long mesurerDistance() {
  digitalWrite(TRIG_PIN, LOW);
  delayMicroseconds(4);
  digitalWrite(TRIG_PIN, HIGH);
  delayMicroseconds(10);
  digitalWrite(TRIG_PIN, LOW);
  long duree = pulseIn(ECHO_PIN, HIGH, 8000);
  if (duree == 0) return 999;
  return duree * 0.034 / 2;
}
long mesurerDistanceFiable() {
  long a = mesurerDistance(); delay(15);
  long b = mesurerDistance(); delay(15);
  long c = mesurerDistance();
  if ((a <= b && b <= c) || (c <= b && b <= a)) return b;
  if ((b <= a && a <= c) || (c <= a && a <= b)) return a;
  return c;
}
bool attendre(unsigned long ms) {
  unsigned long debut = millis();
  while (millis() - debut < ms) {
    if (boutonAppuye()) {
      robotActif = false;
      digitalWrite(LED_BLEUE, LOW);
      stopper();
      return false;
    }
    delay(5);
  }
  stopper();
  delay(80);
  return true;
}
bool boutonAppuye() {
  bool etat = digitalRead(BOUTON_PIN);
  bool appui = (etat == LOW && dernierEtatBouton == HIGH);
  dernierEtatBouton = etat;
  return appui;
}
void avancer(int v) {
  digitalWrite(IN1, HIGH); digitalWrite(IN2, LOW); analogWrite(ENA, v);
  digitalWrite(IN3, HIGH); digitalWrite(IN4, LOW); analogWrite(ENB, v);
}
void pivoterDroite(int v) {
  digitalWrite(IN1, HIGH); digitalWrite(IN2, LOW); analogWrite(ENA, v);
  digitalWrite(IN3, LOW);  digitalWrite(IN4, HIGH); analogWrite(ENB, v);
}
void pivoterGauche(int v) {
  digitalWrite(IN1, LOW);  digitalWrite(IN2, HIGH); analogWrite(ENA, v);
  digitalWrite(IN3, HIGH); digitalWrite(IN4, LOW); analogWrite(ENB, v);
}
void stopper() {
  digitalWrite(IN1, LOW); digitalWrite(IN2, LOW); analogWrite(ENA, 0);
  digitalWrite(IN3, LOW); digitalWrite(IN4, LOW); analogWrite(ENB, 0);
}
