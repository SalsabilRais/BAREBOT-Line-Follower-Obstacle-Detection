#include <Servo.h>

// Moteurs GAUCHE (L298N Motor A)
const int ENA = 11;
const int IN1 = 10;
const int IN2 = 9;

// Moteurs DROITE (L298N Motor B)
const int ENB = 3;
const int IN3 = 6;
const int IN4 = 5;

// Vitesses (0 à 255)
#define s 110 // Vitesse en ligne droite
#define t 145 // Vitesse en virage / pivot

// Capteurs IR (Suivi de ligne)
const int IRSensorLeft = 4;
const int IRSensorRight = 2;

// Capteur Ultrason HC-SR04
const int trigPin = A0;
const int echoPin = A1;

// Servomoteur
Servo monServo;
const int servoPin = A2;

// Bouton poussoir jaune
const int buttonPin = 12;
bool robotActif = false;
bool dernierEtatBouton = HIGH;

// --- PARAMÈTRES DE CONTOURNEMENT ---
const int distanceDetection = 20;    // Détection à 20 cm
const int tempsVirage90 = 430;       // Durée pour pivoter de 90°
const int tempsDecalageCote = 600;   // Durée pour s'écarter sur le côté
const int tempsLongerObstacle = 950; // Durée pour dépasser l'obstacle
const int tempsRetourLigne = 320;    // Durée du pivot vers la ligne noire

void setup() {
  pinMode(ENA, OUTPUT);
  pinMode(IN1, OUTPUT);
  pinMode(IN2, OUTPUT);
  pinMode(ENB, OUTPUT);
  pinMode(IN3, OUTPUT);
  pinMode(IN4, OUTPUT);

  pinMode(IRSensorLeft, INPUT);
  pinMode(IRSensorRight, INPUT);

  pinMode(trigPin, OUTPUT);
  pinMode(echoPin, INPUT);

  pinMode(buttonPin, INPUT_PULLUP);

  monServo.attach(servoPin);
  monServo.write(90); // Capteur ultrason fixe droit devant

  stopMotors();
  Serial.begin(9600);
}

void loop() {
  // 1. Bouton Marche / Arrêt
  bool etatBouton = digitalRead(buttonPin);
  if (etatBouton == LOW && dernierEtatBouton == HIGH) {
    robotActif = !robotActif;
    delay(250);
  }
  dernierEtatBouton = etatBouton;

  if (!robotActif) {
    stopMotors();
    return;
  }

  // 2. Détection d'obstacle à 20 cm ou moins
  long distance = mesurerDistance();
  if (distance > 0 && distance <= distanceDetection) {
    contournerEtRevenir();
    return;
  }

  // 3. Suivi de ligne normal
  bool leftSensor = digitalRead(IRSensorLeft);
  bool rightSensor = digitalRead(IRSensorRight);

  if (leftSensor == LOW && rightSensor == LOW) {
    moveForward();
  }
  else if (leftSensor == LOW && rightSensor == HIGH) {
    turnRight();
  }
  else if (leftSensor == HIGH && rightSensor == LOW) {
    turnLeft();
  }
  else {
    stopMotors();
  }

  delay(10);
}

// --- MANŒUVRE DE CONTOURNEMENT ET RETOUR SUR LA LIGNE ---
void contournerEtRevenir() {
  // Freinage actif (court recul) pour casser l'élan et ne pas toucher l'obstacle
  moveBackward();
  delay(100);
  stopMotors();
  delay(200);

  // 1. Tourner à droite (~90°) pour quitter la ligne
  turnRight();
  delay(tempsVirage90);
  stopMotors();
  delay(100);

  // 2. Avancer sur le côté pour dégager la largeur de l'obstacle
  moveForward();
  delay(tempsDecalageCote);
  stopMotors();
  delay(100);

  // 3. Tourner à gauche (~90°) pour se mettre parallèle à la ligne
  turnLeft();
  delay(tempsVirage90);
  stopMotors();
  delay(100);

  // 4. Avancer pour dépasser complètement l'obstacle
  moveForward();
  delay(tempsLongerObstacle);
  stopMotors();
  delay(100);

  // 5. Tourner à gauche (~65°) pour se diriger vers la ligne noire
  turnLeft();
  delay(tempsRetourLigne);

  // 6. Avancer jusqu'à ce qu'un capteur IR touche la ligne noire
  while (digitalRead(IRSensorLeft) == LOW && digitalRead(IRSensorRight) == LOW) {
    if (digitalRead(buttonPin) == LOW) { // Arrêt d'urgence via le bouton
      robotActif = false;
      stopMotors();
      delay(250);
      return;
    }
    moveForward();
    delay(10);
  }

  // 7. Ligne retrouvée : redresser légèrement à droite pour remettre le robot dans l'axe
  turnRight();
  delay(180);
}

long mesurerDistance() {
  digitalWrite(trigPin, LOW);
  delayMicroseconds(2);
  digitalWrite(trigPin, HIGH);
  delayMicroseconds(10);
  digitalWrite(trigPin, LOW);

  long duree = pulseIn(echoPin, HIGH, 15000);
  if (duree == 0) return 999;
  return duree * 0.034 / 2;
}

void moveForward() {
  digitalWrite(IN1, HIGH);
  digitalWrite(IN2, LOW);
  analogWrite(ENA, s);

  digitalWrite(IN3, HIGH);
  digitalWrite(IN4, LOW);
  analogWrite(ENB, s);
}

void moveBackward() {
  digitalWrite(IN1, LOW);
  digitalWrite(IN2, HIGH);
  analogWrite(ENA, s);

  digitalWrite(IN3, LOW);
  digitalWrite(IN4, HIGH);
  analogWrite(ENB, s);
}

void turnRight() {
  digitalWrite(IN1, HIGH);
  digitalWrite(IN2, LOW);
  analogWrite(ENA, t);

  digitalWrite(IN3, LOW);
  digitalWrite(IN4, HIGH);
  analogWrite(ENB, t);
}

void turnLeft() {
  digitalWrite(IN1, LOW);
  digitalWrite(IN2, HIGH);
  analogWrite(ENA, t);

  digitalWrite(IN3, HIGH);
  digitalWrite(IN4, LOW);
  analogWrite(ENB, t);
}

void stopMotors() {
  digitalWrite(IN1, LOW);
  digitalWrite(IN2, LOW);
  analogWrite(ENA, 0);

  digitalWrite(IN3, LOW);
  digitalWrite(IN4, LOW);
  analogWrite(ENB, 0);
}