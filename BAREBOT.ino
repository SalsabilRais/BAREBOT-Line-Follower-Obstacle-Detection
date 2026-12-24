#define F_CPU 16000000UL
#include <avr/io.h>
#include <avr/interrupt.h>
#include <util/delay.h>
#include <stdbool.h>

// ==========================================
// 1. RÉGLAGES COMPÉTITION (VERSIONS FINALES)
// ==========================================
#define ETAT_NOIR          1     // 1 sur le noir, 0 sur le blanc (passe à 0 si inversé)
#define VITESSE_LIGNE      80    // Vitesse en ligne droite (moins d'inertie sur le carrelage)
#define VITESSE_VIRAGE     230   // Couple élevé pour mordre les virages secs
#define VITESSE_RECHERCHE  85    // Approche lente pour rattraper la ligne
#define SEUIL_OBSTACLE     20    // Arrêt devant l'obstacle à <= 20 cm
#define SEUIL_COTE_LIBRE   25    // Espace minimal libre sur le côté (cm)

// Temps de contournement calibrés
#define TEMPS_PIVOT_30     340   // ms (pivot de départ vers le côté libre)
#define TEMPS_ECART_BIAIS  980   // ms (s'écarter en biais avec marge latérale)
#define TEMPS_DEPASSEMENT  1350  // ms (longer l'obstacle + 1~2 cm de sécurité)
#define TEMPS_RETOUR_ANGLE 280   // ms (angle doux ~45° pour revenir vers la ligne)
#define TEMPS_REALIGNEMENT 260   // ms (redressement franc dans l'axe une fois la ligne touchée)

// ==========================================
// 2. DÉFINITION DES BROCHES (REGISTRES AVR)
// ==========================================
#define ENA_PIN    PB3  // D11 (OC2A)
#define IN1_PIN    PB2  // D10
#define IN2_PIN    PB1  // D9

#define ENB_PIN    PD3  // D3  (OC2B)
#define IN3_PIN    PD6  // D6
#define IN4_PIN    PD5  // D5

#define IR_G_PIN   PD4  // D4
#define IR_D_PIN   PD2  // D2

#define TRIG_PIN   PC0  // A0
#define ECHO_PIN   PC1  // A1
#define SERVO_PIN  PC2  // A2

#define BOUTON_PIN PB4  // D12
#define LED_PIN    PB0  // D8

// ==========================================
// 3. VARIABLES GLOBALES
// ==========================================
volatile unsigned long compteur_ms = 0;
volatile unsigned int servo_impulsion_us = 1500; // 90° au démarrage
volatile bool servo_etat_haut = false;

bool robotActif = false;
bool dernierEtatBouton = true; // HIGH (pull-up interne)
unsigned long dernierPing = 0;

// Prototypes
void init_materiel(void);
void servo_ecrire_angle(unsigned char angle);
unsigned long millis_avr(void);
long mesurerDistance(void);
long mesurerDistanceFiable(void);
bool attendre(unsigned long ms);
bool boutonAppuye(void);
void gererObstacle(void);
void contournerObstacle(bool parLaDroite);
void avancer(unsigned char v);
void pivoterDroite(unsigned char v);
void pivoterGauche(unsigned char v);
void stopper(void);

// ==========================================
// 4. ROUTINES D'INTERRUPTION (ISR)
// ==========================================

// Timer0 en mode CTC : déclenché toutes les 1 ms
ISR(TIMER0_COMPA_vect) {
    compteur_ms++;
}

// Timer1 en mode CTC : génère le signal PWM 50 Hz du servomoteur sur PC2
// Prescaler = 8 => 1 tick = 0,5 µs (2 ticks = 1 µs)
ISR(TIMER1_COMPA_vect) {
    if (!servo_etat_haut) {
        PORTC |= (1 << SERVO_PIN);           // Début de l'impulsion (HIGH)
        OCR1A = (servo_impulsion_us * 2) - 1;
        servo_etat_haut = true;
    } else {
        PORTC &= ~(1 << SERVO_PIN);          // Fin de l'impulsion (LOW)
        OCR1A = ((20000 - servo_impulsion_us) * 2) - 1;
        servo_etat_haut = false;
    }
}

// ==========================================
// 5. INITIALISATION DU MATÉRIEL
// ==========================================
void init_materiel(void) {
    // --- Ports E/S ---
    DDRB |= (1 << ENA_PIN) | (1 << IN1_PIN) | (1 << IN2_PIN) | (1 << LED_PIN);
    DDRB &= ~(1 << BOUTON_PIN);
    PORTB |= (1 << BOUTON_PIN);   // Pull-up interne sur le bouton (D12)
    PORTB &= ~(1 << LED_PIN);     // LED bleue éteinte au départ

    DDRD |= (1 << ENB_PIN) | (1 << IN3_PIN) | (1 << IN4_PIN);
    DDRD &= ~((1 << IR_G_PIN) | (1 << IR_D_PIN));

    DDRC |= (1 << TRIG_PIN) | (1 << SERVO_PIN);
    DDRC &= ~(1 << ECHO_PIN);

    // --- Timer0 : Mode CTC pour 1 ms (F_CPU = 16 MHz, Prescaler = 64) ---
    TCCR0A = (1 << WGM01);
    TCCR0B = (1 << CS01) | (1 << CS00);
    OCR0A = 249;
    TIMSK0 = (1 << OCIE0A);

    // --- Timer1 : Mode CTC pour le servomoteur (Prescaler = 8 => 0,5 µs/tick) ---
    TCCR1A = 0;
    TCCR1B = (1 << WGM12) | (1 << CS11);
    OCR1A = 1000;
    TIMSK1 = (1 << OCIE1A);

    // --- Timer2 : Fast PWM sur OC2A (PB3/D11) et OC2B (PD3/D3), non inversé ---
    TCCR2A = (1 << COM2A1) | (1 << COM2B1) | (1 << WGM21) | (1 << WGM20);
    TCCR2B = (1 << CS22);
    OCR2A = 0;
    OCR2B = 0;

    sei(); // Autoriser globalement les interruptions

    servo_ecrire_angle(90);
    stopper();
}

// ==========================================
// 6. BOUCLE PRINCIPALE
// ==========================================
int main(void) {
    init_materiel();

    while (1) {
        // 1. Bouton Marche / Arrêt
        if (boutonAppuye()) {
            robotActif = !robotActif;
            if (robotActif) {
                PORTB |= (1 << LED_PIN);
            } else {
                PORTB &= ~(1 << LED_PIN);
                stopper();
                servo_ecrire_angle(90);
            }
            _delay_ms(250);
        }

        if (!robotActif) {
            stopper();
            continue;
        }

        // 2. Vérification d'obstacle rapide (toutes les 40 ms)
        if (millis_avr() - dernierPing >= 40) {
            dernierPing = millis_avr();
            long dist = mesurerDistance();
            if (dist > 0 && dist <= SEUIL_OBSTACLE) {
                stopper(); // Freinage immédiat avant tout clignotement ou mouvement du servo
                gererObstacle();
                continue;
            }
        }

        // 3. Suivi de ligne noire (IR encadrant la ligne)
        bool gNoir = (((PIND >> IR_G_PIN) & 1) == ETAT_NOIR);
        bool dNoir = (((PIND >> IR_D_PIN) & 1) == ETAT_NOIR);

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
    return 0;
}

// ==========================================
// 7. GESTION DE L'OBSTACLE : DROITE -> GAUCHE -> STOP
// ==========================================
void gererObstacle(void) {
    stopper();
    // Clignotement rapide LED bleue = obstacle confirmé
    for (int i = 0; i < 2; i++) {
        PORTB &= ~(1 << LED_PIN); _delay_ms(100);
        PORTB |=  (1 << LED_PIN); _delay_ms(100);
    }

    // 1. Balayage à DROITE (20°)
    servo_ecrire_angle(20);
    _delay_ms(450);
    long distDroite = mesurerDistanceFiable();
    if (distDroite > SEUIL_COTE_LIBRE) {
        servo_ecrire_angle(90);
        _delay_ms(300);
        contournerObstacle(true);
        return;
    }

    // 2. Droite occupée -> Balayage à GAUCHE (160°)
    servo_ecrire_angle(160);
    _delay_ms(650);
    long distGauche = mesurerDistanceFiable();
    servo_ecrire_angle(90);
    _delay_ms(350);

    if (distGauche > SEUIL_COTE_LIBRE) {
        contournerObstacle(false);
    } else {
        // 3. Droite ET gauche occupées -> Arrêt définitif
        stopper();
        robotActif = false;
        PORTB &= ~(1 << LED_PIN);
    }
}

// ==========================================
// 8. CONTOURNEMENT (true = DROITE, false = GAUCHE)
// ==========================================
void contournerObstacle(bool parLaDroite) {
    // 1. Pivot de départ vers le côté libre
    if (parLaDroite) pivoterDroite(VITESSE_VIRAGE);
    else             pivoterGauche(VITESSE_VIRAGE);
    if (!attendre(TEMPS_PIVOT_30)) return;

    // 2. S'écarter en biais pour dégager complètement l'obstacle
    avancer(VITESSE_LIGNE);
    if (!attendre(TEMPS_ECART_BIAIS)) return;

    // 3. Pivot dans le sens opposé (parallèle à la piste)
    if (parLaDroite) pivoterGauche(VITESSE_VIRAGE);
    else             pivoterDroite(VITESSE_VIRAGE);
    if (!attendre(TEMPS_PIVOT_30)) return;

    // 4. Avancer plus longtemps pour vraiment dépasser l'obstacle
    avancer(VITESSE_LIGNE);
    if (!attendre(TEMPS_DEPASSEMENT)) return;

    // 5. Pivot doux vers la ligne noire
    if (parLaDroite) pivoterGauche(VITESSE_VIRAGE);
    else             pivoterDroite(VITESSE_VIRAGE);
    if (!attendre(TEMPS_RETOUR_ANGLE)) return;

    // 6. Recherche active de la ligne noire (max 3,5 s)
    unsigned long debutRecherche = millis_avr();
    while (millis_avr() - debutRecherche < 3500) {
        if (boutonAppuye()) {
            robotActif = false;
            PORTB &= ~(1 << LED_PIN);
            stopper();
            return;
        }
        bool gNoir = (((PIND >> IR_G_PIN) & 1) == ETAT_NOIR);
        bool dNoir = (((PIND >> IR_D_PIN) & 1) == ETAT_NOIR);
        if (gNoir || dNoir) {
            break;
        }
        avancer(VITESSE_RECHERCHE);
        _delay_ms(5);
    }

    // 7. Ligne retrouvée -> Redressement dans l'axe
    stopper();
    _delay_ms(80);
    if (parLaDroite) pivoterDroite(VITESSE_VIRAGE);
    else             pivoterGauche(VITESSE_VIRAGE);
    attendre(TEMPS_REALIGNEMENT);
    stopper();
}

// ==========================================
// 9. FONCTIONS UTILITAIRES
// ==========================================
unsigned long millis_avr(void) {
    unsigned long m;
    cli();
    m = compteur_ms;
    sei();
    return m;
}

void servo_ecrire_angle(unsigned char angle) {
    if (angle > 180) angle = 180;
    unsigned int us = 544 + ((unsigned long)angle * (2400 - 544)) / 180;
    cli();
    servo_impulsion_us = us;
    sei();
}

// Mesure HC-SR04 avec timeout court de 8 ms
long mesurerDistance(void) {
    PORTC &= ~(1 << TRIG_PIN);
    _delay_us(4);
    PORTC |= (1 << TRIG_PIN);
    _delay_us(10);
    PORTC &= ~(1 << TRIG_PIN);

    unsigned long t = 0;
    while (!(PINC & (1 << ECHO_PIN))) {
        _delay_us(1);
        if (++t >= 8000) return 999;
    }

    unsigned long duree = 0;
    while (PINC & (1 << ECHO_PIN)) {
        _delay_us(1);
        if (++duree >= 8000) return 999;
    }

    return (long)(duree * 0.034 / 2);
}

long mesurerDistanceFiable(void) {
    long a = mesurerDistance(); _delay_ms(15);
    long b = mesurerDistance(); _delay_ms(15);
    long c = mesurerDistance();
    if ((a <= b && b <= c) || (c <= b && b <= a)) return b;
    if ((b <= a && a <= c) || (c <= a && a <= b)) return a;
    return c;
}

bool attendre(unsigned long ms) {
    unsigned long debut = millis_avr();
    while (millis_avr() - debut < ms) {
        if (boutonAppuye()) {
            robotActif = false;
            PORTB &= ~(1 << LED_PIN);
            stopper();
            return false;
        }
        _delay_ms(5);
    }
    stopper();
    _delay_ms(80);
    return true;
}

bool boutonAppuye(void) {
    bool etat = ((PINB & (1 << BOUTON_PIN)) != 0);
    bool appui = (!etat && dernierEtatBouton);
    dernierEtatBouton = etat;
    return appui;
}

void avancer(unsigned char v) {
    PORTB |=  (1 << IN1_PIN); PORTB &= ~(1 << IN2_PIN); OCR2A = v;
    PORTD |=  (1 << IN3_PIN); PORTD &= ~(1 << IN4_PIN); OCR2B = v;
}

void pivoterDroite(unsigned char v) {
    PORTB |=  (1 << IN1_PIN); PORTB &= ~(1 << IN2_PIN); OCR2A = v;
    PORTD &= ~(1 << IN3_PIN); PORTD |=  (1 << IN4_PIN); OCR2B = v;
}

void pivoterGauche(unsigned char v) {
    PORTB &= ~(1 << IN1_PIN); PORTB |=  (1 << IN2_PIN); OCR2A = v;
    PORTD |=  (1 << IN3_PIN); PORTD &= ~(1 << IN4_PIN); OCR2B = v;
}

void stopper(void) {
    PORTB &= ~((1 << IN1_PIN) | (1 << IN2_PIN)); OCR2A = 0;
    PORTD &= ~((1 << IN3_PIN) | (1 << IN4_PIN)); OCR2B = 0;
}
