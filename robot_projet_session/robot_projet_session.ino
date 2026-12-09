#include <MeAuriga.h>

#include <Adafruit_seesaw.h>

#include <ArduinoJson.h>
const unsigned long DUREE_TELEMETRIE = 1000;

unsigned long dernierEnvoiTelemetrie = 0;
const int AUCUN_CHECKPOINT = 0;
unsigned long chronoMission = 0;
int etatPrecedent = -1;

#define LEDNUM 12
#define LEDPIN 44

MeRGBLed led(PORT0, LEDNUM);

MeEncoderOnBoard Encoder_1(SLOT1);
MeEncoderOnBoard Encoder_2(SLOT2);

MeGyro gyro(0, 0x69);

#define NB_IR 5

Adafruit_seesaw ss;

unsigned long currentTime = 0;
String commande = "";
bool is_calibrated = false;

const int VITESSE_PIVOT_LIGNE = 60;
const int VITESSE_LIGNE = 60;
const float LIMITE_INTEGRALE = 1000;
const int SEUIL_LIGNE = 500;
const int SEUIL_BARRE = 500;
const float CONSIGNE_LIGNE = 0.0;
const unsigned long DELAI_FIN_LIGNE = 300;
const unsigned long DELAI_CONFIRMATION_BARRE = 40;
const int NB_CAPTEURS_PETIT_T = 3;        // au moins 3 capteurs sombres en même temps : barre courte (petit T) ou T abordé de travers
const unsigned long DELAI_PETIT_T = 800;  // ms : une perte de ligne moins de 800 ms après ce motif = un T, pas une fin de ligne
const float ANGLE_PIVOT_LIGNE = 162.0;
const unsigned long DELAI_STABILISATION = 300;
float integral = 0;
float lastError = 0;

//variables fonction tourner
const int VITESSE_PIVOT = 60;
const float COMPENSATION_INERTIE = 10.0;  // valeur de départ, à régler par test
const unsigned long DUREE_MAX_PIVOT = 5000;
bool pivotEnCours = false;
const float SEUIL_GYRO_IMMOBILE = 5.0;  // °/s : robot immobile, gz doit rester près de 0 (sinon gyroscope mal initialisé au démarrage)

//variables verification
const float DISTANCE_BLOQUE = 30.0;
const float ANGLE_PREMIER_COTE = 90.0;  // positif = droite (numéro d'étudiant pair)
const unsigned long DELAI_MESURE_VERIFICATION = 400;

//variables virage
const int CHECKPOINT_C = 3;
const float ANGLE_BALAYAGE = 45.0;  // ligne absente après un virage : la chercher en pivotant de 45° à gauche, puis de 90° à droite

//variables lecture rapide distance
const unsigned long DELAI_MAX_ECHO = 3500;  // µs, 50 cm = 2900 µs aller-retour
const float MICROSECONDES_PAR_CM = 58.0;
const float DISTANCE_AUCUN_OBJET = 400.0;

//variables recherche ligne
const int VITESSE_RECHERCHE = 60;

//variables mission
unsigned long debutChrono = 0;
bool chronoActif = false;
bool colisRecupere = false;
int nbEmbranchements = 0;  // nombre de T déjà rencontrés (le x de l'énoncé)

//variables checkpoints (A = 1, B = 2, C = 3, D = 4, E = 5, F = 6)
const int CHECKPOINT_A = 1;
const int CHECKPOINT_B = 2;
const int CHECKPOINT_E = 5;
const int CHECKPOINT_F = 6;

//variables demarrage
const unsigned long DUREE_ARC_EN_CIEL = 3000;
const unsigned long DUREE_COULEUR = 1000;
const unsigned long FIN_ROUGE = DUREE_ARC_EN_CIEL + DUREE_COULEUR;
const unsigned long FIN_JAUNE = FIN_ROUGE + DUREE_COULEUR;
const unsigned long FIN_VERT = FIN_JAUNE + DUREE_COULEUR;

//variables anneau de DEL
const unsigned long DELAI_ANIMATION = 50;
const int PAS_ARC_EN_CIEL = 8;
const int LUMINOSITE_ARC_EN_CIEL = 100;
const int TAILLE_ROUE = 256;  // nombre de couleurs sur la roue (0 à 255)
const int TIERS_ROUE = 85;    // la roue est coupée en 3 tiers
const int PAS_COULEUR = 3;    // 85 x 3 = 255
const int NB_DEL_SECTION = LEDNUM / 2;
const int DEL_AVANT_DEBUT = 1;  // vérifié sur le robot : les DEL 1 à 6 sont devant (côté capteur à ultrasons)
const int DEL_ARRIERE_DEBUT = DEL_AVANT_DEBUT + NB_DEL_SECTION;
// numéro d'étudiant 2414842 : avant-dernier chiffre pair, devant = avancement, derrière = colis
const int COULEUR_ROUGE[3] = { 255, 0, 0 };
const int COULEUR_JAUNE[3] = { 255, 180, 0 };
const int COULEUR_VERT[3] = { 0, 255, 0 };
const int COULEUR_ORANGE[3] = { 255, 60, 0 };
const int COULEUR_VIOLET[3] = { 50, 0, 50 };

//variables premier virage
const float ANGLE_PREMIER_VIRAGE = -90.0;  // négatif = gauche (étape 4 de l'énoncé)

//variables approche colis
const float DISTANCE_DETECTION_BOITE = 50.0;
const float DISTANCE_COLIS = 20.0;
const float COMPENSATION_APPROCHE = 0.0;  // cm d'élan à compenser pour s'arrêter à 20 cm, à régler par test
const int VITESSE_APPROCHE = 60;
const unsigned long DUREE_MAX_APPROCHE = 6000;
const unsigned long DELAI_CONFIRMATION_OBJET = 300;

//variables attentif
const float DISTANCE_SIGNALISATION = 50.0;
const int VITESSE_ATTENTIF = VITESSE_LIGNE;

//variables stationnement
const float DISTANCE_STATIONNEMENT = 15.0;  // cm : s'arrête à 15 cm de l'objet devant (à régler sur le parcours)
const int VITESSE_STATIONNEMENT = 60;
const unsigned long DUREE_MAX_STATIONNEMENT = 2000;   // ms : avance au plus 2 s s'il n'y a pas d'objet devant (à régler)
const unsigned long DELAI_PAUSE_STATIONNEMENT = 300;  // ms : pause après le pivot, la distance est alors mesurée face au stationnement

//variables mode manuel
const float DISTANCE_ARRIVEE = 10.0;

struct Capteur {
  int valeurMin = 1023;
  int valeurMax = 0;
  int valeurLue;
  int valeurNormalisee;
};

Capteur capteurs[NB_IR];

MeUltrasonicSensor capteurDistance(PORT_10);
float distanceActuelle = 0;

//CONSTANTE VITESSE
const int VITESSE_MIN = 50;
int vitesseCroisiere = VITESSE_LIGNE;

//buzzer
#define BUZZERPIN 45
const int RAPPORT_CYCLIQUE_KLAXON = 127;  // PWM à 50 % : le timer du microcontrôleur produit le son (environ 490 Hz) sans bloquer
const unsigned long DUREE_KLAXON = 200;
bool klaxonActif = false;
unsigned long debutKlaxon = 0;

void isr_process_encoder1(void) {
  if (digitalRead(Encoder_1.getPortB()) == 0) {
    Encoder_1.pulsePosMinus();
  } else {
    Encoder_1.pulsePosPlus();
  }
}

void isr_process_encoder2(void) {
  if (digitalRead(Encoder_2.getPortB()) == 0) {
    Encoder_2.pulsePosMinus();
  } else {
    Encoder_2.pulsePosPlus();
  }
}

enum Etat {
  ATTENTE,
  CALIB,
  DEMARRAGE,
  RECHERCHE_LIGNE,
  SUIVRE_LIGNE,
  VIRAGE,
  APPROCHE_COLIS,
  DEMI_TOUR,
  ATTENTIF,
  VERIFICATION,
  STATIONNEMENT,
  MANUEL,
  TERMINE
};

Etat etat = ATTENTE;

enum EtapeVerification {
  PIVOT_PREMIER_COTE,
  MESURE_PREMIER_COTE,
  PIVOT_SECOND_COTE,
  MESURE_SECOND_COTE
};

enum EtapeDemarrage {
  DEMARRAGE_ARC_EN_CIEL,
  DEMARRAGE_ROUGE,
  DEMARRAGE_JAUNE,
  DEMARRAGE_VERT
};

enum TypeVirage {
  VIRAGE_PREMIER,
  VIRAGE_EMBRANCHEMENT
};

TypeVirage typeVirage = VIRAGE_PREMIER;

enum EtapeVirage {
  PIVOT_PREMIER_VIRAGE,
  VERIFIER_LIGNE,
  BALAYAGE_GAUCHE,
  BALAYAGE_DROITE
};

enum EtapeStationnement {
  PIVOT_STATIONNEMENT,
  PAUSE_STATIONNEMENT,
  AVANCE_STATIONNEMENT
};

void setup() {
  // put your setup code here, to run once:
  attachInterrupt(Encoder_1.getIntNum(), isr_process_encoder1, RISING);
  attachInterrupt(Encoder_2.getIntNum(), isr_process_encoder2, RISING);

  gyro.begin();

  //Set PWM 8KHz
  TCCR1A = _BV(WGM10);
  TCCR1B = _BV(CS11) | _BV(WGM12);

  TCCR2A = _BV(WGM21) | _BV(WGM20);
  TCCR2B = _BV(CS21);

  Encoder_1.setPulse(9);
  Encoder_2.setPulse(9);
  Encoder_1.setRatio(39.267);
  Encoder_2.setRatio(39.267);
  Encoder_1.setPosPid(1.8, 0, 1.2);
  Encoder_2.setPosPid(1.8, 0, 1.2);
  Encoder_1.setSpeedPid(0.18, 0, 0);
  Encoder_2.setSpeedPid(0.18, 0, 0);

  Serial.begin(115200);
  led.setpin(LEDPIN);
  pinMode(BUZZERPIN, OUTPUT);

  if (!ss.begin()) {
    Serial.println("Erreur de connexion au LyneTracker");
    while (1)
      ;
  }
  Serial.println("Connexion réussie au LyneTracker!");
}

void loop() {
  // put your main code here, to run repeatedly:
  currentTime = millis();
  if (chronoActif) {
    chronoMission = currentTime - debutChrono;
  }
  lireDistance();
  mettreAJourKlaxon();

  if (currentTime - dernierEnvoiTelemetrie >= DUREE_TELEMETRIE) {
    dernierEnvoiTelemetrie = currentTime;
    envoyerTelemetrie(true, false, AUCUN_CHECKPOINT);
  }

  if ((int)etat != etatPrecedent) {
    etatPrecedent = (int)etat;
    envoyerTelemetrie(false, true, AUCUN_CHECKPOINT);
  }

  if (!suitLaLigne()) {
    Encoder_1.loop();
    Encoder_2.loop();
    gyro.update();
  }

  switch (etat) {
    case ATTENTE:
      gererAttente();
      break;
    case CALIB:
      gererCalib();
      break;
    case DEMARRAGE:
      gererDemarrage();
      break;
    case RECHERCHE_LIGNE:
      gererRechercheLigne();
      break;
    case SUIVRE_LIGNE:
      gererSuivreLigne();
      break;
    case VIRAGE:
      gererVirage();
      break;
    case APPROCHE_COLIS:
      gererApprocheColis();
      break;
    case DEMI_TOUR:
      gererDemiTour();
      break;
    case ATTENTIF:
      gererAttentif();
      break;
    case VERIFICATION:
      gererVerification();
      break;
    case STATIONNEMENT:
      gererStationnement();
      break;
    case MANUEL:
      gererManuel();
      break;
    case TERMINE:
      gererTermine();
      break;
  }
}

void gererAttente() {
  static bool premiereFois = true;

  if (premiereFois) {
    premiereFois = false;
    Serial.println("Etat : ATTENTE");
  }
  //transition
  if (commande == "cal" && gyroscopeImmobile()) {
    etat = CALIB;
    commande = "";
    premiereFois = true;
  } else if (commande == "cal") {
    commande = "";  // calibration refusée : le message est affiché par gyroscopeImmobile()
  } else if (commande == "go" && is_calibrated) {
    initialiserMission();
    etat = DEMARRAGE;
    commande = "";
    premiereFois = true;
  } else if (commande == "go" && !is_calibrated) {
    Serial.println("Calibration requise : envoyer C");
    commande = "";
  } else if (commande == "man") {
    etat = MANUEL;
    commande = "";
    premiereFois = true;
  } else if (commande == "stop") {
    commande = "";  // pas de mission à arrêter
  }
}

void gererCalib() {
  static bool premiereFois = true;
  static float anglePrecedent = 0;
  static float rotationTotale = 0;
  const float ROTATION_CIBLE = 360;
  const float COMPENSATION_INERTIE = 10;

  if (premiereFois) {
    premiereFois = false;
    is_calibrated = false;
    Serial.println("Etat : CALIB");

    for (int i = 0; i < NB_IR; i++) {
      capteurs[i].valeurMin = 1023;
      capteurs[i].valeurMax = 0;
    }

    rotationTotale = 0;
    anglePrecedent = gyro.getAngleZ();

    Encoder_1.setTarPWM(-VITESSE_PIVOT_LIGNE);
    Encoder_2.setTarPWM(-VITESSE_PIVOT_LIGNE);
  }

  calibrerCapteurs();

  float angleActuel = gyro.getAngleZ();
  float difference = angleActuel - anglePrecedent;
  if (difference > 180) difference -= 360;
  if (difference < -180) difference += 360;
  rotationTotale += difference;
  anglePrecedent = angleActuel;

  bool termine = (abs(rotationTotale) >= ROTATION_CIBLE - COMPENSATION_INERTIE);
  bool arret = (commande == "stop");

  if (termine || arret) {
    Encoder_1.setTarPWM(0);
    Encoder_2.setTarPWM(0);
    if (termine) is_calibrated = true;
    commande = "";
    etat = ATTENTE;
    premiereFois = true;
  }
}

void lireCapteurs() {
  for (int i = 0; i < NB_IR; i++) {
    int val = ss.analogRead(i);
    capteurs[i].valeurLue = val;
  }
}

void calibrerCapteurs() {
  lireCapteurs();
  for (int i = 0; i < NB_IR; i++) {
    if (capteurs[i].valeurLue < capteurs[i].valeurMin) capteurs[i].valeurMin = capteurs[i].valeurLue;
    if (capteurs[i].valeurLue > capteurs[i].valeurMax) capteurs[i].valeurMax = capteurs[i].valeurLue;
  }
}

double capteurLectureNormalisee(int index) {
  double valeur = ((capteurs[index].valeurLue - capteurs[index].valeurMin) * 1.0) / (capteurs[index].valeurMax - capteurs[index].valeurMin) * 1000.0;
  return constrain(valeur, 0, 1000);
}

void normaliserValeurs() {
  for (int i = 0; i < NB_IR; i++) {
    capteurs[i].valeurNormalisee = capteurLectureNormalisee(i);
  }
}

float calculerPositionLigne() {
  float numerateur = 0;
  float denominateur = 0;
  float position;

  for (int i = 0; i < NB_IR; i++) {
    float valeur = 1000 - capteurs[i].valeurNormalisee;
    numerateur += valeur * (i - 2);
    denominateur += valeur;
  }

  position = numerateur / denominateur * 1000;
  return position;
}

float computePID(float position, float consigne) {
  const float kp = 0.1;
  const float ki = 0.01;
  const float kd = 0.01;

  float error = position - consigne;

  integral += error;
  integral = constrain(integral, -LIMITE_INTEGRALE, LIMITE_INTEGRALE);

  float derivative = error - lastError;
  lastError = error;

  float output = kp * error + ki * integral + kd * derivative;

  return output;
}

//demi tour pour continuer a suivre la ligne
void gererDemiTour() {
  static bool premiereFois = true;
  static bool enPivot = false;
  static unsigned long tempsArret = 0;
  static float angleDepartPivot = 0;

  //ENTRÉE
  if (premiereFois) {
    premiereFois = false;
    enPivot = false;
    tempsArret = currentTime;
    Serial.println("Etat : DEMI_TOUR");
  }

  //ACTION
  float angleParcouru = 0;

  if (!enPivot) {
    if (currentTime - tempsArret >= DELAI_STABILISATION) {
      angleDepartPivot = gyro.getAngleZ();
      enPivot = true;
      Encoder_1.setTarPWM(-VITESSE_PIVOT_LIGNE);
      Encoder_2.setTarPWM(-VITESSE_PIVOT_LIGNE);
    }
  } else {
    angleParcouru = abs(differenceAngle(gyro.getAngleZ(), angleDepartPivot));
  }

  //TRANSITION
  bool termine = enPivot && (angleParcouru >= ANGLE_PIVOT_LIGNE);
  bool arret = (commande == "stop");
  bool manuel = (commande == "man");

  if (termine || arret || manuel) {
    Encoder_1.setTarPWM(0);
    Encoder_2.setTarPWM(0);
    Encoder_1.setMotorPwm(0);
    Encoder_2.setMotorPwm(0);
    if (arret) {
      arreterMission();
    } else if (manuel) {
      passerEnManuel();
    } else {
      etat = SUIVRE_LIGNE;
    }
    premiereFois = true;
  }
}
//suivre la ligne (sert aussi à l'état ATTENTIF, voir gererAttentif)
void gererSuivreLigne() {
  static bool premiereFois = true;
  static bool finDetectable = false;  ///empêche le robot de déclarer une fin de ligne tant qu’il n’a pas d’abord retrouvé la ligne
  static bool ligneDisparue = false;
  static bool barreEnCours = false;
  static bool objetEnCours = false;
  static bool motifLargeVu = false;
  static unsigned long tempsDisparition = 0;
  static unsigned long tempsDebutBarre = 0;
  static unsigned long tempsDebutObjet = 0;
  static unsigned long tempsMotifLarge = 0;
  static float derniereCorrection = 0;

  //ENTRÉE
  if (premiereFois) {
    premiereFois = false;
    Serial.println("Etat : SUIVRE_LIGNE");
    integral = 0;
    lastError = 0;
    finDetectable = false;
    ligneDisparue = false;
    barreEnCours = false;
    objetEnCours = false;
    motifLargeVu = false;
    derniereCorrection = 0;
  }

  //ACTION
  lireCapteurs();
  normaliserValeurs();

  int plusSombre = 1000;
  int plusClair = 0;
  int nbSombres = 0;
  for (int i = 0; i < NB_IR; i++) {
    if (capteurs[i].valeurNormalisee < plusSombre) plusSombre = capteurs[i].valeurNormalisee;
    if (capteurs[i].valeurNormalisee > plusClair) plusClair = capteurs[i].valeurNormalisee;
    if (capteurs[i].valeurNormalisee < SEUIL_LIGNE) nbSombres++;
  }

  bool ligneVisible = (plusSombre < SEUIL_LIGNE);
  bool barreDetectee = (plusClair < SEUIL_BARRE);

  //motif large (3 capteurs sombres ou plus) : on retient le moment, une perte de ligne juste après sera un T
  if (nbSombres >= NB_CAPTEURS_PETIT_T) {
    motifLargeVu = true;
    tempsMotifLarge = currentTime;
  }

  if (!barreDetectee) {
    barreEnCours = false;
  } else if (!barreEnCours) {
    barreEnCours = true;
    tempsDebutBarre = currentTime;
  }
  bool barreConfirmee = barreEnCours && (currentTime - tempsDebutBarre >= DELAI_CONFIRMATION_BARRE);

  if (ligneVisible) {
    if (!barreDetectee) finDetectable = true;
    ligneDisparue = false;
    derniereCorrection = computePID(calculerPositionLigne(), CONSIGNE_LIGNE);
  } else if (!ligneDisparue) {
    ligneDisparue = true;
    tempsDisparition = currentTime;
  }

  //objet devant : la boîte (avant d'avoir le colis) ou la signalisation d'un T (après)
  float distanceObjet = colisRecupere ? DISTANCE_SIGNALISATION : DISTANCE_DETECTION_BOITE;
  bool objetProche = (distanceActuelle <= distanceObjet);

  if (!objetProche) {
    objetEnCours = false;
  } else if (!objetEnCours) {
    objetEnCours = true;
    tempsDebutObjet = currentTime;
  }
  bool objetConfirme = objetEnCours && (currentTime - tempsDebutObjet >= DELAI_CONFIRMATION_OBJET);

  int vitesseBase = vitesseCroisiere;
  if (etat == ATTENTIF) vitesseBase = min(vitesseCroisiere, VITESSE_ATTENTIF);

  int vitesseDroite = constrain(-vitesseBase + derniereCorrection, -255, 255);
  int vitesseGauche = constrain(vitesseBase + derniereCorrection, -255, 255);

  Encoder_1.setMotorPwm(vitesseDroite);
  Encoder_2.setMotorPwm(vitesseGauche);

  //TRANSITION
  bool finDeLigne = finDetectable && (barreConfirmee || (ligneDisparue && (currentTime - tempsDisparition >= DELAI_FIN_LIGNE)));
  bool objetSignale = objetConfirme && (etat == SUIVRE_LIGNE);
  bool arret = (commande == "stop");
  bool manuel = (commande == "man");

  if (arret) {
    arreterMission();
    premiereFois = true;
  } else if (manuel) {
    passerEnManuel();
    premiereFois = true;
  } else if (finDeLigne) {
    Encoder_1.setTarPWM(0);
    Encoder_2.setTarPWM(0);
    //après le colis seulement : barre trop courte pour couvrir les 5 capteurs, puis plus de ligne = petit T
    bool petitT = colisRecupere && motifLargeVu && (currentTime - tempsMotifLarge <= DELAI_PETIT_T);
    if (barreConfirmee) {
      Serial.println("Fin de ligne : barre");
      etat = VERIFICATION;
    } else if (petitT) {
      Serial.println("Fin de ligne : petit T");
      etat = VERIFICATION;
    } else {
      Serial.println("Fin de ligne : perte");
      etat = DEMI_TOUR;
    }
    premiereFois = true;
  } else if (objetSignale && !colisRecupere) {
    Serial.println("Boîte détectée");
    Encoder_1.setTarPWM(0);
    Encoder_2.setTarPWM(0);
    etat = APPROCHE_COLIS;
    premiereFois = true;
  } else if (objetSignale && colisRecupere) {
    etat = ATTENTIF;  // premiereFois reste à false : on continue le suivi de ligne sans le réinitialiser
  }
}

//Recevoir les commades bluetooth
void serialEvent() {
  if (!Serial.available()) return;

  String ligne = Serial.readStringUntil('\n');
  ligne.trim();

  if (ligne.length() >= 3 && (uint8_t)ligne[0] == 0xFF && (uint8_t)ligne[1] == 0x55) {
    ligne.remove(0, 2);
    ligne.remove(ligne.length() - 1);
  }

  traiterCommande(ligne);
}

//Fonctions labo03

float differenceAngle(float angleActuel, float angleReference) {
  float difference = angleActuel - angleReference;
  if (difference > 180) difference -= 360;
  if (difference < -180) difference += 360;
  return difference;
}
//fonction pour gestion d'etat du projet
void gererDemarrage() {
  static bool premiereFois = true;
  static EtapeDemarrage etape = DEMARRAGE_ARC_EN_CIEL;
  static unsigned long debutDemarrage = 0;

  //ENTRÉE
  if (premiereFois) {
    premiereFois = false;
    etape = DEMARRAGE_ARC_EN_CIEL;
    debutDemarrage = currentTime;
    Serial.println("Etat : DEMARRAGE");
  }

  //ACTION
  unsigned long ecoule = currentTime - debutDemarrage;
  Etat prochainEtat = DEMARRAGE;

  switch (etape) {
    case DEMARRAGE_ARC_EN_CIEL:
      animerArcEnCiel();
      if (ecoule >= DUREE_ARC_EN_CIEL) {
        colorerAnneau(COULEUR_ROUGE);
        Serial.println("3");
        etape = DEMARRAGE_ROUGE;
      }
      break;
    case DEMARRAGE_ROUGE:
      if (ecoule >= FIN_ROUGE) {
        colorerAnneau(COULEUR_JAUNE);
        Serial.println("2");
        etape = DEMARRAGE_JAUNE;
      }
      break;
    case DEMARRAGE_JAUNE:
      if (ecoule >= FIN_JAUNE) {
        colorerAnneau(COULEUR_VERT);
        Serial.println("1");
        etape = DEMARRAGE_VERT;
      }
      break;
    case DEMARRAGE_VERT:
      if (ecoule >= FIN_VERT) {
        effacerAnneau();
        Serial.println("GO!");
        demarrerChrono();
        prochainEtat = RECHERCHE_LIGNE;
      }
      break;
  }

  //TRANSITION
  bool arret = (commande == "stop");
  bool manuel = (commande == "man");

  if (arret) {
    arreterMission();
    premiereFois = true;
  } else if (manuel) {
    effacerAnneau();
    passerEnManuel();
    premiereFois = true;
  } else if (prochainEtat != DEMARRAGE) {
    etat = prochainEtat;
    premiereFois = true;
  }
}

void gererRechercheLigne() {
  static bool premiereFois = true;

  //ENTRÉE
  if (premiereFois) {
    premiereFois = false;
    Serial.println("Etat : RECHERCHE_LIGNE");
    Encoder_1.setTarPWM(-VITESSE_RECHERCHE);
    Encoder_2.setTarPWM(VITESSE_RECHERCHE);
  }

  //ACTION
  lireCapteurs();
  normaliserValeurs();

  int plusSombre = 1000;
  for (int i = 0; i < NB_IR; i++) {
    if (capteurs[i].valeurNormalisee < plusSombre) plusSombre = capteurs[i].valeurNormalisee;
  }

  //TRANSITION
  bool ligneTrouvee = (plusSombre < SEUIL_LIGNE);
  bool arret = (commande == "stop");
  bool manuel = (commande == "man");

  if (arret) {
    arreterMission();
    premiereFois = true;
  } else if (manuel) {
    passerEnManuel();
    premiereFois = true;
  } else if (ligneTrouvee) {
    Encoder_1.setTarPWM(0);
    Encoder_2.setTarPWM(0);
    Serial.println("Ligne trouvée");
    typeVirage = VIRAGE_PREMIER;
    etat = VIRAGE;
    premiereFois = true;
  }
}

void gererVirage() {
  static bool premiereFois = true;
  static EtapeVirage etape = VERIFIER_LIGNE;

  //ENTRÉE
  if (premiereFois) {
    premiereFois = false;
    Serial.println("Etat : VIRAGE");
    if (typeVirage == VIRAGE_EMBRANCHEMENT) {
      int cp = CHECKPOINT_C + nbEmbranchements;
      nbEmbranchements++;
      envoyerTelemetrie(false, false, cp);
      afficherProgression(cp);
      etape = VERIFIER_LIGNE;  // VERIFICATION a déjà tourné le robot vers le côté libre
    } else {
      etape = PIVOT_PREMIER_VIRAGE;
    }
  }

  //ACTION
  lireCapteurs();
  normaliserValeurs();

  int plusSombre = 1000;
  for (int i = 0; i < NB_IR; i++) {
    if (capteurs[i].valeurNormalisee < plusSombre) plusSombre = capteurs[i].valeurNormalisee;
  }
  bool ligneVisible = (plusSombre < SEUIL_LIGNE);
  bool virageTermine = false;

  //après le pivot, la ligne peut être juste à côté des capteurs (élan du robot) : on la cherche au lieu de partir tout droit
  switch (etape) {
    case PIVOT_PREMIER_VIRAGE:
      if (pivoter(ANGLE_PREMIER_VIRAGE)) etape = VERIFIER_LIGNE;
      break;
    case VERIFIER_LIGNE:
      if (ligneVisible) {
        virageTermine = true;
      } else {
        Serial.println("Virage : ligne absente, recherche");
        etape = BALAYAGE_GAUCHE;
      }
      break;
    case BALAYAGE_GAUCHE:
      if (ligneVisible) {
        virageTermine = true;
      } else if (pivoter(-ANGLE_BALAYAGE)) {
        etape = BALAYAGE_DROITE;
      }
      break;
    case BALAYAGE_DROITE:
      if (ligneVisible) {
        virageTermine = true;
      } else if (pivoter(2 * ANGLE_BALAYAGE)) {
        Serial.println("Virage : ligne introuvable");
        virageTermine = true;
      }
      break;
  }

  //TRANSITION
  bool arret = (commande == "stop");
  bool manuel = (commande == "man");

  if (arret) {
    arreterMission();
    premiereFois = true;
  } else if (manuel) {
    passerEnManuel();
    premiereFois = true;
  } else if (virageTermine) {
    if (pivotEnCours) {  // ligne trouvée pendant un pivot de recherche : on arrête ce pivot
      arreterMoteurs();
      pivotEnCours = false;
      Serial.println("Virage : ligne retrouvée");
    }
    etat = SUIVRE_LIGNE;
    premiereFois = true;
  }
}

void gererApprocheColis() {
  static bool premiereFois = true;
  static unsigned long debutApproche = 0;

  //ENTRÉE
  if (premiereFois) {
    premiereFois = false;
    debutApproche = currentTime;
    Serial.println("Etat : APPROCHE_COLIS");
    envoyerTelemetrie(false, false, CHECKPOINT_A);
    afficherProgression(CHECKPOINT_A);
    Encoder_1.setTarPWM(-VITESSE_APPROCHE);
    Encoder_2.setTarPWM(VITESSE_APPROCHE);
  }

  //TRANSITION
  bool arrive = (distanceActuelle <= DISTANCE_COLIS + COMPENSATION_APPROCHE);
  bool delaiDepasse = (currentTime - debutApproche >= DUREE_MAX_APPROCHE);
  bool arret = (commande == "stop");
  bool manuel = (commande == "man");

  if (arret) {
    arreterMission();
    premiereFois = true;
  } else if (manuel) {
    passerEnManuel();
    premiereFois = true;
  } else if (arrive || delaiDepasse) {
    Encoder_1.setTarPWM(0);
    Encoder_2.setTarPWM(0);
    if (!arrive) Serial.println("Approche : délai dépassé");
    colisRecupere = true;
    afficherColis(COULEUR_ORANGE);
    envoyerTelemetrie(false, false, CHECKPOINT_B);
    afficherProgression(CHECKPOINT_B);
    etat = DEMI_TOUR;
    premiereFois = true;
  }
}

void gererAttentif() {
  static bool premiereFois = true;

  //ENTRÉE
  if (premiereFois) {
    premiereFois = false;
    Serial.println("Etat : ATTENTIF");
  }

  //ACTION et TRANSITION : même suivi de ligne que SUIVRE_LIGNE, mais à vitesse réduite (voir gererSuivreLigne)
  gererSuivreLigne();

  if (etat != ATTENTIF) premiereFois = true;
}

void gererVerification() {
  static bool premiereFois = true;
  static EtapeVerification etape = PIVOT_PREMIER_COTE;
  static unsigned long debutMesure = 0;

  //ENTRÉE
  if (premiereFois) {
    premiereFois = false;
    etape = PIVOT_PREMIER_COTE;
    Serial.println("Etat : VERIFICATION");
  }

  //ACTION
  Etat prochainEtat = VERIFICATION;

  switch (etape) {
    case PIVOT_PREMIER_COTE:
      if (pivoter(ANGLE_PREMIER_COTE)) {
        debutMesure = currentTime;
        etape = MESURE_PREMIER_COTE;
      }
      break;
    case MESURE_PREMIER_COTE:
      if (currentTime - debutMesure >= DELAI_MESURE_VERIFICATION) {
        if (distanceActuelle >= DISTANCE_BLOQUE) {
          Serial.println("Premier côté libre");
          prochainEtat = VIRAGE;
        } else {
          etape = PIVOT_SECOND_COTE;
        }
      }
      break;
    case PIVOT_SECOND_COTE:
      if (pivoter(2 * ANGLE_PREMIER_COTE)) {
        debutMesure = currentTime;
        etape = MESURE_SECOND_COTE;
      }
      break;
    case MESURE_SECOND_COTE:
      if (currentTime - debutMesure >= DELAI_MESURE_VERIFICATION) {
        if (distanceActuelle >= DISTANCE_BLOQUE) {
          Serial.println("Second côté libre");
          prochainEtat = VIRAGE;
        } else {
          Serial.println("T sans issue");
          prochainEtat = STATIONNEMENT;
        }
      }
      break;
  }

  //TRANSITION
  bool arret = (commande == "stop");
  bool manuel = (commande == "man");

  if (arret) {
    arreterMission();
    premiereFois = true;
  } else if (manuel) {
    passerEnManuel();
    premiereFois = true;
  } else if (prochainEtat != VERIFICATION) {
    if (prochainEtat == VIRAGE) typeVirage = VIRAGE_EMBRANCHEMENT;
    etat = prochainEtat;
    premiereFois = true;
  }
}

//T sans issue : se replacer face au stationnement, avancer entre les deux lignes jusqu'à l'objet devant, déposer le colis
void gererStationnement() {
  static bool premiereFois = true;
  static EtapeStationnement etape = PIVOT_STATIONNEMENT;
  static unsigned long debutEtape = 0;

  //ENTRÉE
  if (premiereFois) {
    premiereFois = false;
    etape = PIVOT_STATIONNEMENT;
    Serial.println("Etat : STATIONNEMENT");
  }

  //ACTION
  bool gare = false;

  switch (etape) {
    case PIVOT_STATIONNEMENT:
      //VERIFICATION a tourné de 90° puis de 180° du même côté : 90° de plus (360° en tout) pour refaire face à la direction d'arrivée
      if (pivoter(ANGLE_PREMIER_COTE)) {
        debutEtape = currentTime;
        etape = PAUSE_STATIONNEMENT;
      }
      break;
    case PAUSE_STATIONNEMENT:
      if (currentTime - debutEtape >= DELAI_PAUSE_STATIONNEMENT) {
        debutEtape = currentTime;
        Encoder_1.setTarPWM(-VITESSE_STATIONNEMENT);
        Encoder_2.setTarPWM(VITESSE_STATIONNEMENT);
        etape = AVANCE_STATIONNEMENT;
      }
      break;
    case AVANCE_STATIONNEMENT:
      gare = (distanceActuelle <= DISTANCE_STATIONNEMENT) || (currentTime - debutEtape >= DUREE_MAX_STATIONNEMENT);
      break;
  }

  //TRANSITION
  bool arret = (commande == "stop");
  bool manuel = (commande == "man");

  if (arret) {
    arreterMission();
    premiereFois = true;
  } else if (manuel) {
    passerEnManuel();
    premiereFois = true;
  } else if (gare) {
    Encoder_1.setTarPWM(0);
    Encoder_2.setTarPWM(0);
    Serial.println("Stationné : colis déposé");
    afficherColis(COULEUR_VERT);
    envoyerTelemetrie(false, false, CHECKPOINT_E);
    afficherProgression(CHECKPOINT_E);
    etat = MANUEL;
    premiereFois = true;
  }
}

void gererManuel() {
  static bool premiereFois = true;
  static bool arriveeArmee = false;
  static bool arriveeEnCours = false;
  static bool arriveeSignalee = false;
  static unsigned long tempsDebutArrivee = 0;

  //ENTRÉE
  if (premiereFois) {
    premiereFois = false;
    arriveeArmee = false;
    arriveeEnCours = false;
    arriveeSignalee = false;
    Serial.println("Etat : MANUEL");
    Encoder_1.setTarPWM(0);
    Encoder_2.setTarPWM(0);
  }

  //ACTION
  bool tropPres = (distanceActuelle <= DISTANCE_ARRIVEE);

  if (!tropPres) {
    arriveeArmee = true;  // l'objet a d'abord été vu plus loin que 10 cm
    arriveeEnCours = false;
  } else if (arriveeArmee && !arriveeEnCours) {
    arriveeEnCours = true;
    tempsDebutArrivee = currentTime;
  }

  if (arriveeEnCours && !arriveeSignalee && (currentTime - tempsDebutArrivee >= DELAI_CONFIRMATION_OBJET)) {
    arriveeSignalee = true;
    envoyerTelemetrie(false, false, CHECKPOINT_F);
    afficherProgression(CHECKPOINT_F);
  }

  //TRANSITION
  bool arret = (commande == "stop");

  if (arret) {
    arreterMission();
    premiereFois = true;
  }
}

void gererTermine() {
  static bool premiereFois = true;

  //ENTRÉE
  if (premiereFois) {
    premiereFois = false;
    Serial.println("Etat : TERMINE");
    arreterMoteurs();
    chronoActif = false;
  }

  //ACTION
  animerArcEnCiel();

  //TRANSITION (mêmes commandes que dans l'état ATTENTE)
  if (commande == "cal" && gyroscopeImmobile()) {
    effacerAnneau();
    etat = CALIB;
    commande = "";
    premiereFois = true;
  } else if (commande == "cal") {
    commande = "";  // calibration refusée : le message est affiché par gyroscopeImmobile()
  } else if (commande == "go" && is_calibrated) {
    initialiserMission();
    etat = DEMARRAGE;
    commande = "";
    premiereFois = true;
  } else if (commande == "go" && !is_calibrated) {
    Serial.println("Calibration requise : envoyer C");
    commande = "";
  } else if (commande == "man") {
    effacerAnneau();
    etat = MANUEL;
    commande = "";
    premiereFois = true;
  } else if (commande == "stop") {
    commande = "";
  }
}

//commandes
void commandeDeplacement(char direction) {
  if (etat != MANUEL) return;  // W, A, S, D et T ne servent qu'en mode manuel

  int vitesse = vitesseCroisiere;

  if (direction == 'W') {
    Encoder_1.setTarPWM(-vitesse);
    Encoder_2.setTarPWM(vitesse);
  } else if (direction == 'S') {
    Encoder_1.setTarPWM(vitesse);
    Encoder_2.setTarPWM(-vitesse);
  } else if (direction == 'A') {
    Encoder_1.setTarPWM(-vitesse);
    Encoder_2.setTarPWM(-vitesse);
  } else if (direction == 'D') {
    Encoder_1.setTarPWM(vitesse);
    Encoder_2.setTarPWM(vitesse);
  } else if (direction == 'T') {
    Encoder_1.setTarPWM(0);
    Encoder_2.setTarPWM(0);
  }
}

void commandeKlaxon() {
  analogWrite(BUZZERPIN, RAPPORT_CYCLIQUE_KLAXON);  // le son démarre, le timer le produit tout seul
  klaxonActif = true;
  debutKlaxon = millis();
}

void commandeLumiereAnneau(int r, int g, int b) {
  led.setColor(0, constrain(r, 0, 255), constrain(g, 0, 255), constrain(b, 0, 255));
  led.show();
}

void commandeLumiereDel(int i, int r, int g, int b) {
  if (i < 1 || i > LEDNUM) return;
  led.setColor(i, constrain(r, 0, 255), constrain(g, 0, 255), constrain(b, 0, 255));
  led.show();
}

void commandeVitesse(int pwm) {
  vitesseCroisiere = constrain(pwm, VITESSE_MIN, 255);
  Serial.print("Vitesse : ");
  Serial.println(vitesseCroisiere);
}

void commandeCalibration() {
  commande = "cal";
}

void commandeGo() {
  commande = "go";
}

void commandeStop() {
  commande = "stop";
}

void commandeManuel() {
  commande = "man";
}

int compterChamps(const String& ligne) {
  int nb = 1;
  for (unsigned int i = 0; i < ligne.length(); i++) {
    if (ligne[i] == ',') nb++;
  }
  return nb;
}

String extraireChamp(const String& ligne, int index) {  //index : le numero du champs voulu
  int debut = 0;
  for (int i = 0; i < index; i++) {
    debut = ligne.indexOf(',', debut) + 1;
    if (debut == 0) return "";
  }
  int fin = ligne.indexOf(',', debut);
  if (fin == -1) fin = ligne.length();
  return ligne.substring(debut, fin);
}

void traiterCommande(String ligne) {
  if (ligne == "") return;

  String nom = extraireChamp(ligne, 0);
  int nbChamps = compterChamps(ligne);
  bool reconnue = true;

  if (nbChamps == 1 && (nom == "W" || nom == "A" || nom == "S" || nom == "D" || nom == "T")) {
    commandeDeplacement(nom[0]);
  } else if (nbChamps == 1 && nom == "E") {
    commandeKlaxon();
  } else if (nbChamps == 4 && nom == "l") {
    commandeLumiereAnneau(extraireChamp(ligne, 1).toInt(), extraireChamp(ligne, 2).toInt(), extraireChamp(ligne, 3).toInt());
  } else if (nbChamps == 5 && nom == "l") {
    commandeLumiereDel(extraireChamp(ligne, 1).toInt(), extraireChamp(ligne, 2).toInt(), extraireChamp(ligne, 3).toInt(), extraireChamp(ligne, 4).toInt());
  } else if (nbChamps == 2 && nom == "p") {
    commandeVitesse(extraireChamp(ligne, 1).toInt());
  } else if (nbChamps == 1 && nom == "C") {
    commandeCalibration();
  } else if (nbChamps == 1 && nom == "GO") {
    commandeGo();
  } else if (nbChamps == 1 && nom == "STOP") {
    commandeStop();
  } else if (nbChamps == 1 && nom == "MAN") {
    commandeManuel();
  } else {
    reconnue = false;
  }

  if (reconnue) {
    Serial.print("j'ai exécuté ");
    Serial.println(ligne);
  } else {
    Serial.println("cmd INCONNUE");
  }
}

void envoyerTelemetrie(bool periodique, bool avecEtat, int cp) {
  StaticJsonDocument<256> doc;

  doc["ts"] = currentTime;
  doc["chrono"] = chronoMission;

  if (avecEtat) {
    doc["etat"] = (int)etat;
  }

  if (cp != AUCUN_CHECKPOINT) {
    doc["cp"] = cp;
  }

  if (periodique) {
    if (suitLaLigne()) gyro.update();
    doc["gz"] = gyro.getGyroZ();

    JsonObject pwm = doc.createNestedObject("pwm");
    pwm["l"] = Encoder_2.getCurPwm();
    pwm["r"] = -Encoder_1.getCurPwm();

    if (is_calibrated) {  // capteurs relus : valeurs à jour dans tous les états, pas seulement pendant le suivi de ligne
      lireCapteurs();
      normaliserValeurs();
    }

    JsonArray capt = doc.createNestedArray("capt");
    for (int i = 0; i < NB_IR; i++) {
      capt.add(capteurs[i].valeurNormalisee);
    }
  }

  serializeJson(doc, Serial);
  Serial.println();
}

void lireDistance() {
  static unsigned long lastTime = 0;
  const unsigned long rate = 100;

  if (currentTime - lastTime >= rate) {
    lastTime = currentTime;
    distanceActuelle = mesurerDistanceRapide();
  }
}

float mesurerDistanceRapide() {
  int broche = capteurDistance.pin2();

  //impulsion de déclenchement de 10 µs exigée par le capteur (12 µs en tout, comme dans la bibliothèque Makeblock)
  pinMode(broche, OUTPUT);
  digitalWrite(broche, LOW);
  delayMicroseconds(2);
  digitalWrite(broche, HIGH);
  delayMicroseconds(10);
  digitalWrite(broche, LOW);
  pinMode(broche, INPUT);

  unsigned long duree = pulseIn(broche, HIGH, DELAI_MAX_ECHO);
  if (duree == 0) return DISTANCE_AUCUN_OBJET;
  return duree / MICROSECONDES_PAR_CM;
}

bool pivoter(float angle) {
  static float dernierAngle = 0;
  static float angleParcouru = 0;
  static unsigned long debutPivot = 0;

  float angleActuel = gyro.getAngleZ();

  if (!pivotEnCours) {
    pivotEnCours = true;
    dernierAngle = angleActuel;
    angleParcouru = 0;
    debutPivot = currentTime;

    int sens = (angle >= 0) ? 1 : -1;
    Encoder_1.setTarPWM(sens * VITESSE_PIVOT);
    Encoder_2.setTarPWM(sens * VITESSE_PIVOT);
    return false;
  }

  float difference = angleActuel - dernierAngle;
  if (difference > 180) difference -= 360;
  if (difference < -180) difference += 360;
  angleParcouru += difference;
  dernierAngle = angleActuel;

  bool angleAtteint = fabs(angleParcouru) >= fabs(angle) - COMPENSATION_INERTIE;
  bool tempsEcoule = currentTime - debutPivot >= DUREE_MAX_PIVOT;

  if (angleAtteint || tempsEcoule) {
    Encoder_1.setTarPWM(0);
    Encoder_2.setTarPWM(0);
    pivotEnCours = false;
    return true;
  }
  return false;
}

//fonctions de la mission
void initialiserMission() {
  nbEmbranchements = 0;
  colisRecupere = false;
  typeVirage = VIRAGE_PREMIER;
  chronoActif = false;
  chronoMission = 0;
  pivotEnCours = false;
  effacerAnneau();
}

void demarrerChrono() {
  debutChrono = currentTime;
  chronoMission = 0;
  chronoActif = true;
}

void arreterMoteurs() {
  Encoder_1.setTarPWM(0);
  Encoder_2.setTarPWM(0);
  Encoder_1.setMotorPwm(0);
  Encoder_2.setMotorPwm(0);
}

//commande STOP : arrête les moteurs et le chronomètre, la mission est terminée
void arreterMission() {
  arreterMoteurs();
  pivotEnCours = false;
  chronoActif = false;
  commande = "";
  etat = TERMINE;
}

//commande MAN : le robot s'arrête et le conducteur prend le contrôle (le chronomètre continue)
void passerEnManuel() {
  arreterMoteurs();
  pivotEnCours = false;
  commande = "";
  etat = MANUEL;
}

bool suitLaLigne() {
  return (etat == SUIVRE_LIGNE || etat == ATTENTIF);
}

//klaxon non bloquant : le son est coupé quand DUREE_KLAXON est écoulée (aucune attente dans loop())
void mettreAJourKlaxon() {
  if (klaxonActif && currentTime - debutKlaxon >= DUREE_KLAXON) {
    analogWrite(BUZZERPIN, 0);
    klaxonActif = false;
  }
}

//refuse la calibration si le gyroscope indique une rotation alors que le robot doit être immobile
bool gyroscopeImmobile() {
  if (fabs(gyro.getGyroZ()) <= SEUIL_GYRO_IMMOBILE) return true;
  Serial.println("Gyroscope instable : robot immobile ? Sinon le redémarrer sans le toucher, puis renvoyer C");
  return false;
}

void effacerAnneau() {
  commandeLumiereAnneau(0, 0, 0);
}

void colorerAnneau(const int couleur[3]) {
  commandeLumiereAnneau(couleur[0], couleur[1], couleur[2]);
}

//numéro de la DEL (1 à LEDNUM) : k-ième DEL d'un secteur qui commence à la DEL debut
int indexDel(int debut, int k) {
  return ((debut - 1 + k) % LEDNUM) + 1;
}

//secteur avant : une DEL violette de plus à chaque checkpoint (cp DEL allumées)
void afficherProgression(int cp) {
  int nbAllumees = constrain(cp, 0, NB_DEL_SECTION);

  for (int k = 0; k < NB_DEL_SECTION; k++) {
    int index = indexDel(DEL_AVANT_DEBUT, k);
    if (k < nbAllumees) {
      led.setColor(index, COULEUR_VIOLET[0], COULEUR_VIOLET[1], COULEUR_VIOLET[2]);
    } else {
      led.setColor(index, 0, 0, 0);
    }
  }
  led.show();
}

//secteur arrière : état du colis (orange = récupéré, vert = déposé)
void afficherColis(const int couleur[3]) {
  for (int k = 0; k < NB_DEL_SECTION; k++) {
    led.setColor(indexDel(DEL_ARRIERE_DEBUT, k), couleur[0], couleur[1], couleur[2]);
  }
  led.show();
}

//animation arc-en-ciel sur tout l'anneau, sans attente (une image toutes les DELAI_ANIMATION ms)
void animerArcEnCiel() {
  static unsigned long dernierAffichage = 0;
  static int decalage = 0;

  if (currentTime - dernierAffichage < DELAI_ANIMATION) return;
  dernierAffichage = currentTime;

  for (int k = 0; k < LEDNUM; k++) {
    int position = (decalage + k * TAILLE_ROUE / LEDNUM) % TAILLE_ROUE;
    int r, g, b;

    if (position < TIERS_ROUE) {
      r = 255 - position * PAS_COULEUR;
      g = position * PAS_COULEUR;
      b = 0;
    } else if (position < 2 * TIERS_ROUE) {
      position -= TIERS_ROUE;
      r = 0;
      g = 255 - position * PAS_COULEUR;
      b = position * PAS_COULEUR;
    } else {
      position -= 2 * TIERS_ROUE;
      r = position * PAS_COULEUR;
      g = 0;
      b = 255 - position * PAS_COULEUR;
    }

    led.setColor(k + 1, map(r, 0, 255, 0, LUMINOSITE_ARC_EN_CIEL), map(g, 0, 255, 0, LUMINOSITE_ARC_EN_CIEL), map(b, 0, 255, 0, LUMINOSITE_ARC_EN_CIEL));
  }
  led.show();
  decalage = (decalage + PAS_ARC_EN_CIEL) % TAILLE_ROUE;
}