#include <Wire.h>
#include <VL53L1X.h>
#include <math.h>

// Pins I2C de l'ESP32
const int SDA_PIN = 21;
const int SCL_PIN = 22;

// Adresse par défaut du multiplexeur TCA9548A
const uint8_t TCA_ADDR = 0x70;

// Chaque capteur est branché sur un canal différent du multiplexeur
const uint8_t CHANNEL_LEFT   = 0;  // capteur gauche sur SD0 / SC0
const uint8_t CHANNEL_CENTER = 1;  // capteur centre sur SD1 / SC1
const uint8_t CHANNEL_RIGHT  = 2;  // capteur droit sur SD2 / SC2

// Pins qui commandent les transistors des vibreurs
const int MOTOR_LEFT   = 25;
const int MOTOR_CENTER = 26;
const int MOTOR_RIGHT  = 27;

// Plage de distance utilisée pour adapter les vibrations
const int MAX_DISTANCE_MM = 3000;
const int MIN_DISTANCE_MM = 300;

// Réglages de vibration
const int PWM_LEVEL = 160;        // puissance normale pendant la vibration
const int PWM_KICK = 255;         // petit boost au début pour bien lancer le moteur
const int KICKSTART_MS = 18;      // durée du boost
const int PULSE_ON_MS = 110;      // durée pendant laquelle le moteur reste actif

// Intervalle entre deux vibrations
// Plus l'obstacle est proche, plus l'intervalle est court
const unsigned long PULSE_INTERVAL_MIN = 130;
const unsigned long PULSE_INTERVAL_MAX = 900;
const float PULSE_CURVE = 2.0;    // permet de rendre la variation moins linéaire

// Un objet par capteur
VL53L1X sensorLeft;
VL53L1X sensorCenter;
VL53L1X sensorRight;

// Sert à savoir si chaque capteur a bien été initialisé
bool okLeft = false;
bool okCenter = false;
bool okRight = false;

// Dernières distances mesurées
int distLeft = 0;
int distCenter = 0;
int distRight = 0;

// Statut de mesure renvoyé par les capteurs
VL53L1X::RangeStatus statusLeft = VL53L1X::None;
VL53L1X::RangeStatus statusCenter = VL53L1X::None;
VL53L1X::RangeStatus statusRight = VL53L1X::None;

// Mémorise le début de la dernière pulsation pour chaque vibreur
unsigned long pulseStartLeft = 0;
unsigned long pulseStartCenter = 0;
unsigned long pulseStartRight = 0;


// Sélectionne le canal du TCA9548A à utiliser.
// Il faut appeler cette fonction avant de parler à un capteur.
void tcaSelect(uint8_t channel) {
  if (channel > 7) return;

  Wire.beginTransmission(TCA_ADDR);
  Wire.write(1 << channel);
  Wire.endTransmission();

  delay(2);
}

// Vérifie si le multiplexeur répond bien sur le bus I2C.
bool tcaPing() {
  Wire.beginTransmission(TCA_ADDR);
  return Wire.endTransmission() == 0;
}


// Convertit une distance en intervalle de vibration.
// Proche = vibrations rapprochées.
// Loin = vibrations plus espacées.
unsigned long computeInterval(int distance) {
  int d = constrain(distance, MIN_DISTANCE_MM, MAX_DISTANCE_MM);

  float t = (float)(d - MIN_DISTANCE_MM) / (MAX_DISTANCE_MM - MIN_DISTANCE_MM);
  t = powf(t, PULSE_CURVE);

  return PULSE_INTERVAL_MIN + (unsigned long)(t * (PULSE_INTERVAL_MAX - PULSE_INTERVAL_MIN));
}

// Gère une vibration par impulsions.
// Le moteur reçoit un petit boost au début, puis une puissance plus faible.
void pulseMotor(int motorPin, unsigned long interval, unsigned long &pulseStart) {
  unsigned long elapsed = millis() - pulseStart;

  if (elapsed >= interval) {
    pulseStart = millis();
    elapsed = 0;
  }

  if (elapsed < KICKSTART_MS) {
    analogWrite(motorPin, PWM_KICK);
  } else if (elapsed < PULSE_ON_MS) {
    analogWrite(motorPin, PWM_LEVEL);
  } else {
    analogWrite(motorPin, 0);
  }
}

// Coupe un vibreur et remet son compteur à zéro.
void stopMotor(int motorPin, unsigned long &pulseStart) {
  analogWrite(motorPin, 0);
  pulseStart = millis();
}


// Initialise un capteur sur un canal donné du multiplexeur.
bool initSensor(VL53L1X &sensor, uint8_t channel, const char *name) {
  tcaSelect(channel);

  sensor.setTimeout(500);

  if (!sensor.init()) {
    Serial.print("Erreur: capteur ");
    Serial.print(name);
    Serial.println(" non détecté !");
    return false;
  }

  // Mode longue distance, plus adapté pour détecter les obstacles devant soi
  sensor.setDistanceMode(VL53L1X::Long);
  sensor.setMeasurementTimingBudget(50000);

  // Mesure continue toutes les 50 ms environ
  sensor.startContinuous(50);

  Serial.print("Capteur ");
  Serial.print(name);
  Serial.print(" OK sur canal ");
  Serial.println(channel);

  return true;
}


// Lit un capteur si celui-ci est disponible.
// La distance et le statut sont passés par référence pour être mis à jour.
void readSensor(
  VL53L1X &sensor,
  bool sensorOk,
  uint8_t channel,
  int &distance,
  VL53L1X::RangeStatus &status
) {
  if (!sensorOk) {
    distance = -1;
    status = VL53L1X::None;
    return;
  }

  tcaSelect(channel);

  if (sensor.dataReady()) {
    sensor.read(false);

    distance = sensor.ranging_data.range_mm;
    status = sensor.ranging_data.range_status;
  }

  if (sensor.timeoutOccurred()) {
    distance = -1;
    status = VL53L1X::None;
  }
}


// Met à jour le vibreur associé à un capteur.
// Si la mesure est valide, on pulse selon la distance.
// Sinon, le vibreur reste éteint.
void updateMotor(
  bool sensorOk,
  int distance,
  VL53L1X::RangeStatus status,
  int motorPin,
  unsigned long &pulseStart
) {
  if (sensorOk && status == VL53L1X::RangeValid && distance > 0 && distance <= MAX_DISTANCE_MM) {
    pulseMotor(motorPin, computeInterval(distance), pulseStart);
  } else {
    stopMotor(motorPin, pulseStart);
  }
}


void setup() {
  Serial.begin(115200);
  delay(500);

  // Démarrage du bus I2C
  Wire.begin(SDA_PIN, SCL_PIN);

  // 100 kHz est plus stable pour les tests.
  // On peut passer à 400 kHz plus tard si le montage est propre.
  Wire.setClock(100000);

  // Les trois pins moteurs commandent les bases des transistors
  pinMode(MOTOR_LEFT, OUTPUT);
  pinMode(MOTOR_CENTER, OUTPUT);
  pinMode(MOTOR_RIGHT, OUTPUT);

  // On démarre avec les vibreurs éteints
  analogWrite(MOTOR_LEFT, 0);
  analogWrite(MOTOR_CENTER, 0);
  analogWrite(MOTOR_RIGHT, 0);

  Serial.println();
  Serial.println("Init TCA9548A + 3 VL53L1X");

  // Si le multiplexeur n'est pas détecté, inutile de continuer
  if (!tcaPing()) {
    Serial.println("Erreur: TCA9548A non détecté à 0x70 !");
    while (1) {
      delay(1000);
    }
  }

  Serial.println("TCA9548A OK");

  // Initialisation des trois capteurs, chacun sur son canal
  okLeft   = initSensor(sensorLeft, CHANNEL_LEFT, "GAUCHE");
  okCenter = initSensor(sensorCenter, CHANNEL_CENTER, "CENTRE");
  okRight  = initSensor(sensorRight, CHANNEL_RIGHT, "DROIT");

  Serial.println();
  Serial.println("Résumé:");
  Serial.print("GAUCHE = ");
  Serial.println(okLeft ? "OK" : "FAIL");

  Serial.print("CENTRE = ");
  Serial.println(okCenter ? "OK" : "FAIL");

  Serial.print("DROIT  = ");
  Serial.println(okRight ? "OK" : "FAIL");
}


void loop() {
  // Lecture des trois capteurs
  readSensor(sensorLeft, okLeft, CHANNEL_LEFT, distLeft, statusLeft);
  readSensor(sensorCenter, okCenter, CHANNEL_CENTER, distCenter, statusCenter);
  readSensor(sensorRight, okRight, CHANNEL_RIGHT, distRight, statusRight);

  // Mise à jour des vibreurs selon les distances mesurées
  updateMotor(okLeft, distLeft, statusLeft, MOTOR_LEFT, pulseStartLeft);
  updateMotor(okCenter, distCenter, statusCenter, MOTOR_CENTER, pulseStartCenter);
  updateMotor(okRight, distRight, statusRight, MOTOR_RIGHT, pulseStartRight);

  // Affichage des distances dans le moniteur série
  static unsigned long lastPrint = 0;

  if (millis() - lastPrint > 300) {
    lastPrint = millis();

    Serial.print("L: ");
    Serial.print(okLeft ? distLeft : -1);

    Serial.print(" / C: ");
    Serial.print(okCenter ? distCenter : -1);

    Serial.print(" / R: ");
    Serial.println(okRight ? distRight : -1);
  }
}