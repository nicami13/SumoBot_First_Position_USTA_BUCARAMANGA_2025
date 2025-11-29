#include <AltSoftSerial.h>
AltSoftSerial SerialBT;

// ======================================================
// ========================= PINES =======================
// ======================================================

// Motores
const int ENA = 2;
const int IN1 = 3;
const int IN2 = 4;
const int ENB = 7;
const int IN3 = 5;
const int IN4 = 6;

// Sensores – DOJO NEGRO / LINEA BLANCA
const int S_FRONT_LEFT  = A2;
const int S_FRONT_RIGHT = A7;
const int S_BACK        = A0;

#define UMBRAL 250   // Línea = valor bajo (< 250)

// Ultrasonido
const int TRIG = 13;
const int ECHO = 12;
const bool USE_ECHO_AVAILABLE = true;
const unsigned long US_TIMEOUT = 30000UL;

// ======================================================
// =================== VARIABLES GLOBALES ===============
// ======================================================

bool enMovimiento = false;

unsigned long reconStepStart = 0;
uint8_t  reconStep = 0;
bool reconActivo = false;

bool nudgeActivo = false;
unsigned long nudgeStart = 0;
unsigned long reconTotalStart = 0;

const unsigned long NUDGE_MS     = 300;
const uint8_t       NUDGE_PWM    = 170;
const unsigned long RECON_MAX_MS = 6000;

bool enAtaque = false;

const float DIST_DETECT = 80.0;
const float DIST_CLOSE  = 40.0;
const float DIST_LOST   = 60.0;


// ======================================================
// ====================== BASE MOTORES ==================
// ======================================================

void apagate() {
  analogWrite(ENA, 0);
  analogWrite(ENB, 0);
  digitalWrite(IN1, LOW); digitalWrite(IN2, LOW);
  digitalWrite(IN3, LOW); digitalWrite(IN4, LOW);
}

void adelante(uint8_t pwm = 200) {
  digitalWrite(IN1, HIGH); digitalWrite(IN2, LOW);
  digitalWrite(IN3, HIGH); digitalWrite(IN4, LOW);
  analogWrite(ENA, pwm);
  analogWrite(ENB, pwm);
}

void atras(uint8_t pwm = 200) {
  digitalWrite(IN1, LOW); digitalWrite(IN2, HIGH);
  digitalWrite(IN3, LOW); digitalWrite(IN4, HIGH);
  analogWrite(ENA, pwm);
  analogWrite(ENB, pwm);
}

void giroEnSitioDerecha(uint8_t pwm = 200) {
  digitalWrite(IN1, HIGH); digitalWrite(IN2, LOW);
  digitalWrite(IN3, LOW);  digitalWrite(IN4, HIGH);
  analogWrite(ENA, pwm);
  analogWrite(ENB, pwm);
}

void giroEnSitioIzquierda(uint8_t pwm = 200) {
  digitalWrite(IN1, LOW);  digitalWrite(IN2, HIGH);
  digitalWrite(IN3, HIGH); digitalWrite(IN4, LOW);
  analogWrite(ENA, pwm);
  analogWrite(ENB, pwm);
}

void gozalo() { adelante(200); }

// ======================================================
// ==================== ULTRASONIDO =====================
// ======================================================

float readDistanceCm() {
  if (!USE_ECHO_AVAILABLE) return 10000.0;

  digitalWrite(TRIG, LOW); delayMicroseconds(2);
  digitalWrite(TRIG, HIGH); delayMicroseconds(10);
  digitalWrite(TRIG, LOW);

  unsigned long dur = pulseIn(ECHO, HIGH, US_TIMEOUT);
  if (dur == 0) return 10000.0;

  return (dur / 2.0) / 29.1;
}

// ======================================================
// ============ DETECCIÓN DOJO NEGRO – LINEA BLANCA =====
// ======================================================

uint16_t readSmooth(int pin) {
  uint32_t sum = 0;
  for (int i = 0; i < 3; i++) {
    sum += analogRead(pin);
    delayMicroseconds(300);
  }
  return sum / 3;
}

uint8_t sensorActivado() {
  int izq1 = readSmooth(S_FRONT_LEFT);
  int der1 = readSmooth(S_FRONT_RIGHT);
  int at1  = readSmooth(S_BACK);

  delayMicroseconds(300);

  int izq2 = readSmooth(S_FRONT_LEFT);
  int der2 = readSmooth(S_FRONT_RIGHT);
  int at2  = readSmooth(S_BACK);

  delayMicroseconds(300);

  int izq3 = readSmooth(S_FRONT_LEFT);
  int der3 = readSmooth(S_FRONT_RIGHT);
  int at3  = readSmooth(S_BACK);

  int izq   = (izq1 + izq2 + izq3) / 3;
  int der   = (der1 + der2 + der3) / 3;
  int atras = (at1 + at2 + at3) / 3;

  if (izq   < UMBRAL) return 1;
  if (der   < UMBRAL) return 2;
  if (atras < UMBRAL) return 3;

  return 0;
}

// ======================================================
// ================= EVITAR LÍNEA (SIN CAMBIOS) =========
// ======================================================

void evitarFrenteIzq() {
  apagate(); delay(20);
  atras(255); delay(600);
  vuelta180(); delay(420);
  adelante(255); delay(170);
  apagate();
}

void evitarFrenteDer() {
  apagate(); delay(20);
  atras(255); delay(600);
  vuelta180(); delay(420);
  adelante(255); delay(300);
  apagate();
}

void evitarAtras() {
  apagate(); delay(20);
  giroEnSitioIzquierda(255); delay(570);
  adelante(255); delay(450);
  apagate();
}

// ======================================================
// ===================== ATAQUE ==========================
// ======================================================

void ataqueRectoContinuo() { adelante(255); }

void vuelta180() {
  giroEnSitioDerecha(255);
  delay(740);
  apagate();
}

// ======================================================
// ================ RECONOCIMIENTO 360 ===================
// ======================================================

void reconSetStepOutputs(uint8_t step) {
  switch (step) {
    case 0: case 1: case 2: case 3:
      giroEnSitioIzquierda(220);
      break;
    case 4:
      apagate();
      break;
    case 5: case 6: case 7:
      giroEnSitioDerecha(220);
      break;
    default:
      apagate();
      break;
  }
}

uint16_t reconStepDuration(uint8_t step) {
  if (step <= 3) return 260;
  if (step == 4) return 120;
  if (step <= 7) return 260;
  return 120;
}

void reconStart() {
  reconActivo = true;
  nudgeActivo = false;
  reconTotalStart = millis();
  reconStep = 0;
  reconStepStart = millis();
  reconSetStepOutputs(reconStep);
}

void reconRun() {
  if (!reconActivo) reconStart();

  if (sensorActivado() != 0) return;

  unsigned long now = millis();

  if (nudgeActivo) {
    if (now - nudgeStart < NUDGE_MS) {
      adelante(NUDGE_PWM);
      return;
    } else {
      nudgeActivo = false;
      apagate();
      reconTotalStart = now;
      reconStep = 0;
      reconSetStepOutputs(0);
      reconStepStart = now;
      return;
    }
  }

  if (now - reconTotalStart > RECON_MAX_MS) {
    nudgeActivo = true;
    nudgeStart = now;
    adelante(NUDGE_PWM);
    return;
  }

  if (now - reconStepStart >= reconStepDuration(reconStep)) {
    reconStep = (reconStep + 1) & 0x07;
    reconSetStepOutputs(reconStep);
    reconStepStart = now;
  }
}

// ======================================================
// ======================= SETUP =========================
// ======================================================

void setup() {
  Serial.begin(9600);

  pinMode(ENA, OUTPUT);
  pinMode(IN1, OUTPUT);
  pinMode(IN2, OUTPUT);
  pinMode(ENB, OUTPUT);
  pinMode(IN3, OUTPUT);
  pinMode(IN4, OUTPUT);

  pinMode(TRIG, OUTPUT);
  pinMode(ECHO, INPUT);

  apagate();
  SerialBT.begin(9600);
}

// ======================================================
// ======================== LOOP =========================
// ======================================================

void loop() {

  while (SerialBT.available()) {
    int v = SerialBT.read();

    if (v == '0') {
      enMovimiento = false;
      enAtaque = false;
      reconActivo = false;
      apagate();
      continue;
    }

    if (v == '1') {
      enMovimiento = true;
      enAtaque = false;
      apagate();
      gozalo();
      reconStart();
    }
  }

  if (!enMovimiento) return;


  // ===================================================
  // ========== PRIORIDAD 1 → LÍNEA (ABSOLUTA)
  // ===================================================

  uint8_t sLine = sensorActivado();
  float dist = readDistanceCm();

  if (sLine != 0) {
    enAtaque = false;
    reconActivo = false;
    apagate();

    if (sLine == 1) { evitarFrenteIzq(); return; }
    if (sLine == 2) { evitarFrenteDer(); return; }
    if (sLine == 3) { evitarAtras();     return; }
  }


  // ===================================================
  // ========== PRIORIDAD 2 → OBJETIVO (NUEVO)
  // ===================================================

  if (dist <= DIST_DETECT) {
    enAtaque = true;
    reconActivo = false;
  }


  // ===================================================
  // ========== ATAQUE (INTERRUMPE TODO MENOS LÍNEA)
  // ===================================================

  if (enAtaque) {

    if (sensorActivado() != 0) {
      enAtaque = false;
      apagate();
      return;
    }

    if (dist > DIST_LOST) {
      enAtaque = false;
      reconStart();
      return;
    }

    ataqueRectoContinuo();
    return;
  }


  // ===================================================
  // ========== PRIORIDAD 3 → RECONOCIMIENTO
  // ===================================================

  reconRun();
}
