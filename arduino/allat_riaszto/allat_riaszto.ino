/*
 * Animal Deterrent System - Arduino Uno firmware
 * Author: Szatmari Zalan (AOLGK8) - SZTE BProf Thesis, 2025
 *
 * Receives ASCII commands over USB serial (115200 baud):
 *     "PAN,TILT,FIRE\n"      e.g. "92,101,1\n"
 *
 *   PAN  : pan servo angle  [0..180]
 *   TILT : tilt servo angle [30..150]
 *   FIRE : 1 = laser + pump relay ON, 0 = OFF
 *
 * Safety watchdog: if no valid command arrives within WATCHDOG_MS,
 * the pump and laser are switched off and the head returns home.
 */

#include <Servo.h>

// ---------------- Pin assignment ----------------
const uint8_t PIN_SERVO_PAN  = 9;    // PWM
const uint8_t PIN_SERVO_TILT = 10;   // PWM
const uint8_t PIN_LASER      = 7;    // laser module (+)
const uint8_t PIN_RELAY      = 6;    // relay IN (water pump)

// ---------------- Limits / defaults ----------------
const int PAN_MIN  = 0,  PAN_MAX  = 180, PAN_HOME  = 90;
const int TILT_MIN = 30, TILT_MAX = 150, TILT_HOME = 90;
const bool RELAY_ACTIVE_LOW = true;          // most relay boards are active-low
const unsigned long WATCHDOG_MS = 2000;      // failsafe timeout
const unsigned long MAX_SPRAY_MS = 3000;     // max continuous pump run time
const unsigned long SPRAY_COOLDOWN_MS = 2000;

Servo servoPan;
Servo servoTilt;

char lineBuf[24];
uint8_t lineLen = 0;

unsigned long lastCommandMs = 0;
unsigned long sprayStartMs = 0;
unsigned long sprayStopMs = 0;
bool spraying = false;

void setRelay(bool on) {
  digitalWrite(PIN_RELAY, (on != RELAY_ACTIVE_LOW) ? HIGH : LOW);
}

void allSafe() {
  setRelay(false);
  digitalWrite(PIN_LASER, LOW);
  spraying = false;
}

void setup() {
  pinMode(PIN_LASER, OUTPUT);
  pinMode(PIN_RELAY, OUTPUT);
  allSafe();

  servoPan.attach(PIN_SERVO_PAN);
  servoTilt.attach(PIN_SERVO_TILT);
  servoPan.write(PAN_HOME);
  servoTilt.write(TILT_HOME);

  Serial.begin(115200);
  Serial.println(F("READY"));
  lastCommandMs = millis();
}

void applyCommand(int pan, int tilt, int fire) {
  pan  = constrain(pan,  PAN_MIN,  PAN_MAX);
  tilt = constrain(tilt, TILT_MIN, TILT_MAX);
  servoPan.write(pan);
  servoTilt.write(tilt);

  digitalWrite(PIN_LASER, fire ? HIGH : LOW);

  unsigned long now = millis();
  if (fire) {
    bool cooldownOver = (now - sprayStopMs) >= SPRAY_COOLDOWN_MS;
    if (!spraying && cooldownOver) {
      spraying = true;
      sprayStartMs = now;
      setRelay(true);
    }
  } else if (spraying) {
    spraying = false;
    sprayStopMs = now;
    setRelay(false);
  }
}

void parseLine() {
  // Expected: "PAN,TILT,FIRE" - strtol-based tolerant parsing
  char *end;
  long pan = strtol(lineBuf, &end, 10);
  if (*end != ',') return;
  long tilt = strtol(end + 1, &end, 10);
  if (*end != ',') return;
  long fire = strtol(end + 1, &end, 10);

  applyCommand((int)pan, (int)tilt, (int)fire);
  lastCommandMs = millis();
}

void loop() {
  // ------- Serial line assembly -------
  while (Serial.available() > 0) {
    char c = (char)Serial.read();
    if (c == '\n' || c == '\r') {
      if (lineLen > 0) {
        lineBuf[lineLen] = '\0';
        parseLine();
        lineLen = 0;
      }
    } else if (lineLen < sizeof(lineBuf) - 1) {
      lineBuf[lineLen++] = c;
    } else {
      lineLen = 0; // overflow -> drop the line
    }
  }

  unsigned long now = millis();

  // ------- Spray time limiter -------
  if (spraying && (now - sprayStartMs) >= MAX_SPRAY_MS) {
    spraying = false;
    sprayStopMs = now;
    setRelay(false);
  }

  // ------- Watchdog: PC link lost -------
  if ((now - lastCommandMs) >= WATCHDOG_MS) {
    allSafe();
    servoPan.write(PAN_HOME);
    servoTilt.write(TILT_HOME);
    lastCommandMs = now; // avoid re-triggering every loop iteration
  }
}
