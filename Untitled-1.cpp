#include <Arduino.h>
#include <ESP32Servo.h>

// ---------------- Pin Mapping (Match to your ESP32 Shield Dxx labels) ----------------
// L298N Motor Driver (ENA & ENB jumpers ON -> PWM driven directly on IN1..IN4)
const int L_IN1 = 27;  // Left motors (OUT1/OUT2) - LEDC ch 0
const int L_IN2 = 26;  // Left motors (OUT1/OUT2) - LEDC ch 1
const int R_IN1 = 25;  // Right motors (OUT3/OUT4) - LEDC ch 2
const int R_IN2 = 33;  // Right motors (OUT3/OUT4) - LEDC ch 3

// Sensors / Actuators
const int SERVO_PIN = 13;  // SG90 Servo signal (orange wire)
const int TRIG_PIN  = 17;  // HC-SR04 TRIG
const int ECHO_PIN  = 16;  // HC-SR04 ECHO (use a voltage divider 5V -> 3.3V)

// Optional (Disabled since neither is connected in your build)
const bool USE_IR_SENSOR = false;
const int  IR_PIN        = 34;
const bool USE_BUZZER    = false;
const int  BUZZER_PIN    = 15;

// ---------------- Motor PWM (LEDC) ----------------
const int PWM_FREQ     = 18000; // 18 kHz quiet PWM
const int PWM_RES_BITS = 10;    // 0..1023
const int PWM_MAX      = (1 << PWM_RES_BITS) - 1;

const int CH_L_IN1 = 0;
const int CH_L_IN2 = 1;
const int CH_R_IN1 = 2;
const int CH_R_IN2 = 3;

// ---------------- Motor Direction Inversion ----------------
// If either side spins backward when moving FORWARD, flip its flag.
bool LEFT_INVERT  = false;
bool RIGHT_INVERT = false;

// ---------------- Behavior Tunables ----------------
const int BASE_SPEED        = 650; // 0..1023 (L298N drops ~1.5-2V, so slightly higher PWM helps)
const int TURN_SPEED        = 550;
const int REVERSE_SPEED     = 550;
const int SAFE_DISTANCE_CM  = 30;  // Obstacle stop/avoid threshold
const int CLEAR_DISTANCE_CM = 45;  // Full-speed cruise threshold
const int TURN_ANGLE_L      = 150; // Servo look left
const int TURN_ANGLE_C      = 90;  // Servo center
const int TURN_ANGLE_R      = 30;  // Servo look right
const int REVERSE_MS        = 350;
const int PIVOT_MS          = 300;
const int IR_EDGE_THRESHOLD = 1600;

// ---------------- Globals ----------------
Servo scanServo;

// ---------------- Utilities ----------------
void beep(int ms) {
  if (!USE_BUZZER) return;
  digitalWrite(BUZZER_PIN, HIGH);
  delay(ms);
  digitalWrite(BUZZER_PIN, LOW);
}

long singlePingCM(unsigned long timeout_us = 25000UL) {
  digitalWrite(TRIG_PIN, LOW);
  delayMicroseconds(2);
  digitalWrite(TRIG_PIN, HIGH);
  delayMicroseconds(10);
  digitalWrite(TRIG_PIN, LOW);

  unsigned long dur = pulseIn(ECHO_PIN, HIGH, timeout_us);
  if (dur == 0) return 999; // No echo within range
  return dur / 58;
}

long distanceCM() {
  const int N = 5;
  long d[N];
  for (int i = 0; i < N; i++) {
    d[i] = singlePingCM();
    delay(10);
  }
  // Median filter to reject stray ultrasonic spikes
  for (int i = 0; i < N - 1; i++) {
    for (int j = i + 1; j < N; j++) {
      if (d[j] < d[i]) {
        long t = d[i];
        d[i] = d[j];
        d[j] = t;
      }
    }
  }
  return d[N / 2];
}

// Drives one L298N H-bridge channel with ENA/ENB jumpers installed
void setBridge(int speed, int chIn1, int chIn2, bool invert) {
  int mag = abs(speed);
  if (mag > PWM_MAX) mag = PWM_MAX;

  if (mag == 0) {
    ledcWrite(chIn1, 0);
    ledcWrite(chIn2, 0);
    return;
  }

  bool forward = (speed > 0);
  if (invert) forward = !forward;

  if (forward) {
    ledcWrite(chIn1, mag);
    ledcWrite(chIn2, 0);
  } else {
    ledcWrite(chIn1, 0);
    ledcWrite(chIn2, mag);
  }
}

void driveLeft(int speed)  { setBridge(speed, CH_L_IN1, CH_L_IN2, LEFT_INVERT); }
void driveRight(int speed) { setBridge(speed, CH_R_IN1, CH_R_IN2, RIGHT_INVERT); }

void stopAll() {
  driveLeft(0);
  driveRight(0);
}

void forward(int s = BASE_SPEED)    { driveLeft(+s); driveRight(+s); }
void reverse(int s = REVERSE_SPEED) { driveLeft(-s); driveRight(-s); }
void pivotLeft(int s = TURN_SPEED)  { driveLeft(-s); driveRight(+s); }
void pivotRight(int s = TURN_SPEED) { driveLeft(+s); driveRight(-s); }

void aimServo(int angle) {
  scanServo.write(angle);
  delay(200);
}

int chooseBestTurn() {
  aimServo(TURN_ANGLE_L);
  long dL = distanceCM();
  aimServo(TURN_ANGLE_R);
  long dR = distanceCM();
  aimServo(TURN_ANGLE_C);

  Serial.print("Scan L: "); Serial.print(dL);
  Serial.print(" cm | R: "); Serial.print(dR); Serial.println(" cm");

  return (dL >= dR) ? +1 : -1; // +1 = left, -1 = right
}

void setup() {
  Serial.begin(115200);

  // Configure LEDC PWM directly on L298N IN1..IN4
  ledcSetup(CH_L_IN1, PWM_FREQ, PWM_RES_BITS);
  ledcSetup(CH_L_IN2, PWM_FREQ, PWM_RES_BITS);
  ledcSetup(CH_R_IN1, PWM_FREQ, PWM_RES_BITS);
  ledcSetup(CH_R_IN2, PWM_FREQ, PWM_RES_BITS);

  ledcAttachPin(L_IN1, CH_L_IN1);
  ledcAttachPin(L_IN2, CH_L_IN2);
  ledcAttachPin(R_IN1, CH_R_IN1);
  ledcAttachPin(R_IN2, CH_R_IN2);

  stopAll();

  // Ultrasonic pins
  pinMode(TRIG_PIN, OUTPUT);
  pinMode(ECHO_PIN, INPUT);

  if (USE_BUZZER) {
    pinMode(BUZZER_PIN, OUTPUT);
    digitalWrite(BUZZER_PIN, LOW);
  }

  // Servo setup
  scanServo.setPeriodHertz(50);
  scanServo.attach(SERVO_PIN, 500, 2500);
  aimServo(TURN_ANGLE_C);

  delay(300);
  beep(100);
  Serial.println("L298N 4WD Robot Ready.");
}

void loop() {
  // Optional IR edge detection (disabled by default)
  if (USE_IR_SENSOR) {
    int ir = analogRead(IR_PIN);
    if (ir < IR_EDGE_THRESHOLD) {
      stopAll();
      beep(60);
      reverse(REVERSE_SPEED);
      delay(REVERSE_MS);
      stopAll();
      int turnDir = chooseBestTurn();
      (turnDir > 0) ? pivotLeft() : pivotRight();
      delay(PIVOT_MS);
      stopAll();
      return;
    }
  }

  // Ultrasonic obstacle avoidance
  long dC = distanceCM();
  Serial.print("Center: "); Serial.print(dC); Serial.println(" cm");

  if (dC <= SAFE_DISTANCE_CM) {
    stopAll();
    beep(60);
    reverse(REVERSE_SPEED);
    delay(REVERSE_MS);
    stopAll();

    int turnDir = chooseBestTurn();
    (turnDir > 0) ? pivotLeft() : pivotRight();
    delay(PIVOT_MS);
    stopAll();
  } else if (dC < CLEAR_DISTANCE_CM) {
    forward(BASE_SPEED * 3 / 4);
  } else {
    forward(BASE_SPEED);
  }

  delay(20);
}
