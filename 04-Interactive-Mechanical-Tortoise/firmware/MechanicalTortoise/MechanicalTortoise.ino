#include <Servo.h>

// ----------------------------------------------------
// Pins
// ----------------------------------------------------
const int ldrPin      = A0;
const int overridePin = 2;   // switch to GND
const int masterPin   = 4;   // switch to GND
const int servoPin    = 9;   // servo signal (orange)
const int motorPin    = 11;  // to transistor base via 1k resistor

// ----------------------------------------------------
// Leg motor speed (0-255)
// ----------------------------------------------------
const int LEG_SPEED = 150;

// ----------------------------------------------------
// Light thresholds
// ----------------------------------------------------
const int LDR_WAKE  = 380;
const int LDR_SLEEP = 250;

// Light change must persist this long (rejects flicker)
const unsigned long HOLD_MS = 200;

// ----------------------------------------------------
// Servo positions and speed
// ----------------------------------------------------
const int SERVO_RETRACTED = 1;
const int SERVO_EXTENDED  = 179;

// Head speed: ms per degree (30 = ~5.3 s full stroke)
const unsigned long STEP_DELAY_MS = 30;

Servo headServo;

int currentServoPos = SERVO_RETRACTED;
int targetServoPos  = SERVO_RETRACTED;
unsigned long lastStepMs = 0;

// ----------------------------------------------------
// State
// ----------------------------------------------------
bool awake = false;
bool legsRunning = false;
bool changePending = false;
unsigned long changeStart = 0;

// ----------------------------------------------------
// SETUP
// ----------------------------------------------------
void setup() {
  Serial.begin(9600);
  pinMode(masterPin, INPUT_PULLUP);
  pinMode(overridePin, INPUT_PULLUP);
  pinMode(motorPin, OUTPUT);
  legsStop();

  // Start with head retracted
  headServo.write(SERVO_RETRACTED);
  headServo.attach(servoPin);
  delay(500);
  Serial.println("TURTLE READY");
}

// ----------------------------------------------------
// MAIN LOOP
// ----------------------------------------------------
void loop() {
  unsigned long now = millis();
  stepServo(now);

  int ldrValue = analogRead(ldrPin);
  bool masterOn =
      (digitalRead(masterPin) == LOW);
  bool overrideActive =
      (digitalRead(overridePin) == LOW);

  // 1. MASTER SWITCH - highest priority
  if (!masterOn) {
    awake = false;
    changePending = false;
  }
  // 2. OVERRIDE SWITCH - forces turtle awake
  else if (overrideActive) {
    awake = true;
    changePending = false;
  }
  // 3. LIGHT SENSOR
  else {
    bool lightSaysAwake;
    if (awake) {
      lightSaysAwake = (ldrValue > LDR_SLEEP);
    }
    else {
      lightSaysAwake = (ldrValue > LDR_WAKE);
    }

    if (lightSaysAwake == awake) {
      changePending = false;
    }
    else {
      if (!changePending) {
        changePending = true;
        changeStart = now;
      }
      if (now - changeStart >= HOLD_MS) {
        awake = lightSaysAwake;
        changePending = false;
        Serial.println(awake ? "WAKING UP" : "GOING TO SLEEP");
      }
    }
  }

  // 4. HEAD AND LEGS FOLLOW THE AWAKE STATE
  targetServoPos = awake ? SERVO_EXTENDED : SERVO_RETRACTED;
  updateLegs();

  printStatus(
    ldrValue,
    masterOn,
    overrideActive
  );
  delay(5);
}

// ----------------------------------------------------
// Legs only walk when awake AND head is fully out.
// For legs to start with the head, use: bool wantLegs = awake;
// ----------------------------------------------------
void updateLegs() {
  bool wantLegs =
      awake && (currentServoPos == SERVO_EXTENDED);
  if (wantLegs == legsRunning) {
    return;
  }
  legsRunning = wantLegs;
  if (legsRunning) {
    legsForward();
    Serial.println("LEGS START");
  }
  else {
    legsStop();
    Serial.println("LEGS STOP");
  }
}

// ----------------------------------------------------
// Slow servo movement - one degree per STEP_DELAY_MS
// ----------------------------------------------------
void stepServo(unsigned long now) {
  if (currentServoPos == targetServoPos) {
    return;
  }
  if (now - lastStepMs < STEP_DELAY_MS) {
    return;
  }
  lastStepMs = now;

  if (targetServoPos > currentServoPos) {
    currentServoPos++;
  }
  else {
    currentServoPos--;
  }
  headServo.write(currentServoPos);
}

// ----------------------------------------------------
// Motor control (single transistor - forward only)
// ----------------------------------------------------
void legsForward() {
  analogWrite(motorPin, LEG_SPEED);
}

void legsStop() {
  analogWrite(motorPin, 0);
}

// ----------------------------------------------------
// Serial monitoring
// ----------------------------------------------------
void printStatus(
  int ldrValue,
  bool masterOn,
  bool overrideActive
) {
  static unsigned long lastPrint = 0;
  unsigned long now = millis();

  if (now - lastPrint < 300) {
    return;
  }
  lastPrint = now;

  Serial.print("LDR: ");
  Serial.print(ldrValue);
  Serial.print(" | Master: ");
  Serial.print(masterOn ? "ON" : "OFF");
  Serial.print(" | Override: ");
  Serial.print(overrideActive ? "ON" : "OFF");
  Serial.print(" | ");
  Serial.print(awake ? "AWAKE" : "ASLEEP");
  Serial.print(" | Servo: ");
  Serial.print(currentServoPos);
  Serial.print(" -> ");
  Serial.print(targetServoPos);
  Serial.print(" | Legs: ");
  Serial.println(legsRunning ? "RUNNING" : "STOPPED");
}
