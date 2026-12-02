#include <Arduino.h>
#include <LiquidCrystal.h>

// =========================================================
// --- TUNABLE TASK 1 PARAMETERS ---
// =========================================================
const float DIST_CAL_FACTOR       = 0.625; // Your calibrated encoder factor
const float TARGET_STOP_DIST_CM   = 290.0f; // Group 29 stop distance (change to 390.0f if needed)
const unsigned long TIMED_STOP_MS = 2000;   // 2000 ms stop for ODD group (Group 29)
const int   FORWARD_PWM           = 95;     // Straight-line speed (raise to 120-135 if too slow)

// --- LCD Keypad Shield pin mapping ---

LiquidCrystal lcd(8, 9, 4, 5, 6, 7);

// --- Motor direction & speed pins (CURRENT WIRING) ---
const uint8_t IN1  = A1; // Left Motor Forward
const uint8_t IN2  = A2; // Left Motor Backward
const uint8_t IN3  = 12; // Right Motor Forward
const uint8_t IN4  = 13; // Right Motor Backward
const uint8_t _ENA = 11; // Left Motor Speed (PWM)
const uint8_t _ENB = 3;  // Right Motor Speed (PWM)

// --- Optical Encoder Pin (Left wheel only) ---
const uint8_t ENCODER_LEFT_PIN     = 2;
const uint8_t SLOTS_PER_REV        = 20;
const float   WHEEL_CIRCUMFERENCE_CM = 20.42f;

volatile unsigned long leftPulseCount = 0;
void isrLeftWheel() { leftPulseCount++; }

// --- Line Sensors (Unplug Pin 1 during USB upload!) ---
const uint8_t sensorLeft  = A3; // Custom Veroboard sensor
const uint8_t sensorRight = 1;  // Moved from A4 to Pin 1 (TX)
int svl = 0;
int svr = 0;

// --- State Machine & Tracking ---
enum Task1State {
  STATE_IDLE,
  STATE_TRACK_TO_STOP,
  STATE_TIMED_STOP,
  STATE_RESUME_TO_FINISH
};
Task1State currentState = STATE_IDLE;

unsigned long moveStartTime  = 0;
unsigned long lastSampleTime = 0;
unsigned long lastLcdTime    = 0;
unsigned long stopStartTime  = 0;
float totalDistanceCm        = 0.0f;

// =========================================================
// --- MOTOR CONTROL FUNCTIONS ---
// =========================================================
void stopMotors() {
  digitalWrite(IN1, LOW);
  digitalWrite(IN2, LOW);
  digitalWrite(IN3, LOW);
  digitalWrite(IN4, LOW);
  analogWrite(_ENA, 0);
  analogWrite(_ENB, 0);
}

void driveForward() {
  analogWrite(_ENA, FORWARD_PWM);
  analogWrite(_ENB, FORWARD_PWM);
  digitalWrite(IN1, LOW);
  digitalWrite(IN2, HIGH);
  digitalWrite(IN3, LOW);
  digitalWrite(IN4, HIGH);
}

void driveBackward() {
  analogWrite(_ENA, 105);
  analogWrite(_ENB, 105);
  digitalWrite(IN1, HIGH);
  digitalWrite(IN2, LOW);
  digitalWrite(IN3, HIGH);
  digitalWrite(IN4, LOW);
}

void turnLeft() {
  analogWrite(_ENA, 105);
  analogWrite(_ENB, 155);

  // forward
  digitalWrite(IN1, LOW);
  digitalWrite(IN2, HIGH);

  // backward
  digitalWrite(IN3, HIGH);
  digitalWrite(IN4, LOW);
  delay(230);
  digitalWrite(IN3, LOW);
  digitalWrite(IN4, LOW);
}

void turnRight() {
  analogWrite(_ENA, 155);
  analogWrite(_ENB, 105);

  // backward
  digitalWrite(IN1, HIGH);
  digitalWrite(IN2, LOW);
  delay(230);
  digitalWrite(IN1, LOW);
  digitalWrite(IN2, LOW);

  // forward
  digitalWrite(IN3, LOW);
  digitalWrite(IN4, HIGH);
}

// =========================================================
// --- HELPER FUNCTIONS ---
// =========================================================
void flushDistance() {
  noInterrupts();
  unsigned long currentLeftPulses = leftPulseCount;
  leftPulseCount = 0;
  interrupts();

  // Matches your calibrated formula: (left + 0) / 2.0 * 0.515
  float avgPulses = (currentLeftPulses / 2.0f) * DIST_CAL_FACTOR;
  totalDistanceCm += (avgPulses / SLOTS_PER_REV) * WHEEL_CIRCUMFERENCE_CM;
}

void clearPulses() {
  noInterrupts();
  leftPulseCount = 0;
  interrupts();
}

void updateLiveLcd(unsigned long currentTime, const char* tag) {
  float elapsedSec = (currentTime - moveStartTime) / 1000.0f;

  lcd.setCursor(0, 0);
  lcd.print("T:");
  lcd.print(elapsedSec, 1);
  lcd.print("s ");
  lcd.print(tag);
  lcd.print("   ");

  lcd.setCursor(0, 1);
  lcd.print("Dist:");
  lcd.print(totalDistanceCm, 1);
  lcd.print(" cm   ");
}

void handleFinishLine(unsigned long currentTime) {
  flushDistance();
  stopMotors();
  currentState = STATE_IDLE;

  float totalTimeSec = (currentTime - moveStartTime) / 1000.0f;

  lcd.clear();
  lcd.setCursor(0, 0);
  lcd.print("Time: ");
  lcd.print(totalTimeSec, 1);
  lcd.print(" s");

  lcd.setCursor(0, 1);
  lcd.print("Dist: ");
  lcd.print(totalDistanceCm, 1);
  lcd.print(" cm");
}

// Returns true when finish line (both sensors HIGH) is detected
bool followLine() {
  svl = digitalRead(sensorLeft);
  svr = digitalRead(sensorRight);

  if (svl == LOW && svr == HIGH) {
    turnLeft();
  } else if (svl == LOW && svr == LOW) {
    driveForward();
  } else if (svl == HIGH && svr == LOW) {
    turnRight();
  } else if (svl == HIGH && svr == HIGH) {
    return true;
  }
  return false;
}

// =========================================================
// --- SETUP ---
// =========================================================
void setup() {
  // Serial disabled so Pin 1 (TX) works cleanly as sensorRight

  // LCD Init
  lcd.begin(16, 2);
  pinMode(10, OUTPUT); // Backlight
  digitalWrite(10, HIGH);

  // Motor Init
  pinMode(_ENA, OUTPUT);
  pinMode(_ENB, OUTPUT);
  pinMode(IN1, OUTPUT);
  pinMode(IN2, OUTPUT);
  pinMode(IN3, OUTPUT);
  pinMode(IN4, OUTPUT);
  stopMotors();

  // Sensor Init
  pinMode(sensorLeft, INPUT);
  pinMode(sensorRight, INPUT);

  // Encoder Init
  pinMode(ENCODER_LEFT_PIN, INPUT_PULLUP);
  attachInterrupt(digitalPinToInterrupt(ENCODER_LEFT_PIN), isrLeftWheel, RISING);

  lcd.clear();
  lcd.setCursor(0, 0);
  lcd.print("Task 1 Ready");
  lcd.setCursor(0, 1);
  lcd.print("Press SELECT");
}

// =========================================================
// --- MAIN LOOP ---
// =========================================================
void loop() {
  unsigned long currentTime = millis();

  // ------------------------------------------
  // STATE 1: WAIT FOR SELECT BUTTON
  // ------------------------------------------
  if (currentState == STATE_IDLE) {
    int btnValue = analogRead(A0);

    if (btnValue >= 600 && btnValue < 800) { // SELECT
      totalDistanceCm = 0.0f;
      clearPulses();

      lcd.clear();
      lcd.setCursor(0, 0);
      lcd.print("Starting...");
      delay(400); // Clean button release

      currentTime    = millis();
      moveStartTime  = currentTime;
      lastSampleTime = currentTime;
      lastLcdTime    = currentTime;

      currentState = STATE_TRACK_TO_STOP;
      driveForward();
    }
    return;
  }

  // ------------------------------------------
  // STATE 2: TRACK LINE UNTIL TARGET DISTANCE
  // ------------------------------------------
  if (currentState == STATE_TRACK_TO_STOP) {
    if (followLine()) {
      handleFinishLine(currentTime);
      return;
    }

    if (currentTime - lastSampleTime >= 100) {
      lastSampleTime = currentTime;
      flushDistance();
    }

    if (currentTime - lastLcdTime >= 200) {
      lastLcdTime = currentTime;
      updateLiveLcd(currentTime, "RUN");
    }

    if (totalDistanceCm >= TARGET_STOP_DIST_CM) {
      stopMotors();
      clearPulses();
      stopStartTime = currentTime;
      updateLiveLcd(currentTime, "STOP");
      currentState = STATE_TIMED_STOP;
    }
  }

  // ------------------------------------------
  // STATE 3: 2-SECOND TIMED STOP
  // ------------------------------------------
  else if (currentState == STATE_TIMED_STOP) {
    clearPulses(); // Ignore any slight wheel rock while halted

    if (currentTime - lastLcdTime >= 200) {
      lastLcdTime = currentTime;
      updateLiveLcd(currentTime, "STOP");
    }

    if (currentTime - stopStartTime >= TIMED_STOP_MS) {
      lastSampleTime = millis();
      currentState = STATE_RESUME_TO_FINISH;
      driveForward();
    }
  }

  // ------------------------------------------
  // STATE 4: RESUME TRACKING TO FINISH LINE
  // ------------------------------------------
  else if (currentState == STATE_RESUME_TO_FINISH) {
    if (followLine()) {
      handleFinishLine(currentTime);
      return;
    }

    if (currentTime - lastSampleTime >= 100) {
      lastSampleTime = currentTime;
      flushDistance();
    }

    if (currentTime - lastLcdTime >= 200) {
      lastLcdTime = currentTime;
      updateLiveLcd(currentTime, "END");
    }
  }
}