#include <Arduino.h>
#include <LiquidCrystal.h>

// =========================================================
// --- TUNABLE TASK III PARAMETERS ---
// =========================================================
const float DIST_CAL_FACTOR       = 0.515f; // Your calibrated encoder factor
const float SLOW_DOWN_CM          = 20.0f;  // Slow down when obstacle <= 45 cm
const float STOP_OBSTACLE_CM      = 10.0f;  // Brake & reroute when obstacle <= 25 cm
const int   NORMAL_PWM            = 85;     // Slightly controlled cruise speed to prevent sliding
const int   SLOW_PWM              = 68;     // Reduced speed in caution zone
const int   REROUTE_PWM           = 115;    // Motor speed during reroute maneuver

// Reroute timing (tune these in the lab to match the obstacle box size)
const unsigned long TURN_90_MS    = 420;    // Time to turn ~90 degrees
const unsigned long PASS_SIDE_MS  = 650;    // Forward time to clear obstacle width
const unsigned long PASS_LEN_MS   = 800;    // Forward time to clear obstacle length

// --- LCD Keypad Shield pin mapping ---
LiquidCrystal lcd(8, 9, 4, 5, 6, 7);

// --- Motor direction & speed pins (UNCHANGED) ---
const uint8_t IN1  = A1;
const uint8_t IN2  = A2;
const uint8_t IN3  = 12;
const uint8_t IN4  = 13;
const uint8_t _ENA = 11;
const uint8_t _ENB = 3;

// --- Optical Encoder Pin (UNCHANGED) ---
const uint8_t ENCODER_LEFT_PIN = 2;
const uint8_t SLOTS_PER_REV = 20;
const float WHEEL_CIRCUMFERENCE_CM = 20.42f;
volatile unsigned long leftPulseCount = 0;
void isrLeftWheel() { leftPulseCount++; }

// --- Line Sensors (Unplug Pin 1 during USB upload) ---
const uint8_t sensorLeft  = A3;
const uint8_t sensorRight = 1;
int svl = 0;
int svr = 0;

// --- HC-SR04 Ultrasonic Sensor Pins (Direct wires on A4/A5) ---
const uint8_t TRIG_PIN = A4;  //  brown
const uint8_t ECHO_PIN = A5;  //  red

// --- Runtime Variables ---
bool isRunning = false;
bool lineFollowMode = true;
float totalDistanceCm = 0.0f;
float obstacleDistCm = 999.0f;
unsigned long lastSampleTime = 0;
unsigned long lastPingTime = 0;
unsigned long lastLcdTime = 0;

// =========================================================
// --- MOTOR CONTROL FUNCTIONS (MATCHING YOUR EXACT WIRING)
// =========================================================
void stopMotors() {
  digitalWrite(IN1, LOW);
  digitalWrite(IN2, LOW);
  digitalWrite(IN3, LOW);
  digitalWrite(IN4, LOW);
  analogWrite(_ENA, 0);
  analogWrite(_ENB, 0);
}

void driveForward(int pwmSpeed = NORMAL_PWM) {
  analogWrite(_ENA, pwmSpeed);
  analogWrite(_ENB, pwmSpeed);
  digitalWrite(IN1, LOW);
  digitalWrite(IN2, HIGH);
  digitalWrite(IN3, LOW);
  digitalWrite(IN4, HIGH);
}

void driveBackward(int pwmSpeed = 105) {
  analogWrite(_ENA, pwmSpeed);
  analogWrite(_ENB, pwmSpeed);
  digitalWrite(IN1, HIGH);
  digitalWrite(IN2, LOW);
  digitalWrite(IN3, HIGH);
  digitalWrite(IN4, LOW);
}

void brakeMotors() {
  // Brief reverse pulse kills forward coasting immediately
  driveBackward(140);
  delay(40);
  stopMotors();
}

// Your exact line-following turns
void turnLeft() {
  analogWrite(_ENA, 105);
  analogWrite(_ENB, 145);
  digitalWrite(IN1, LOW);
  digitalWrite(IN2, HIGH);
  digitalWrite(IN3, HIGH);
  digitalWrite(IN4, LOW);
  delay(220);
  digitalWrite(IN3, LOW);
  digitalWrite(IN4, LOW);
}

void turnRight() {
  analogWrite(_ENA, 145);
  analogWrite(_ENB, 105);
  digitalWrite(IN1, HIGH);
  digitalWrite(IN2, LOW);
  delay(220);
  digitalWrite(IN1, LOW);
  digitalWrite(IN2, LOW);
  digitalWrite(IN3, LOW);
  digitalWrite(IN4, HIGH);
}

// Continuous pivot turns (used for obstacle rerouting)
void pivotRight(int pwmSpeed) {
  analogWrite(_ENA, pwmSpeed);
  analogWrite(_ENB, pwmSpeed);
  digitalWrite(IN1, LOW);
  digitalWrite(IN2, HIGH);
  digitalWrite(IN3, HIGH);
  digitalWrite(IN4, LOW);
}

void pivotLeft(int pwmSpeed) {
  analogWrite(_ENA, pwmSpeed);
  analogWrite(_ENB, pwmSpeed);
  digitalWrite(IN1, HIGH);
  digitalWrite(IN2, LOW);
  digitalWrite(IN3, LOW);
  digitalWrite(IN4, HIGH);
}

// =========================================================
// --- ULTRASONIC & ENCODER HELPERS (ORIGINAL WORKING LOGIC)
// =========================================================
float readUltrasonicCm() {
  digitalWrite(TRIG_PIN, LOW);
  delayMicroseconds(2);
  digitalWrite(TRIG_PIN, HIGH);
  delayMicroseconds(10);
  digitalWrite(TRIG_PIN, LOW);

  // 15 ms timeout (~255 cm max range) - matches your working original sketch
  unsigned long duration = pulseIn(ECHO_PIN, HIGH, 15000UL);
  if (duration == 0) return 999.0f;

  float distCm = (0.034f * duration) / 2.0f;
  if (distCm < 2.0f) return 999.0f;
  return distCm;
}

void updateDistance() {
  noInterrupts();
  unsigned long pulses = leftPulseCount;
  leftPulseCount = 0;
  interrupts();

  float avgPulses = (pulses / 2.0f) * DIST_CAL_FACTOR;
  totalDistanceCm += (avgPulses / SLOTS_PER_REV) * WHEEL_CIRCUMFERENCE_CM;
}

// Autonomous detour around an obstacle on the black line
void rerouteAroundLineObstacle() {
  brakeMotors();
  lcd.setCursor(0, 0);
  lcd.print("OBSTACLE! Avoid ");
  delay(350);

  // 1. Back up slightly to give turning clearance
  driveBackward(105);
  delay(250);
  stopMotors();
  delay(150);

  // 2. Turn right off the line
  pivotRight(REROUTE_PWM);
  delay(TURN_90_MS);
  stopMotors();
  delay(100);

  // 3. Drive clear of obstacle side
  driveForward(REROUTE_PWM);
  delay(PASS_SIDE_MS);
  stopMotors();
  delay(100);

  // 4. Turn left parallel to the line
  pivotLeft(REROUTE_PWM);
  delay(TURN_90_MS);
  stopMotors();
  delay(100);

  // 5. Drive past the obstacle length
  driveForward(REROUTE_PWM);
  delay(PASS_LEN_MS);
  stopMotors();
  delay(100);

  // 6. Turn left back toward the line
  pivotLeft(REROUTE_PWM);
  delay(TURN_90_MS);
  stopMotors();
  delay(100);

  // 7. Creep forward until either IR sensor finds the black line (3s safety cap)
  driveForward(85);
  unsigned long searchStart = millis();
  while (millis() - searchStart < 3000) {
    if (digitalRead(sensorLeft) == HIGH || digitalRead(sensorRight) == HIGH) {
      break;
    }
  }

  // 8. Align back along the line
  pivotRight(REROUTE_PWM);
  delay(TURN_90_MS / 2);
  stopMotors();
  delay(100);

  // Clear old reading so loop() does not immediately re-trigger
  obstacleDistCm = 999.0f;

  updateDistance();
  lastSampleTime = millis();
  lastPingTime = millis();
}

// Autonomous avoidance for open-floor / free-roam demo
void avoidFreeRoamObstacle() {
  brakeMotors();
  lcd.setCursor(0, 0);
  lcd.print("STOP -> Reroute ");
  delay(350);

  driveBackward(105);
  delay(350);
  stopMotors();
  delay(150);

  pivotRight(REROUTE_PWM);
  delay(TURN_90_MS);
  stopMotors();
  delay(150);

  // Clear old reading so loop() does not immediately re-trigger
  obstacleDistCm = 999.0f;

  updateDistance();
  lastSampleTime = millis();
  lastPingTime = millis();
}

// =========================================================
// --- SETUP & LOOP ---
// =========================================================
void setup() {
  lcd.begin(16, 2);
  pinMode(10, OUTPUT);
  digitalWrite(10, HIGH);

  pinMode(_ENA, OUTPUT);
  pinMode(_ENB, OUTPUT);
  pinMode(IN1, OUTPUT);
  pinMode(IN2, OUTPUT);
  pinMode(IN3, OUTPUT);
  pinMode(IN4, OUTPUT);
  stopMotors();

  pinMode(sensorLeft, INPUT);
  pinMode(sensorRight, INPUT);

  pinMode(TRIG_PIN, OUTPUT);
  pinMode(ECHO_PIN, INPUT);

  pinMode(ENCODER_LEFT_PIN, INPUT_PULLUP);
  attachInterrupt(digitalPinToInterrupt(ENCODER_LEFT_PIN), isrLeftWheel, RISING);

  lcd.clear();
  lcd.setCursor(0, 0);
  lcd.print("SEL:Line+Avoid");
  lcd.setCursor(0, 1);
  lcd.print("UP :Free Avoid");
}

void loop() {
  unsigned long currentTime = millis();

  if (!isRunning) {
    int btn = analogRead(A0);
    bool selPressed = (btn >= 600 && btn < 800);
    bool upPressed  = (btn >= 60 && btn < 200);

    if (selPressed || upPressed) {
      lineFollowMode = selPressed;
      isRunning = true;
      totalDistanceCm = 0.0f;
      obstacleDistCm = 999.0f;

      noInterrupts();
      leftPulseCount = 0;
      interrupts();

      lcd.clear();
      lcd.setCursor(0, 0);
      lcd.print(lineFollowMode ? "Line+Avoid..." : "Free Avoid...");
      delay(400);

      unsigned long startNow = millis();
      lastSampleTime = startNow;
      lastPingTime = startNow;
      lastLcdTime = startNow;
    }
    return;
  }

  // 1. Sample Ultrasonic Sensor every 65 ms (safe above HC-SR04's 38 ms echo cycle)
  if (currentTime - lastPingTime >= 65) {
    lastPingTime = currentTime;
    obstacleDistCm = readUltrasonicCm();
  }

  // 2. Sample Encoder Distance every 200 ms (with your 0.515 factor)
  if (currentTime - lastSampleTime >= 200) {
    lastSampleTime = currentTime;
    updateDistance();
  }

  // 3. Immediate Autonomous Obstacle Response (single valid reading <= 25 cm)
  if (obstacleDistCm <= STOP_OBSTACLE_CM) {
    if (lineFollowMode) {
      rerouteAroundLineObstacle();
    } else {
      avoidFreeRoamObstacle();
    }
    return;
  }

  // Slow down smoothly if obstacle is in caution range (25-45 cm)
  int forwardPwm = (obstacleDistCm <= SLOW_DOWN_CM) ? SLOW_PWM : NORMAL_PWM;

  if (lineFollowMode) {
    svl = digitalRead(sensorLeft);
    svr = digitalRead(sensorRight);

    if (svl == LOW && svr == HIGH) {
      turnLeft();
    } else if (svl == LOW && svr == LOW) {
      driveForward(forwardPwm);
    } else if (svl == HIGH && svr == LOW) {
      turnRight();
    } else if (svl == HIGH && svr == HIGH) {
      stopMotors();
      isRunning = false;
      lcd.clear();
      lcd.setCursor(0, 0);
      lcd.print("Finished!");
      lcd.setCursor(0, 1);
      lcd.print("Dist:");
      lcd.print(totalDistanceCm, 1);
      lcd.print(" cm");
      return;
    }
  } else {
    driveForward(forwardPwm);
  }

  // 4. Update LCD every 200 ms
  if (currentTime - lastLcdTime >= 200) {
    lastLcdTime = currentTime;
    lcd.setCursor(0, 0);
    if (obstacleDistCm <= SLOW_DOWN_CM) {
      lcd.print("SLOW Obs:");
      lcd.print((int)obstacleDistCm);
      lcd.print("cm   ");
    } else if (obstacleDistCm >= 400.0f) {
      lcd.print("Obs: Clear      ");
    } else {
      lcd.print("Obs: ");
      lcd.print((int)obstacleDistCm);
      lcd.print("cm      ");
    }

    lcd.setCursor(0, 1);
    lcd.print("Dist:");
    lcd.print(totalDistanceCm, 1);
    lcd.print(" cm   ");
  }
}