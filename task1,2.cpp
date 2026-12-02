#include <Arduino.h>
#include <LiquidCrystal.h>
#include <Wire.h>
#include <math.h>

// =========================================================
// --- TUNABLE TASK PARAMETERS (EDIT THESE IF NEEDED) ---
// =========================================================
const float DIST_CAL_FACTOR       = 0.515f; // Your calibrated distance factor
const float TARGET_STOP_DIST_CM   = 290.0f; // Group 29 stop distance after ramp
const unsigned long TIMED_STOP_MS = 2000;   // 2000 ms for ODD group (Group 29)
const unsigned long RAMP_HALT_MS  = 4000;   // 4-second halt at top of ramp (Task II)

// Ramp & 360-degree spin tuning
const float RAMP_ENTER_DEG        = 12.0f;  // Confirm ramp climb once tilt >= 12 deg
const float RAMP_FLAT_DEG         = 8.0f;   // Confirm flat top/bottom once tilt <= 8 deg
const int   BASE_FORWARD_PWM      = 135;    // Normal flat-ground forward PWM
const int   RAMP_EXTRA_PWM        = 120;    // 135 + 120 = 255 (100% full PWM while climbing)
const int   BRAKE_REVERSE_PWM     = 150;    // Active reverse pulse strength to kill momentum
const unsigned long BRAKE_MS      = 45;     // Active reverse brake duration at top of ramp
const int   SPIN_PWM              = 160;    // Motor speed for 360-degree in-place spin
const float TARGET_SPIN_DEG       = 340.0f; // Slightly below 360 to account for wheel momentum

// --- LCD Keypad Shield pin mapping ---
LiquidCrystal lcd(8, 9, 4, 5, 6, 7);

// --- Motor direction pins ---
const uint8_t IN1  = A1; // Left Motor Forward
const uint8_t IN2  = A2; // Left Motor Backward
const uint8_t IN3  = 12; // Right Motor Forward
const uint8_t IN4  = 13; // Right Motor Backward
const uint8_t _ENA = 11; // Left Motor Speed (PWM)
const uint8_t _ENB = 3;  // Right Motor Speed (PWM)

// --- Optical Encoder Pin ---
const uint8_t ENCODER_LEFT_PIN = 2; // Right encoder removed from A5 to free I2C SCL

// --- Line Sensors ---
const uint8_t sensorLeft  = A3; // Custom Veroboard sensor
const uint8_t sensorRight = 1;  // MOVED from A4 to Pin 1 (TX) to free I2C SDA (unplug during USB upload!)
int svl = 0;
int svr = 0;

// --- MPU-6050 I2C Address (SDA = A4, SCL = A5) ---
const uint8_t MPU_ADDR = 0x68;
float axZero = 0.0f, ayZero = 0.0f;
float gzBias = 0.0f;
float filtDx = 0.0f, filtDy = 0.0f, filtAz = 1.0f;
float filteredTiltDeg = 0.0f;
float maxRampAngleDeg = 0.0f;
float yawAngleDeg = 0.0f;
unsigned long lastGyroMicros = 0;
unsigned long lastMpuTime = 0;

// --- Encoder Disc Specifications ---
const uint8_t SLOTS_PER_REV = 20;
const float WHEEL_CIRCUMFERENCE_CM = 20.42f;

volatile unsigned long leftPulseCount = 0;
void isrLeftWheel() { leftPulseCount++; }

// --- Distance & Timing Tracking ---
unsigned long moveStartTime = 0;
unsigned long lastSampleTime = 0;
unsigned long lastLcdUpdate = 0;
unsigned long stateStartTime = 0;
int rampEnterCount = 0;
int rampFlatCount = 0;
bool descendStarted = false;

float totalDistanceCm = 0.0f;
float postRampDistanceCm = 0.0f;

// --- State Machine ---
enum RunState {
  STATE_IDLE,
  STATE_RAMP_APPROACH,
  STATE_RAMP_CLIMBING,
  STATE_RAMP_TOP_WAIT,
  STATE_RAMP_SPIN_360,
  STATE_RAMP_DESCENDING,
  STATE_POST_RAMP_TRACK,
  STATE_TIMED_STOP,
  STATE_RESUME_TO_END
};
RunState currentState = STATE_IDLE;
bool combinedMode = true;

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

void driveForward(int extraPwm = 0) {
  int spd = constrain(BASE_FORWARD_PWM + extraPwm, 0, 255);
  analogWrite(_ENA, spd);
  analogWrite(_ENB, spd);
  digitalWrite(IN1, LOW);
  digitalWrite(IN2, HIGH);
  digitalWrite(IN3, LOW);
  digitalWrite(IN4, HIGH);
}

void driveBackward(int spd = 105) {
  analogWrite(_ENA, spd);
  analogWrite(_ENB, spd);
  digitalWrite(IN1, HIGH);
  digitalWrite(IN2, LOW);
  digitalWrite(IN3, HIGH);
  digitalWrite(IN4, LOW);
}

void turnLeft() {
  analogWrite(_ENA, 105);
  analogWrite(_ENB, 145);

  // forward
  digitalWrite(IN1, LOW);
  digitalWrite(IN2, HIGH);

  // backward
  digitalWrite(IN3, HIGH);
  digitalWrite(IN4, LOW);
  delay(220);
  digitalWrite(IN3, LOW);
  digitalWrite(IN4, LOW);
}

void turnRight() {
  analogWrite(_ENA, 145);
  analogWrite(_ENB, 105);

  // backward
  digitalWrite(IN1, HIGH);
  digitalWrite(IN2, LOW);
  delay(220);
  digitalWrite(IN1, LOW);
  digitalWrite(IN2, LOW);

  // forward
  digitalWrite(IN3, LOW);
  digitalWrite(IN4, HIGH);
}

// Forward-only steering on the ramp so momentum never stalls uphill
void rampTurnLeft() {
  analogWrite(_ENA, 255);
  analogWrite(_ENB, 150);
  digitalWrite(IN1, LOW);
  digitalWrite(IN2, HIGH);
  digitalWrite(IN3, LOW);
  digitalWrite(IN4, HIGH);
}

void rampTurnRight() {
  analogWrite(_ENA, 150);
  analogWrite(_ENB, 255);
  digitalWrite(IN1, LOW);
  digitalWrite(IN2, HIGH);
  digitalWrite(IN3, LOW);
  digitalWrite(IN4, HIGH);
}

// Continuous in-place spin without delay() for smooth 360-deg gyro integration
void spinInPlace() {
  analogWrite(_ENA, SPIN_PWM);
  analogWrite(_ENB, SPIN_PWM);
  digitalWrite(IN1, LOW);
  digitalWrite(IN2, HIGH);
  digitalWrite(IN3, HIGH);
  digitalWrite(IN4, LOW);
}

// =========================================================
// --- MPU-6050 FUNCTIONS (HARDWARE DLPF + SIGNED FILTER) ---
// =========================================================
void initMPU6050() {
  Wire.begin();
  Wire.setWireTimeout(3000, true); // Prevents I2C freeze on loose wire

  // Wake up MPU-6050
  Wire.beginTransmission(MPU_ADDR);
  Wire.write(0x6B);
  Wire.write(0x00);
  Wire.endTransmission(true);

  // Hardware Digital Low-Pass Filter = 10 Hz (blocks motor vibration inside sensor)
  Wire.beginTransmission(MPU_ADDR);
  Wire.write(0x1A);
  Wire.write(0x05);
  Wire.endTransmission(true);

  // Accelerometer range +/- 2g (16384 LSB/g)
  Wire.beginTransmission(MPU_ADDR);
  Wire.write(0x1C);
  Wire.write(0x00);
  Wire.endTransmission(true);

  // Gyroscope range +/- 250 deg/s (131 LSB/(deg/s))
  Wire.beginTransmission(MPU_ADDR);
  Wire.write(0x1B);
  Wire.write(0x00);
  Wire.endTransmission(true);
}

bool readMPURaw(int16_t &acX, int16_t &acY, int16_t &acZ, int16_t &gyZ) {
  Wire.beginTransmission(MPU_ADDR);
  Wire.write(0x3B);
  if (Wire.endTransmission(false) != 0) return false;

  if (Wire.requestFrom(MPU_ADDR, (uint8_t)14, (uint8_t)true) != 14) return false;

  acX = (Wire.read() << 8) | Wire.read();
  acY = (Wire.read() << 8) | Wire.read();
  acZ = (Wire.read() << 8) | Wire.read();
  Wire.read(); Wire.read(); // Skip Temp
  Wire.read(); Wire.read(); // Skip GyX
  Wire.read(); Wire.read(); // Skip GyY
  gyZ = (Wire.read() << 8) | Wire.read();
  return true;
}

bool calibrateMPU6050() {
  long sumAx = 0, sumAy = 0, sumAz = 0, sumGz = 0;
  int valid = 0;
  for (int i = 0; i < 80; i++) {
    int16_t ax, ay, az, gz;
    if (readMPURaw(ax, ay, az, gz)) {
      sumAx += ax;
      sumAy += ay;
      sumAz += az;
      sumGz += gz;
      valid++;
    }
    delay(5);
  }
  if (valid > 0) {
    axZero = (sumAx / (float)valid) / 16384.0f;
    ayZero = (sumAy / (float)valid) / 16384.0f;
    filtAz = (sumAz / (float)valid) / 16384.0f;
    gzBias = sumGz / (float)valid;
  } else {
    filtAz = 1.0f;
  }
  filtDx = 0.0f;
  filtDy = 0.0f;
  filteredTiltDeg = 0.0f;
  return (valid > 0);
}

// Samples every 15 ms and filters signed axes BEFORE sqrt() so +/- vibrations cancel out
bool updateTiltAngle(unsigned long currentTime) {
  if (currentTime - lastMpuTime < 15) return false;
  lastMpuTime = currentTime;

  int16_t rawAx, rawAy, rawAz, rawGz;
  if (!readMPURaw(rawAx, rawAy, rawAz, rawGz)) return false;

  float dx = (rawAx / 16384.0f) - axZero;
  float dy = (rawAy / 16384.0f) - ayZero;
  float az = rawAz / 16384.0f;

  filtDx = (0.60f * filtDx) + (0.40f * dx);
  filtDy = (0.60f * filtDy) + (0.40f * dy);
  filtAz = (0.60f * filtAz) + (0.40f * az);

  float azSafe = fabs(filtAz);
  if (azSafe < 0.05f) azSafe = 0.05f;

  filteredTiltDeg = atan2(sqrt(filtDx * filtDx + filtDy * filtDy), azSafe) * 180.0f / PI;
  return true;
}

// =========================================================
// --- DISTANCE & LINE FOLLOWING HELPERS ---
// =========================================================
void flushDistance(bool countPostRamp) {
  noInterrupts();
  unsigned long currentLeftPulses = leftPulseCount;
  leftPulseCount = 0;
  interrupts();

  float avgPulses = (currentLeftPulses / 2.0f) * DIST_CAL_FACTOR;
  float distDelta = (avgPulses / SLOTS_PER_REV) * WHEEL_CIRCUMFERENCE_CM;

  totalDistanceCm += distDelta;
  if (countPostRamp) {
    postRampDistanceCm += distDelta;
  }
}

void clearPulses() {
  noInterrupts();
  leftPulseCount = 0;
  interrupts();
}

// Returns true if finish line (svl == HIGH && svr == HIGH) is detected
bool followLineStep(int extraForwardPwm, bool allowFinishStop, bool onRamp = false) {
  svl = digitalRead(sensorLeft);
  svr = digitalRead(sensorRight);

  if (svl == LOW && svr == HIGH) {
    if (onRamp) rampTurnLeft(); else turnLeft();
  } else if (svl == LOW && svr == LOW) {
    driveForward(extraForwardPwm);
  } else if (svl == HIGH && svr == LOW) {
    if (onRamp) rampTurnRight(); else turnRight();
  } else if (svl == HIGH && svr == HIGH) {
    if (allowFinishStop) {
      return true;
    } else {
      driveForward(extraForwardPwm);
    }
  }
  return false;
}

void showLiveTimeAndDist(unsigned long currentTime) {
  float elapsedSec = (currentTime - moveStartTime) / 1000.0f;
  lcd.setCursor(0, 0);
  lcd.print("T:");
  lcd.print(elapsedSec, 1);
  lcd.print("s ");
  if (combinedMode) {
    lcd.print("A:");
    lcd.print(maxRampAngleDeg, 1);
    lcd.print("  ");
  } else {
    lcd.print("        ");
  }

  lcd.setCursor(0, 1);
  lcd.print("D:");
  lcd.print(totalDistanceCm, 1);
  lcd.print(" cm    ");
}

void handleFinishLine(unsigned long currentTime) {
  flushDistance(false);
  stopMotors();
  currentState = STATE_IDLE;

  float totalTimeSec = (currentTime - moveStartTime) / 1000.0f;
  lcd.clear();
  lcd.setCursor(0, 0);
  lcd.print("T:");
  lcd.print(totalTimeSec, 1);
  lcd.print("s");
  if (combinedMode) {
    lcd.print(" A:");
    lcd.print(maxRampAngleDeg, 1);
  }

  lcd.setCursor(0, 1);
  lcd.print("Dist:");
  lcd.print(totalDistanceCm, 1);
  lcd.print(" cm");
}

// =========================================================
// --- SETUP ---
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

  pinMode(ENCODER_LEFT_PIN, INPUT_PULLUP);
  attachInterrupt(digitalPinToInterrupt(ENCODER_LEFT_PIN), isrLeftWheel, RISING);

  initMPU6050();

  lcd.clear();
  lcd.setCursor(0, 0);
  lcd.print("SEL:Task 1+22");
  lcd.setCursor(0, 1);
  lcd.print("UP :Task 1 Only");
}

// =========================================================
// --- MAIN LOOP ---
// =========================================================
void loop() {
  unsigned long currentTime = millis();

  // ==========================================
  // IDLE: WAIT FOR SELECT (T1+T2) OR UP (T1)
  // ==========================================
  if (currentState == STATE_IDLE) {
    int btnValue = analogRead(A0);
    bool startCombined = (btnValue >= 600 && btnValue < 800); // SELECT
    bool startTask1Only = (btnValue >= 60 && btnValue < 200); // UP

    if (startCombined || startTask1Only) {
      combinedMode = startCombined;
      lcd.clear();
      lcd.setCursor(0, 0);
      lcd.print("Calibrating...");

      if (combinedMode) {
        if (!calibrateMPU6050()) {
          lcd.setCursor(0, 1);
          lcd.print("MPU I2C ERROR!");
          delay(1000);
        }
      } else {
        delay(500);
      }

      totalDistanceCm = 0.0f;
      postRampDistanceCm = 0.0f;
      maxRampAngleDeg = 0.0f;
      descendStarted = false;
      rampEnterCount = 0;
      rampFlatCount = 0;
      clearPulses();

      currentTime = millis();
      moveStartTime = currentTime;
      lastSampleTime = currentTime;
      lastLcdUpdate = currentTime;
      lastMpuTime = currentTime;

      lcd.clear();
      currentState = combinedMode ? STATE_RAMP_APPROACH : STATE_POST_RAMP_TRACK;
      driveForward();
    }
    return;
  }

  // ==========================================
  // TASK II - STEP 1: APPROACHING RAMP
  // ==========================================
  if (currentState == STATE_RAMP_APPROACH) {
    followLineStep(0, false, false);

    if (updateTiltAngle(currentTime)) {
      if (filteredTiltDeg >= RAMP_ENTER_DEG) {
        rampEnterCount++;
      } else if (rampEnterCount > 0) {
        rampEnterCount--;
      }
    }

    if (currentTime - lastSampleTime >= 100) {
      lastSampleTime = currentTime;
      flushDistance(false);
    }

    if (currentTime - lastLcdUpdate >= 200) {
      lastLcdUpdate = currentTime;
      lcd.setCursor(0, 0);
      lcd.print("App:");
      lcd.print(filteredTiltDeg, 1);
      lcd.print(" deg    ");
      lcd.setCursor(0, 1);
      lcd.print("Dist:");
      lcd.print(totalDistanceCm, 1);
      lcd.print(" cm   ");
    }

    // 4 samples * 15 ms = ~60 ms confirmed climb
    if (rampEnterCount >= 4) {
      rampEnterCount = 0;
      rampFlatCount = 0;
      maxRampAngleDeg = filteredTiltDeg;
      currentState = STATE_RAMP_CLIMBING;
    }
  }

  // ==========================================
  // TASK II - STEP 2: CLIMBING RAMP & STOP AT TOP
  // ==========================================
  else if (currentState == STATE_RAMP_CLIMBING) {
    followLineStep(RAMP_EXTRA_PWM, false, true);

    if (updateTiltAngle(currentTime)) {
      if (filteredTiltDeg > maxRampAngleDeg) {
        maxRampAngleDeg = filteredTiltDeg;
      }
      if (filteredTiltDeg <= RAMP_FLAT_DEG) {
        rampFlatCount++;
      } else if (rampFlatCount > 0) {
        rampFlatCount--;
      }
    }

    if (currentTime - lastSampleTime >= 100) {
      lastSampleTime = currentTime;
      flushDistance(false);
    }

    if (currentTime - lastLcdUpdate >= 200) {
      lastLcdUpdate = currentTime;
      lcd.setCursor(0, 0);
      lcd.print("Clmb:");
      lcd.print(filteredTiltDeg, 1);
      lcd.print(" M:");
      lcd.print(maxRampAngleDeg, 1);
      lcd.print(" ");
      lcd.setCursor(0, 1);
      lcd.print("Dist:");
      lcd.print(totalDistanceCm, 1);
      lcd.print(" cm   ");
    }

    // 3 samples * 15 ms = ~45 ms confirmed flat top -> brake immediately
    if (rampFlatCount >= 3) {
      driveBackward(BRAKE_REVERSE_PWM);
      delay(BRAKE_MS);
      flushDistance(false);
      stopMotors();

      rampFlatCount = 0;
      stateStartTime = millis();
      lcd.clear();
      lcd.setCursor(0, 0);
      lcd.print("Ramp Ang:");
      lcd.print(maxRampAngleDeg, 1);
      lcd.print("deg");
      currentState = STATE_RAMP_TOP_WAIT;
    }
  }

  // ==========================================
  // TASK II - STEP 3A: HALT 4 SECONDS AT TOP
  // ==========================================
  else if (currentState == STATE_RAMP_TOP_WAIT) {
    clearPulses();
    unsigned long elapsed = currentTime - stateStartTime;

    if (currentTime - lastLcdUpdate >= 200) {
      lastLcdUpdate = currentTime;
      float remainSec = (RAMP_HALT_MS > elapsed) ? (RAMP_HALT_MS - elapsed) / 1000.0f : 0.0f;
      lcd.setCursor(0, 1);
      lcd.print("Wait: ");
      lcd.print(remainSec, 1);
      lcd.print(" s     ");
    }

    if (elapsed >= RAMP_HALT_MS) {
      yawAngleDeg = 0.0f;
      lastGyroMicros = micros();
      stateStartTime = currentTime;
      lcd.setCursor(0, 1);
      lcd.print("Spinning 360... ");
      spinInPlace();
      currentState = STATE_RAMP_SPIN_360;
    }
  }

  // ==========================================
  // TASK II - STEP 3B: 360-DEGREE ROTATION
  // ==========================================
  else if (currentState == STATE_RAMP_SPIN_360) {
    clearPulses();

    int16_t ax, ay, az, gz;
    if (readMPURaw(ax, ay, az, gz)) {
      unsigned long nowMicros = micros();
      float dt = (nowMicros - lastGyroMicros) / 1000000.0f;
      lastGyroMicros = nowMicros;
      float gzDegPerSec = (gz - gzBias) / 131.0f;
      yawAngleDeg += fabs(gzDegPerSec) * dt;
    }

    if (currentTime - lastLcdUpdate >= 200) {
      lastLcdUpdate = currentTime;
      lcd.setCursor(0, 1);
      lcd.print("Spin: ");
      lcd.print((int)yawAngleDeg);
      lcd.print(" deg    ");
    }

    if (yawAngleDeg >= TARGET_SPIN_DEG || (currentTime - stateStartTime >= 6000)) {
      stopMotors();
      delay(300);
      clearPulses();
      filtDx = 0.0f;
      filtDy = 0.0f;
      filteredTiltDeg = 0.0f;
      rampEnterCount = 0;
      rampFlatCount = 0;
      descendStarted = false;
      lastSampleTime = millis();
      lastMpuTime = millis();
      lcd.clear();
      currentState = STATE_RAMP_DESCENDING;
      driveForward();
    }
  }

  // ==========================================
  // TASK II -> TASK I TRANSITION: DESCEND RAMP
  // ==========================================
  else if (currentState == STATE_RAMP_DESCENDING) {
    followLineStep(0, false, false);

    if (updateTiltAngle(currentTime)) {
      if (!descendStarted) {
        if (filteredTiltDeg >= RAMP_ENTER_DEG) {
          rampEnterCount++;
        } else if (rampEnterCount > 0) {
          rampEnterCount--;
        }
      } else {
        if (filteredTiltDeg <= RAMP_FLAT_DEG) {
          rampFlatCount++;
        } else if (rampFlatCount > 0) {
          rampFlatCount--;
        }
      }
    }

    if (currentTime - lastSampleTime >= 100) {
      lastSampleTime = currentTime;
      flushDistance(false);
    }

    if (currentTime - lastLcdUpdate >= 250) {
      lastLcdUpdate = currentTime;
      showLiveTimeAndDist(currentTime);
    }

    if (!descendStarted && rampEnterCount >= 4) {
      descendStarted = true;
      rampEnterCount = 0;
      rampFlatCount = 0;
    } else if (descendStarted && rampFlatCount >= 4) {
      postRampDistanceCm = 0.0f;
      rampFlatCount = 0;
      currentState = STATE_POST_RAMP_TRACK;
    }
  }

  // ==========================================
  // TASK I - STEP 1: TRACK FOR X0 CM
  // ==========================================
  else if (currentState == STATE_POST_RAMP_TRACK) {
    bool hitFinish = followLineStep(0, true, false);
    if (hitFinish) {
      handleFinishLine(currentTime);
      return;
    }

    if (currentTime - lastSampleTime >= 100) {
      lastSampleTime = currentTime;
      flushDistance(true);
    }

    if (currentTime - lastLcdUpdate >= 250) {
      lastLcdUpdate = currentTime;
      showLiveTimeAndDist(currentTime);
    }

    if (postRampDistanceCm >= TARGET_STOP_DIST_CM) {
      stopMotors();
      stateStartTime = currentTime;
      lcd.clear();
      showLiveTimeAndDist(currentTime);
      currentState = STATE_TIMED_STOP;
    }
  }

  // ==========================================
  // TASK I - STEP 2 & 3: TIMED STOP (2s ODD)
  // ==========================================
  else if (currentState == STATE_TIMED_STOP) {
    clearPulses();
    if (currentTime - lastLcdUpdate >= 250) {
      lastLcdUpdate = currentTime;
      showLiveTimeAndDist(currentTime);
    }

    if (currentTime - stateStartTime >= TIMED_STOP_MS) {
      lastSampleTime = millis();
      currentState = STATE_RESUME_TO_END;
      driveForward();
    }
  }

  // ==========================================
  // TASK I - STEP 4 & 5: RESUME TO FINISH LINE
  // ==========================================
  else if (currentState == STATE_RESUME_TO_END) {
    bool hitFinish = followLineStep(0, true, false);
    if (hitFinish) {
      handleFinishLine(currentTime);
      return;
    }

    if (currentTime - lastSampleTime >= 100) {
      lastSampleTime = currentTime;
      flushDistance(false);
    }

    if (currentTime - lastLcdUpdate >= 250) {
      lastLcdUpdate = currentTime;
      showLiveTimeAndDist(currentTime);
    }
  }
}