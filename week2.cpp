#include <Arduino.h>
#include <LiquidCrystal.h>

// --- LCD Keypad Shield pin mapping ---
LiquidCrystal lcd(8, 9, 4, 5, 6, 7);

// --- Motor direction pins ---
const uint8_t IN1 = A1;  // Left Motor Forward
const uint8_t IN2 = A2;  // Left Motor Backward
const uint8_t IN3 = 12;  // Right Motor Forward
const uint8_t IN4 = 13;  // Right Motor Backward
// const uint8_t _ENA = 11; // Motor Speed (Shared)
// const uint8_t _ENB = 11; // Motor Speed (Shared)

// // --- Optical Encoder Hardware Interrupt Pins ---
// const uint8_t ENCODER_LEFT_PIN  = 2; 
// const uint8_t ENCODER_RIGHT_PIN = 3; 

const uint8_t _ENA = 11; // Left Motor Speed (PWM)
const uint8_t _ENB = 3;  // Right Motor Speed (PWM) - MOVED!

const uint8_t ENCODER_LEFT_PIN  = 2; 
const uint8_t ENCODER_RIGHT_PIN = A5; // MOVED!


// --- Line Sensors ---
const int sensorLeft = A3;  // Custom Veroboard sensor
const int sensorRight = A4; // Commercial KY-033 sensor
int svl = 0; 
int svr = 0;

// --- Encoder Disc Specifications ---
const uint8_t SLOTS_PER_REV = 20;
const float WHEEL_CIRCUMFERENCE_CM = 20.42f; 

// --- Volatile pulse counters ---
volatile unsigned long leftPulseCount  = 0;
volatile unsigned long rightPulseCount = 0;

void isrLeftWheel() { leftPulseCount++; }
void isrRightWheel() { rightPulseCount++; }

unsigned long lastSampleTime = 0;
float totalDistanceCm = 0.0;

// --- State Machine Variables ---
bool isMoving = false;
unsigned long moveStartTime = 0;

// --- Motor Control Functions ---
void stopMotors() {
  digitalWrite(IN1, LOW); 
  digitalWrite(IN2, LOW); 
  digitalWrite(IN3, LOW); 
  digitalWrite(IN4, LOW);
  analogWrite(_ENA, 0);  
  analogWrite(_ENB, 0); 
}

void driveForward() {
  analogWrite(_ENA, 95);  
  analogWrite(_ENB, 95);  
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
  // Stop Left Motor, Drive Right Motor Forward
  analogWrite(_ENA, 105);  
  analogWrite(_ENB, 145); 

  // forward
  digitalWrite(IN1, LOW); 
  digitalWrite(IN2, HIGH);  
  
  //backward
  digitalWrite(IN3, HIGH); 
  digitalWrite(IN4, LOW); 
  delay(220);
  digitalWrite(IN3, LOW); 
  digitalWrite(IN4, LOW); 
}

void turnRight() {
  // Drive Left Motor Forward, Stop Right Motor
  analogWrite(_ENA, 145);  
  analogWrite(_ENB, 105); 

  //backward
  digitalWrite(IN1, HIGH); 
  digitalWrite(IN2, LOW);  
  delay(220);
  digitalWrite(IN1, LOW); 
  digitalWrite(IN2, LOW);  

  // forward
  digitalWrite(IN3, LOW); 
  digitalWrite(IN4, HIGH); 
}

void setup() {
  Serial.begin(115200);
  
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
  pinMode(ENCODER_RIGHT_PIN, INPUT_PULLUP);
  attachInterrupt(digitalPinToInterrupt(ENCODER_LEFT_PIN), isrLeftWheel, RISING);
  attachInterrupt(digitalPinToInterrupt(ENCODER_RIGHT_PIN), isrRightWheel, RISING);

  lcd.clear();
  lcd.setCursor(0, 0);
  lcd.print("Press SELECT to");
  lcd.setCursor(0, 1);
  lcd.print("start tracking");

}

void loop() {
  unsigned long currentTime = millis();
  
  // ==========================================
  // STATE 1: WAITING FOR SELECT BUTTON
  // ==========================================
  if (!isMoving) {
    int btnValue = analogRead(A0);
    
    // SELECT button pressed to START
    if (btnValue >= 600 && btnValue < 800) {
      isMoving = true;
      moveStartTime = currentTime;
      lastSampleTime = currentTime;
      
      // Reset distance and counters
      totalDistanceCm = 0.0;
      noInterrupts();
      leftPulseCount = 0;
      rightPulseCount = 0;
      interrupts();

      lcd.clear();
      lcd.setCursor(0, 0);
      lcd.print("Tracking...");
      
      // Start moving
      driveForward(); 
    }
  } 
  
  // ==========================================
  // STATE 2: LINE FOLLOWING AND DISTANCE TRACKING
  // ==========================================
 else {
    
    // --- 1. Line Following Logic ---
    svl = digitalRead(sensorLeft);
    svr = digitalRead(sensorRight);

    if (svl == LOW && svr == HIGH) {
      Serial.println("  --> RIGHT");
      turnLeft();
    }
    else if (svl == LOW && svr == LOW) {
       Serial.println("  --> STRAIGHT");
       driveForward();
    }
    else if (svl == HIGH && svr == LOW) {
      Serial.println("  --> LEFT");
      turnRight();
    }
    
    // *** THE FINISH LINE AUTO-STOP TRIGGER ***
    else if (svl == HIGH && svr == HIGH) {
      Serial.println("  --> FINISH LINE DETECTED");
      isMoving = false; // Instantly stops the robot's state machine
      stopMotors();
      
      // Calculate total time in seconds
      float totalTimeSec = (currentTime - moveStartTime) / 1000.0f;

      // Display Final Results on LCD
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

    // --- 2. Calculate Distance Every 1 Second ---
    // (This only runs if the robot hasn't hit the finish line yet)
    if (isMoving && (currentTime - lastSampleTime >= 1000)) {
      lastSampleTime = currentTime;

      noInterrupts();
      unsigned long currentLeftPulses  = leftPulseCount;
      unsigned long currentRightPulses = rightPulseCount;
      leftPulseCount  = 0;
      rightPulseCount = 0;
      interrupts();

      float avgPulses = (currentLeftPulses + currentRightPulses) / 2.0f;
      avgPulses*=0.715;
      float distanceThisSecond = (avgPulses / SLOTS_PER_REV) * WHEEL_CIRCUMFERENCE_CM;
      
      totalDistanceCm += distanceThisSecond;
// Update Screen with Live Distance (Row 2)
      lcd.setCursor(0, 1);
      lcd.print("Dist: ");
      lcd.print(totalDistanceCm, 1);
      lcd.print(" cm  ");
    } // <-- 1. Closes the distance calculation 'if' statement
  } // <-- 2. Closes the 'else' line-following state
} // <-- 3. Closes the main void loop()