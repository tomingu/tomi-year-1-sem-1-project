#include <Arduino.h>
#include <LiquidCrystal.h>
#include <SoftwareSerial.h>

// --- LCD Keypad Shield pin mapping ---
LiquidCrystal lcd(8, 9, 4, 5, 6, 7);

// --- Motor direction & speed pins (UNCHANGED) ---
const uint8_t IN1  = A1;
const uint8_t IN2  = A2;
const uint8_t IN3  = 12;
const uint8_t IN4  = 13;
const uint8_t _ENA = 11;
const uint8_t _ENB = 3;

// --- HC-05 Bluetooth Pins ---
const uint8_t BT_RX_PIN = A4; // Connect directly to HC-05 TXD -- black wire
const uint8_t BT_TX_PIN = A5; // Connect to HC-05 RXD via 1k/2k divider -- white wire
SoftwareSerial btSerial(BT_RX_PIN, BT_TX_PIN);

// --- Optical Encoder ---
const uint8_t ENCODER_LEFT_PIN = 2;
const uint8_t SLOTS_PER_REV = 20;
const float WHEEL_CIRCUMFERENCE_CM = 20.42f;
const float DIST_CAL_FACTOR = 0.515f;
volatile unsigned long leftPulseCount = 0;
void isrLeftWheel() { leftPulseCount++; }

int btSpeed = 135;
long btBaud = 9600;
float totalDistanceCm = 0.0f;
unsigned long lastSampleTime = 0;
unsigned long lastHeartbeatTime = 0;
unsigned long btByteCount = 0;
String statusLabel = "STOP ";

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

void btForward(int spd) {
  analogWrite(_ENA, spd);
  analogWrite(_ENB, spd);
  digitalWrite(IN1, LOW);
  digitalWrite(IN2, HIGH);
  digitalWrite(IN3, LOW);
  digitalWrite(IN4, HIGH);
}

void btBackward(int spd) {
  analogWrite(_ENA, spd);
  analogWrite(_ENB, spd);
  digitalWrite(IN1, HIGH);
  digitalWrite(IN2, LOW);
  digitalWrite(IN3, HIGH);
  digitalWrite(IN4, LOW);
}

void btLeft(int spd) {
  analogWrite(_ENA, spd);
  analogWrite(_ENB, spd);
  digitalWrite(IN1, HIGH);
  digitalWrite(IN2, LOW);
  digitalWrite(IN3, LOW);
  digitalWrite(IN4, HIGH);
}

void btRight(int spd) {
  analogWrite(_ENA, spd);
  analogWrite(_ENB, spd);
  digitalWrite(IN1, LOW);
  digitalWrite(IN2, HIGH);
  digitalWrite(IN3, HIGH);
  digitalWrite(IN4, LOW);
}

void btForwardLeft(int spd) {
  analogWrite(_ENA, spd / 3);
  analogWrite(_ENB, spd);
  digitalWrite(IN1, LOW);
  digitalWrite(IN2, HIGH);
  digitalWrite(IN3, LOW);
  digitalWrite(IN4, HIGH);
}

void btForwardRight(int spd) {
  analogWrite(_ENA, spd);
  analogWrite(_ENB, spd / 3);
  digitalWrite(IN1, LOW);
  digitalWrite(IN2, HIGH);
  digitalWrite(IN3, LOW);
  digitalWrite(IN4, HIGH);
}

void btBackLeft(int spd) {
  analogWrite(_ENA, spd / 3);
  analogWrite(_ENB, spd);
  digitalWrite(IN1, HIGH);
  digitalWrite(IN2, LOW);
  digitalWrite(IN3, HIGH);
  digitalWrite(IN4, LOW);
}

void btBackRight(int spd) {
  analogWrite(_ENA, spd);
  analogWrite(_ENB, spd / 3);
  digitalWrite(IN1, HIGH);
  digitalWrite(IN2, LOW);
  digitalWrite(IN3, HIGH);
  digitalWrite(IN4, LOW);
}

void refreshLcd() {
  lcd.setCursor(0, 0);
  lcd.print("BT:");
  lcd.print(statusLabel);
  lcd.print(" S:");
  lcd.print(btSpeed);
  lcd.print(" ");

  lcd.setCursor(0, 1);
  lcd.print("Dist:");
  lcd.print(totalDistanceCm, 1);
  lcd.print(" cm   ");
}

// =========================================================
// --- COMMAND PROCESSOR WITH FULL SERIAL DIAGNOSTICS ---
// =========================================================
void handleCommand(uint8_t rawByte, const char* source) {
  // Print exact raw byte so we can spot unmapped keys or baud mismatch
  Serial.print("[");
  Serial.print(source);
  Serial.print("] Char: ");
  if (rawByte >= 32 && rawByte <= 126) {
    Serial.print("'");
    Serial.print((char)rawByte);
    Serial.print("'");
  } else {
    Serial.print("<non-printable>");
  }
  Serial.print(" | DEC: ");
  Serial.print(rawByte);
  Serial.print(" | HEX: 0x");
  if (rawByte < 16) Serial.print("0");
  Serial.print(rawByte, HEX);

  // Flag garbled data (typical sign of wrong HC-05 baud rate or missing GND)
  if (rawByte > 127) {
    Serial.println("  --> [ERROR] Garbled byte! Send 'Z' in Serial Monitor to test 38400 baud, or check GND.");
    return;
  }

  // Ignore line endings silently
  if (rawByte == '\r' || rawByte == '\n') {
    Serial.println("  --> (line ending ignored)");
    return;
  }

  char cmd = (char)rawByte;
  switch (cmd) {
    case 'F': case 'f':
      btForward(btSpeed);
      statusLabel = "FWD  ";
      Serial.print("  --> [OK] FORWARD at PWM=");
      Serial.println(btSpeed);
      break;
    case 'B': case 'b':
      btBackward(btSpeed);
      statusLabel = "BACK ";
      Serial.print("  --> [OK] BACKWARD at PWM=");
      Serial.println(btSpeed);
      break;
    case 'L': case 'l':
      btRight(btSpeed);
      statusLabel = "RIGHT ";
      Serial.print("  --> [OK] LEFT at PWM=");
      Serial.println(btSpeed);
      break;
    case 'R': case 'r':
      btLeft(btSpeed);
      statusLabel = "LEFT";
      Serial.print("  --> [OK] RIGHT at PWM=");
      Serial.println(btSpeed);
      break;
    case 'G': case 'g':
      btForwardLeft(btSpeed);
      statusLabel = "FWD-L";
      Serial.println("  --> [OK] FWD-LEFT");
      break;
    case 'I': case 'i':
      btForwardRight(btSpeed);
      statusLabel = "FWD-R";
      Serial.println("  --> [OK] FWD-RIGHT");
      break;
    case 'H': case 'h':
      btBackLeft(btSpeed);
      statusLabel = "BCK-L";
      Serial.println("  --> [OK] BACK-LEFT");
      break;
    case 'J': case 'j':
      btBackRight(btSpeed);
      statusLabel = "BCK-R";
      Serial.println("  --> [OK] BACK-RIGHT");
      break;
    case 'S': case 's': case '0':
      stopMotors();
      statusLabel = "STOP ";
      Serial.println("  --> [OK] STOP MOTORS");
      break;

    case '1': btSpeed = 80;  Serial.println("  --> [SPEED] 80");  break;
    case '2': btSpeed = 100; Serial.println("  --> [SPEED] 100"); break;
    case '3': btSpeed = 120; Serial.println("  --> [SPEED] 120"); break;
    case '4': btSpeed = 140; Serial.println("  --> [SPEED] 140"); break;
    case '5': btSpeed = 160; Serial.println("  --> [SPEED] 160"); break;
    case '6': btSpeed = 180; Serial.println("  --> [SPEED] 180"); break;
    case '7': btSpeed = 200; Serial.println("  --> [SPEED] 200"); break;
    case '8': btSpeed = 220; Serial.println("  --> [SPEED] 220"); break;
    case '9': btSpeed = 240; Serial.println("  --> [SPEED] 240"); break;
    case 'q': btSpeed = 255; Serial.println("  --> [SPEED] 255 (MAX)"); break;
    case '+': btSpeed = constrain(btSpeed + 20, 75, 255); Serial.print("  --> [SPEED] "); Serial.println(btSpeed); break;
    case '-': btSpeed = constrain(btSpeed - 20, 75, 255); Serial.print("  --> [SPEED] "); Serial.println(btSpeed); break;

    default:
      Serial.println("  --> [ERROR] UNMAPPED KEY! App is sending a character not handled by switch().");
      return;
  }
  refreshLcd();
}

void setup() {
  Serial.begin(115200);
  btSerial.begin(btBaud);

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

  pinMode(ENCODER_LEFT_PIN, INPUT_PULLUP);
  attachInterrupt(digitalPinToInterrupt(ENCODER_LEFT_PIN), isrLeftWheel, RISING);

  lcd.clear();
  lcd.setCursor(0, 0);
  lcd.print("BT Diag Ready");
  lcd.setCursor(0, 1);
  lcd.print("Open Serial Mon");

  Serial.println("=========================================");
  Serial.println("   HC-05 BLUETOOTH DIAGNOSTIC STARTED    ");
  Serial.println("=========================================");
  Serial.println("Listening on A4 (RX <- HC05 TXD), A5 (TX -> divider -> HC05 RXD)");
  Serial.print("Current BT Baud: ");
  Serial.println(btBaud);
  Serial.println("Tip 1: Type F / B / L / R / S here to test motors directly.");
  Serial.println("Tip 2: Type Z here to switch BT baud between 9600 and 38400.");
  Serial.println("-----------------------------------------");
}

void loop() {
  unsigned long currentTime = millis();

  // 1. Check incoming Bluetooth bytes from HC-05 (Pin A4)
  while (btSerial.available() > 0) {
    uint8_t rawByte = btSerial.read();
    btByteCount++;
    lastHeartbeatTime = currentTime;
    handleCommand(rawByte, "BT");
  }

  // 2. Check USB Serial Monitor input (Motor test or Baud toggle)
  while (Serial.available() > 0) {
    uint8_t pcByte = Serial.read();
    if (pcByte == 'Z' || pcByte == 'z') {
      btSerial.end();
      btBaud = (btBaud == 9600) ? 38400 : 9600;
      btSerial.begin(btBaud);
      Serial.print("[CONFIG] Switched BT Baud to: ");
      Serial.println(btBaud);
    } else if (pcByte != '\r' && pcByte != '\n') {
      handleCommand(pcByte, "USB-TEST");
    }
  }

  // 3. Every 3 seconds of silence, report A4 idle voltage state
  if (currentTime - lastHeartbeatTime >= 3000) {
    lastHeartbeatTime = currentTime;
    int rxState = digitalRead(BT_RX_PIN); // Idle UART TX from HC-05 MUST be HIGH (1)
    Serial.print("[WAIT] Total BT bytes: ");
    Serial.print(btByteCount);
    Serial.print(" | BT Baud: ");
    Serial.print(btBaud);
    Serial.print(" | A4(RX) idle state: ");
    Serial.print(rxState == HIGH ? "HIGH (OK - HC-05 connected)" : "LOW (FAULT - Check A4/TXD wire or HC-05 power!)");
    Serial.println();
  }

  // 4. Update distance readout every 500 ms
  if (currentTime - lastSampleTime >= 500) {
    lastSampleTime = currentTime;
    noInterrupts();
    unsigned long pulses = leftPulseCount;
    leftPulseCount = 0;
    interrupts();

    float avgPulses = (pulses / 2.0f) * DIST_CAL_FACTOR;
    totalDistanceCm += (avgPulses / SLOTS_PER_REV) * WHEEL_CIRCUMFERENCE_CM;
    refreshLcd();
  }
}