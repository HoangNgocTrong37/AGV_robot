/*
 * AGV Differential Drive - Arduino Nano Hardware Pin Check Firmware
 * Verified actual hardware wiring on robot:
 *   - Encoder Left : A -> D2 (INT0), B -> D4  (inverted in software so FWD = +)
 *   - Encoder Right: A -> D3 (INT1), B -> D11 (FWD = +)
 *   - L298N Left   : Channel B -> ENB=D5 (PWM), IN4=D6 (FWD), IN3=D7 (REV)
 *   - L298N Right  : Channel A -> ENA=D10 (PWM), IN2=D8 (FWD), IN1=D9 (REV)
 *   - INA219 (I2C) : SDA -> A4, SCL -> A5 (0x40)
 *
 * Safety:
 *   - Motors are forced OFF on boot and reset.
 *   - Any motor command auto-stops after timeout (default 1500 ms, max 5000 ms).
 *   - I2C Wire timeout enabled so faulty/unplugged SDA/SCL will not freeze MCU.
 */

#include <Arduino.h>
#include <Wire.h>

// --- Pin definitions (verified against physical robot) ---
static const uint8_t PIN_ENC_L_A = 2;   // INT0
static const uint8_t PIN_ENC_L_B = 4;
static const uint8_t PIN_ENC_R_A = 3;   // INT1
static const uint8_t PIN_ENC_R_B = 11;

// Left motor is wired to L298N Channel B (ENB=D5, IN3=D7, IN4=D6)
static const uint8_t PIN_MOTOR_L_EN  = 5;  // ENB (PWM)
static const uint8_t PIN_MOTOR_L_FWD = 6;  // IN4 = HIGH, IN3 = LOW -> Forward
static const uint8_t PIN_MOTOR_L_REV = 7;  // IN3

// Right motor is wired to L298N Channel A (ENA=D10, IN1=D9, IN2=D8)
static const uint8_t PIN_MOTOR_R_EN  = 10; // ENA (PWM)
static const uint8_t PIN_MOTOR_R_FWD = 8;  // IN2 = HIGH, IN1 = LOW -> Forward
static const uint8_t PIN_MOTOR_R_REV = 9;  // IN1

// --- INA219 registers ---
static const uint8_t INA219_REG_CONFIG = 0x00;
static const uint8_t INA219_REG_SHUNT  = 0x01;
static const uint8_t INA219_REG_BUS    = 0x02;
static const float   INA219_SHUNT_OHMS = 0.1f; // Standard R100 module shunt

// --- Encoder state (volatile for ISR) ---
volatile long g_encL = 0;
volatile long g_encR = 0;
volatile unsigned long g_rawL = 0;
volatile unsigned long g_rawR = 0;

// --- Motor state ---
int g_pwmL = 0;
int g_pwmR = 0;
unsigned long g_motorStopAt = 0;

// --- INA219 state ---
uint8_t g_inaAddr = 0;
bool g_inaFound = false;
float g_busV = 0.0f;
float g_shuntmV = 0.0f;
float g_currmA = 0.0f;

// --- Telemetry & serial buffer ---
bool g_streamOn = true;
unsigned long g_lastStatMs = 0;
unsigned long g_lastInaMs = 0;
char g_cmdBuf[48];
uint8_t g_cmdLen = 0;

// --- Encoder ISRs (RISING on Channel A, read Channel B; FWD = + on both) ---
void isrEncL() {
  g_rawL++;
  if (digitalRead(PIN_ENC_L_B) == LOW) {
    g_encL--;
  } else {
    g_encL++;
  }
}

void isrEncR() {
  g_rawR++;
  if (digitalRead(PIN_ENC_R_B) == LOW) {
    g_encR++;
  } else {
    g_encR--;
  }
}

// --- Motor control ---
void applyMotorChannel(uint8_t pinInA, uint8_t pinInB, uint8_t pinEn, int pwm) {
  if (pwm > 255) pwm = 255;
  if (pwm < -255) pwm = -255;

  if (pwm > 0) {
    digitalWrite(pinInA, HIGH);
    digitalWrite(pinInB, LOW);
    analogWrite(pinEn, pwm);
  } else if (pwm < 0) {
    digitalWrite(pinInA, LOW);
    digitalWrite(pinInB, HIGH);
    analogWrite(pinEn, -pwm);
  } else {
    digitalWrite(pinInA, LOW);
    digitalWrite(pinInB, LOW);
    analogWrite(pinEn, 0);
  }
}

void stopMotors() {
  g_pwmL = 0;
  g_pwmR = 0;
  g_motorStopAt = 0;
  applyMotorChannel(PIN_MOTOR_L_FWD, PIN_MOTOR_L_REV, PIN_MOTOR_L_EN, 0);
  applyMotorChannel(PIN_MOTOR_R_FWD, PIN_MOTOR_R_REV, PIN_MOTOR_R_EN, 0);
}

void setMotors(int pwmL, int pwmR, unsigned long durationMs) {
  if (pwmL > 255) pwmL = 255;
  if (pwmL < -255) pwmL = -255;
  if (pwmR > 255) pwmR = 255;
  if (pwmR < -255) pwmR = -255;
  if (durationMs < 100) durationMs = 100;
  if (durationMs > 5000) durationMs = 5000;

  g_pwmL = pwmL;
  g_pwmR = pwmR;
  applyMotorChannel(PIN_MOTOR_L_FWD, PIN_MOTOR_L_REV, PIN_MOTOR_L_EN, g_pwmL);
  applyMotorChannel(PIN_MOTOR_R_FWD, PIN_MOTOR_R_REV, PIN_MOTOR_R_EN, g_pwmR);

  if (g_pwmL != 0 || g_pwmR != 0) {
    g_motorStopAt = millis() + durationMs;
  } else {
    g_motorStopAt = 0;
  }
}

// --- INA219 helpers ---
bool i2cWrite16(uint8_t addr, uint8_t reg, uint16_t val) {
  Wire.beginTransmission(addr);
  Wire.write(reg);
  Wire.write((uint8_t)(val >> 8));
  Wire.write((uint8_t)(val & 0xFF));
  return (Wire.endTransmission() == 0);
}

bool i2cRead16(uint8_t addr, uint8_t reg, uint16_t &val) {
  Wire.beginTransmission(addr);
  Wire.write(reg);
  if (Wire.endTransmission(false) != 0) {
    return false;
  }
  uint8_t n = Wire.requestFrom(addr, (uint8_t)2);
  if (n != 2) {
    return false;
  }
  uint8_t hi = Wire.read();
  uint8_t lo = Wire.read();
  val = ((uint16_t)hi << 8) | lo;
  return true;
}

bool initINA219(uint8_t addr) {
  // 32V bus range, +/-320mV shunt gain (/8), 12-bit ADC, continuous shunt & bus
  const uint16_t cfg = 0x399F;
  return i2cWrite16(addr, INA219_REG_CONFIG, cfg);
}

void scanI2C() {
  Serial.println(F("I2C_SCAN start..."));
  g_inaFound = false;
  g_inaAddr = 0;
  uint8_t foundCount = 0;

  for (uint8_t addr = 0x08; addr <= 0x77; addr++) {
    Wire.beginTransmission(addr);
    uint8_t err = Wire.endTransmission();
    if (Wire.getWireTimeoutFlag()) {
      Wire.clearWireTimeoutFlag();
      Serial.println(F("I2C_ERROR timeout (check SDA=A4, SCL=A5, VCC/GND)"));
      return;
    }
    if (err == 0) {
      foundCount++;
      Serial.print(F("I2C_DEV addr=0x"));
      if (addr < 16) Serial.print('0');
      Serial.print(addr, HEX);
      if (addr >= 0x40 && addr <= 0x4F) {
        Serial.print(F(" (INA219 candidate)"));
        if (!g_inaFound) {
          g_inaAddr = addr;
          g_inaFound = initINA219(addr);
        }
      }
      Serial.println();
    }
  }

  if (foundCount == 0) {
    Serial.println(F("I2C_SCAN none found"));
  } else {
    Serial.print(F("I2C_SCAN total="));
    Serial.print(foundCount);
    Serial.print(F(" INA219="));
    if (g_inaFound) {
      Serial.print(F("OK@0x"));
      Serial.println(g_inaAddr, HEX);
    } else {
      Serial.println(F("NOT_FOUND"));
    }
  }
}

void updateINA219() {
  if (!g_inaFound) return;
  uint16_t rawBus = 0;
  uint16_t rawShunt = 0;
  if (!i2cRead16(g_inaAddr, INA219_REG_BUS, rawBus) ||
      !i2cRead16(g_inaAddr, INA219_REG_SHUNT, rawShunt)) {
    if (Wire.getWireTimeoutFlag()) {
      Wire.clearWireTimeoutFlag();
    }
    g_inaFound = false;
    return;
  }
  // Bus voltage: bits [15:3], LSB = 4 mV
  g_busV = (float)(rawBus >> 3) * 0.004f;
  // Shunt voltage: signed 16-bit, LSB = 10 uV = 0.01 mV
  int16_t signedShunt = (int16_t)rawShunt;
  g_shuntmV = (float)signedShunt * 0.01f;
  // Current (mA) = shunt_mV / R_shunt(ohm)
  g_currmA = g_shuntmV / INA219_SHUNT_OHMS;
}

void printStatus() {
  long encL, encR;
  unsigned long rawL, rawR;
  noInterrupts();
  encL = g_encL;
  encR = g_encR;
  rawL = g_rawL;
  rawR = g_rawR;
  interrupts();

  uint8_t la = digitalRead(PIN_ENC_L_A);
  uint8_t lb = digitalRead(PIN_ENC_L_B);
  uint8_t ra = digitalRead(PIN_ENC_R_A);
  uint8_t rb = digitalRead(PIN_ENC_R_B);

  Serial.print(F("STAT encL="));
  Serial.print(encL);
  Serial.print(F(" rawL="));
  Serial.print(rawL);
  Serial.print(F(" abL="));
  Serial.print(la);
  Serial.print(lb);

  Serial.print(F(" | encR="));
  Serial.print(encR);
  Serial.print(F(" rawR="));
  Serial.print(rawR);
  Serial.print(F(" abR="));
  Serial.print(ra);
  Serial.print(rb);

  Serial.print(F(" | ina="));
  if (g_inaFound) {
    Serial.print(F("OK V="));
    Serial.print(g_busV, 2);
    Serial.print(F("V sh="));
    Serial.print(g_shuntmV, 2);
    Serial.print(F("mV I="));
    Serial.print(g_currmA, 1);
    Serial.print(F("mA"));
  } else {
    Serial.print(F("NO"));
  }

  Serial.print(F(" | pwmL="));
  Serial.print(g_pwmL);
  Serial.print(F(" pwmR="));
  Serial.println(g_pwmR);
}

void printHelp() {
  Serial.println(F("=== AGV NANO HW PIN CHECK (VERIFIED MAP) ==="));
  Serial.println(F("Pins: EncL(A=D2,B=D4,inv) EncR(A=D3,B=D11)"));
  Serial.println(F("      MotorL(ENB=D5,IN4=D6,IN3=D7) MotorR(ENA=D10,IN2=D8,IN1=D9)"));
  Serial.println(F("      INA219(SDA=A4,SCL=A5)"));
  Serial.println(F("Cmds: h=help, ?=status, t=toggle stream, z=zero enc, i=scan I2C"));
  Serial.println(F("      s=STOP, m <pwmL> <pwmR> [ms]  (e.g. m 120 120 1500)"));
}

void handleCommand(char *line) {
  while (*line == ' ' || *line == '\t') line++;
  if (*line == '\0') return;

  char c = line[0];
  if (c == 'h' || c == 'H') {
    printHelp();
  } else if (c == '?') {
    updateINA219();
    printStatus();
  } else if (c == 't' || c == 'T') {
    g_streamOn = !g_streamOn;
    Serial.print(F("STREAM="));
    Serial.println(g_streamOn ? F("ON") : F("OFF"));
  } else if (c == 'z' || c == 'Z') {
    noInterrupts();
    g_encL = 0;
    g_encR = 0;
    g_rawL = 0;
    g_rawR = 0;
    interrupts();
    Serial.println(F("ENC_ZEROED"));
  } else if (c == 'i' || c == 'I') {
    scanI2C();
    updateINA219();
    printStatus();
  } else if (c == 's' || c == 'S') {
    stopMotors();
    Serial.println(F("MOTOR_STOPPED"));
  } else if (c == 'm' || c == 'M') {
    int pL = 0, pR = 0;
    long dur = 1500;
    int parsed = sscanf(line + 1, "%d %d %ld", &pL, &pR, &dur);
    if (parsed >= 2) {
      setMotors(pL, pR, (unsigned long)dur);
      Serial.print(F("MOTOR_SET pwmL="));
      Serial.print(g_pwmL);
      Serial.print(F(" pwmR="));
      Serial.print(g_pwmR);
      Serial.print(F(" dur_ms="));
      Serial.println(dur);
    } else {
      Serial.println(F("ERR usage: m <pwmL> <pwmR> [ms]"));
    }
  } else {
    Serial.print(F("ERR unknown cmd: "));
    Serial.println(line);
  }
}

void setup() {
  // Force motors OFF immediately
  pinMode(PIN_MOTOR_L_EN, OUTPUT);
  pinMode(PIN_MOTOR_L_FWD, OUTPUT);
  pinMode(PIN_MOTOR_L_REV, OUTPUT);
  pinMode(PIN_MOTOR_R_EN, OUTPUT);
  pinMode(PIN_MOTOR_R_FWD, OUTPUT);
  pinMode(PIN_MOTOR_R_REV, OUTPUT);
  stopMotors();

  // Encoders with internal pull-up
  pinMode(PIN_ENC_L_A, INPUT_PULLUP);
  pinMode(PIN_ENC_L_B, INPUT_PULLUP);
  pinMode(PIN_ENC_R_A, INPUT_PULLUP);
  pinMode(PIN_ENC_R_B, INPUT_PULLUP);

  attachInterrupt(digitalPinToInterrupt(PIN_ENC_L_A), isrEncL, RISING);
  attachInterrupt(digitalPinToInterrupt(PIN_ENC_R_A), isrEncR, RISING);

  Serial.begin(115200);
  delay(100);
  printHelp();

  // I2C with timeout protection
  Wire.begin();
  Wire.setWireTimeout(25000, true);
  scanI2C();
  updateINA219();
  printStatus();
}

void loop() {
  unsigned long now = millis();

  // Safety auto-stop for motor test
  if (g_motorStopAt != 0 && (long)(now - g_motorStopAt) >= 0) {
    stopMotors();
    Serial.println(F("MOTOR_AUTO_STOP"));
  }

  // Serial command parser (non-blocking)
  while (Serial.available() > 0) {
    char ch = (char)Serial.read();
    if (ch == '\r' || ch == '\n') {
      if (g_cmdLen > 0) {
        g_cmdBuf[g_cmdLen] = '\0';
        handleCommand(g_cmdBuf);
        g_cmdLen = 0;
      }
    } else if (g_cmdLen < sizeof(g_cmdBuf) - 1) {
      g_cmdBuf[g_cmdLen++] = ch;
    }
  }

  // Update INA219 at 5Hz
  if (now - g_lastInaMs >= 200) {
    g_lastInaMs = now;
    updateINA219();
  }

  // Stream status at 4Hz
  if (g_streamOn && (now - g_lastStatMs >= 250)) {
    g_lastStatMs = now;
    printStatus();
  }
}
