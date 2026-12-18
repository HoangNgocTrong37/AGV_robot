/*
 * AGV Differential Drive - Arduino Nano 50Hz PID + INA219 + Watchdog Firmware
 *
 * Verified physical pinout:
 *   - Encoder Left : A -> D2 (INT0), B -> D4  (inverted in ISR so FWD = +)
 *   - Encoder Right: A -> D3 (INT1), B -> D11 (FWD = +)
 *   - L298N Left   : Channel B -> ENB=D5 (PWM), IN4=D6 (FWD), IN3=D7 (REV)
 *   - L298N Right  : Channel A -> ENA=D10 (PWM), IN2=D8 (FWD), IN1=D9 (REV)
 *   - INA219 (I2C) : SDA -> A4, SCL -> A5 (0x40, R_shunt = 0.1 ohm)
 *
 * Architecture (non-blocking, zero delay() in loop()):
 *   - Block 1: Hardware external interrupt encoder counting + atomic 4-byte reads
 *   - Block 2: Fixed 50Hz (20ms) closed-loop PID + per-wheel linear feedforward
 *   - Block 3: Anti-windup, zero-command deadband stop, 500ms serial watchdog
 *   - Block 4: 5Hz INA219 bus voltage & current + 20Hz telemetry over 115200 baud
 *
 * Serial protocol (115200 baud, LF-terminated):
 *   RX:
 *     V <left_tps> <right_tps>       Set wheel targets in ticks/s (feeds watchdog)
 *     S                              Immediate stop
 *     Z                              Zero cumulative encoder ticks
 *     P <kp> <ki> <kd>               Set PID gains at runtime
 *     F <ff0L> <kffL> <ff0R> <kffR>  Set feedforward params at runtime
 *     W <timeout_ms>                 Set watchdog timeout (100..2000 ms)
 *     ?                              Emit telemetry line immediately
 *     H                              Print firmware info & parameters
 *   TX (20Hz):
 *     T,<ms>,<encL>,<encR>,<busV>,<curr_mA>,<measL>,<measR>,<tgtL>,<tgtR>,<pwmL>,<pwmR>,<wd>
 */

#include <Arduino.h>
#include <Wire.h>
#include <stdlib.h>

struct WheelController;

// --- Pin definitions (verified on physical robot) ---
static const uint8_t PIN_ENC_L_A = 2;   // INT0
static const uint8_t PIN_ENC_L_B = 4;
static const uint8_t PIN_ENC_R_A = 3;   // INT1
static const uint8_t PIN_ENC_R_B = 11;

// Left motor -> L298N Channel B
static const uint8_t PIN_MOTOR_L_EN  = 5;  // ENB (PWM ~976Hz)
static const uint8_t PIN_MOTOR_L_FWD = 6;  // IN4
static const uint8_t PIN_MOTOR_L_REV = 7;  // IN3

// Right motor -> L298N Channel A
static const uint8_t PIN_MOTOR_R_EN  = 10; // ENA (PWM ~490Hz)
static const uint8_t PIN_MOTOR_R_FWD = 8;  // IN2
static const uint8_t PIN_MOTOR_R_REV = 9;  // IN1

// --- Timing constants ---
static const unsigned long PID_PERIOD_MS  = 20;   // 50 Hz
static const float         PID_DT_S       = 0.02f;
static const unsigned long TELEM_PERIOD_MS = 50;  // 20 Hz
static const unsigned long INA_PERIOD_MS   = 200; // 5 Hz

static const float MAX_TARGET_TPS = 1000.0f; // Safe ceiling below ~1080 ticks/s max
static const float ZERO_DEADBAND_TPS = 2.0f;
static const float VEL_EMA_ALPHA = 0.45f;    // Smooths 50Hz quantization (50 tps/tick)

// --- INA219 constants ---
static const uint8_t INA219_ADDR       = 0x40;
static const uint8_t INA219_REG_CONFIG = 0x00;
static const uint8_t INA219_REG_SHUNT  = 0x01;
static const uint8_t INA219_REG_BUS    = 0x02;
static const float   INA219_SHUNT_OHMS = 0.1f;

// --- Block 1: Encoder ISR state ---
volatile long g_encL = 0;
volatile long g_encR = 0;

void isrEncL() {
  if (digitalRead(PIN_ENC_L_B) == LOW) {
    g_encL--;
  } else {
    g_encL++;
  }
}

void isrEncR() {
  if (digitalRead(PIN_ENC_R_B) == LOW) {
    g_encR++;
  } else {
    g_encR--;
  }
}

// --- Block 2 & 3: PID + Feedforward + Watchdog state ---
struct WheelController {
  float targetTps;
  float measTps;
  float prevMeasTps;
  float integral;
  float ff0;    // Base PWM offset to overcome static friction
  float kff;    // PWM per (tick/s)
  int   pwmOut;
  long  prevEnc;
};

// Initial FF parameters fitted from measured PWM-vs-speed sweep:
//   Left  (D5):  80->331, 120->564, 160->738, 200->867 => PWM ~ 20 + 0.195 * tps
//   Right (D10): 80->647, 120->902, 160->1031          => PWM ~ 25 + 0.105 * tps
WheelController g_wheelL = {0, 0, 0, 0, 20.0f, 0.195f, 0, 0};
WheelController g_wheelR = {0, 0, 0, 0, 25.0f, 0.105f, 0, 0};

float g_kp = 0.10f;
float g_ki = 0.90f;
float g_kd = 0.002f;

unsigned long g_watchdogMs = 500;
unsigned long g_lastCmdMs = 0;
bool g_watchdogTripped = false;
bool g_cmdActive = false;

// --- Block 4: INA219 state ---
bool g_inaOk = false;
float g_busV = 0.0f;
float g_currMa = 0.0f;

// --- Schedulers & serial RX buffer ---
unsigned long g_lastPidMs = 0;
unsigned long g_lastTelemMs = 0;
unsigned long g_lastInaMs = 0;
char g_rxBuf[64];
uint8_t g_rxLen = 0;

// --- Motor hardware output ---
void driveChannel(uint8_t pinFwd, uint8_t pinRev, uint8_t pinEn, int pwm) {
  if (pwm > 255) pwm = 255;
  if (pwm < -255) pwm = -255;

  if (pwm > 0) {
    digitalWrite(pinFwd, HIGH);
    digitalWrite(pinRev, LOW);
    analogWrite(pinEn, pwm);
  } else if (pwm < 0) {
    digitalWrite(pinFwd, LOW);
    digitalWrite(pinRev, HIGH);
    analogWrite(pinEn, -pwm);
  } else {
    digitalWrite(pinFwd, LOW);
    digitalWrite(pinRev, LOW);
    analogWrite(pinEn, 0);
  }
}

void hardStopAll() {
  g_wheelL.targetTps = 0.0f;
  g_wheelL.integral = 0.0f;
  g_wheelL.pwmOut = 0;

  g_wheelR.targetTps = 0.0f;
  g_wheelR.integral = 0.0f;
  g_wheelR.pwmOut = 0;

  g_cmdActive = false;
  driveChannel(PIN_MOTOR_L_FWD, PIN_MOTOR_L_REV, PIN_MOTOR_L_EN, 0);
  driveChannel(PIN_MOTOR_R_FWD, PIN_MOTOR_R_REV, PIN_MOTOR_R_EN, 0);
}

// --- PID step for one wheel ---
void updateWheelPid(struct WheelController &w, long curEnc, uint8_t pinFwd, uint8_t pinRev, uint8_t pinEn) {
  long dTicks = curEnc - w.prevEnc;
  w.prevEnc = curEnc;

  float rawTps = (float)dTicks / PID_DT_S;
  w.prevMeasTps = w.measTps;
  w.measTps = VEL_EMA_ALPHA * rawTps + (1.0f - VEL_EMA_ALPHA) * w.measTps;

  // Deadband stop: zero target -> reset integral and cut H-bridge completely
  if (fabs(w.targetTps) < ZERO_DEADBAND_TPS) {
    w.integral = 0.0f;
    w.pwmOut = 0;
    driveChannel(pinFwd, pinRev, pinEn, 0);
    return;
  }

  float err = w.targetTps - w.measTps;

  // Feedforward term with sign of target velocity
  float ff = (w.targetTps > 0.0f ? w.ff0 : -w.ff0) + w.kff * w.targetTps;

  // Derivative on measurement (avoids setpoint kick)
  float dMeas = (w.measTps - w.prevMeasTps) / PID_DT_S;

  // Candidate output before integrating further
  float pTerm = g_kp * err;
  float dTerm = -g_kd * dMeas;
  float preOut = ff + pTerm + w.integral + dTerm;

  // Conditional anti-windup: integrate only if not saturated in same direction
  bool satHi = (preOut >= 255.0f && err > 0.0f);
  bool satLo = (preOut <= -255.0f && err < 0.0f);
  if (!satHi && !satLo) {
    w.integral += g_ki * err * PID_DT_S;
    if (w.integral > 255.0f) w.integral = 255.0f;
    if (w.integral < -255.0f) w.integral = -255.0f;
  }

  float out = ff + pTerm + w.integral + dTerm;
  if (out > 255.0f) out = 255.0f;
  if (out < -255.0f) out = -255.0f;

  // Prevent sign reversal jitter near zero target when target is nonzero
  int pwm = (int)(out >= 0.0f ? (out + 0.5f) : (out - 0.5f));
  w.pwmOut = pwm;
  driveChannel(pinFwd, pinRev, pinEn, pwm);
}

// --- INA219 I2C helpers ---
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
  if (Wire.endTransmission(false) != 0) return false;
  if (Wire.requestFrom(addr, (uint8_t)2) != 2) return false;
  uint8_t hi = Wire.read();
  uint8_t lo = Wire.read();
  val = ((uint16_t)hi << 8) | lo;
  return true;
}

void initIna219() {
  // 32V bus, +/-320mV shunt, 12-bit continuous
  g_inaOk = i2cWrite16(INA219_ADDR, INA219_REG_CONFIG, 0x399F);
  if (Wire.getWireTimeoutFlag()) {
    Wire.clearWireTimeoutFlag();
    g_inaOk = false;
  }
}

void updateIna219() {
  if (!g_inaOk) {
    initIna219();
    if (!g_inaOk) return;
  }
  uint16_t rawBus = 0, rawShunt = 0;
  if (!i2cRead16(INA219_ADDR, INA219_REG_BUS, rawBus) ||
      !i2cRead16(INA219_ADDR, INA219_REG_SHUNT, rawShunt)) {
    if (Wire.getWireTimeoutFlag()) Wire.clearWireTimeoutFlag();
    g_inaOk = false;
    return;
  }
  g_busV = (float)(rawBus >> 3) * 0.004f;
  float shuntMv = (float)((int16_t)rawShunt) * 0.01f;
  g_currMa = shuntMv / INA219_SHUNT_OHMS;
}

// --- Telemetry output (no String heap allocations) ---
void emitTelemetry(unsigned long nowMs) {
  long encL, encR;
  noInterrupts();
  encL = g_encL;
  encR = g_encR;
  interrupts();

  Serial.print(F("T,"));
  Serial.print(nowMs);
  Serial.print(',');
  Serial.print(encL);
  Serial.print(',');
  Serial.print(encR);
  Serial.print(',');
  Serial.print(g_inaOk ? g_busV : -1.0f, 2);
  Serial.print(',');
  Serial.print(g_inaOk ? g_currMa : 0.0f, 1);
  Serial.print(',');
  Serial.print(g_wheelL.measTps, 1);
  Serial.print(',');
  Serial.print(g_wheelR.measTps, 1);
  Serial.print(',');
  Serial.print(g_wheelL.targetTps, 1);
  Serial.print(',');
  Serial.print(g_wheelR.targetTps, 1);
  Serial.print(',');
  Serial.print(g_wheelL.pwmOut);
  Serial.print(',');
  Serial.print(g_wheelR.pwmOut);
  Serial.print(',');
  Serial.println(g_watchdogTripped ? 1 : 0);
}

void printInfo() {
  Serial.println(F("INFO AGV_PID_FW v1.0 (50Hz PID + FF + WD500 + INA219)"));
  Serial.print(F("PID kp="));
  Serial.print(g_kp, 4);
  Serial.print(F(" ki="));
  Serial.print(g_ki, 4);
  Serial.print(F(" kd="));
  Serial.println(g_kd, 4);
  Serial.print(F("FF L=("));
  Serial.print(g_wheelL.ff0, 1);
  Serial.print(',');
  Serial.print(g_wheelL.kff, 4);
  Serial.print(F(") R=("));
  Serial.print(g_wheelR.ff0, 1);
  Serial.print(',');
  Serial.print(g_wheelR.kff, 4);
  Serial.print(F(") WD="));
  Serial.print(g_watchdogMs);
  Serial.print(F("ms INA="));
  Serial.println(g_inaOk ? F("OK") : F("ERR"));
}

// Parse float tokens separated by spaces (lightweight, works with avr-libc where sscanf %f is disabled)
uint8_t parseFloats(const char *s, float *out, uint8_t maxCount) {
  uint8_t n = 0;
  const char *p = s;
  while (*p && n < maxCount) {
    while (*p == ' ' || *p == '\t' || *p == ',') p++;
    if (!*p) break;
    char *endp = nullptr;
    float v = (float)strtod(p, &endp);
    if (endp == p) break;
    out[n++] = v;
    p = endp;
  }
  return n;
}

void handleCommand(char *line, unsigned long nowMs) {
  while (*line == ' ' || *line == '\t') line++;
  if (*line == '\0') return;

  char cmd = line[0];
  float vals[4];

  if (cmd == 'V' || cmd == 'v') {
    if (parseFloats(line + 1, vals, 2) == 2) {
      float tL = vals[0];
      float tR = vals[1];
      if (tL > MAX_TARGET_TPS) tL = MAX_TARGET_TPS;
      if (tL < -MAX_TARGET_TPS) tL = -MAX_TARGET_TPS;
      if (tR > MAX_TARGET_TPS) tR = MAX_TARGET_TPS;
      if (tR < -MAX_TARGET_TPS) tR = -MAX_TARGET_TPS;

      // Reset integrator on direction reversal for crisp zero crossing
      if ((g_wheelL.targetTps > 0 && tL < 0) || (g_wheelL.targetTps < 0 && tL > 0)) {
        g_wheelL.integral = 0.0f;
      }
      if ((g_wheelR.targetTps > 0 && tR < 0) || (g_wheelR.targetTps < 0 && tR > 0)) {
        g_wheelR.integral = 0.0f;
      }

      g_wheelL.targetTps = tL;
      g_wheelR.targetTps = tR;
      g_lastCmdMs = nowMs;
      g_watchdogTripped = false;
      g_cmdActive = (fabs(tL) >= ZERO_DEADBAND_TPS || fabs(tR) >= ZERO_DEADBAND_TPS);
    }
  } else if (cmd == 'S' || cmd == 's') {
    hardStopAll();
    g_watchdogTripped = false;
    Serial.println(F("OK STOP"));
  } else if (cmd == 'Z' || cmd == 'z') {
    noInterrupts();
    g_encL = 0;
    g_encR = 0;
    interrupts();
    g_wheelL.prevEnc = 0;
    g_wheelR.prevEnc = 0;
    Serial.println(F("OK ZERO"));
  } else if (cmd == 'P' || cmd == 'p') {
    if (parseFloats(line + 1, vals, 3) == 3) {
      g_kp = vals[0];
      g_ki = vals[1];
      g_kd = vals[2];
      g_wheelL.integral = 0.0f;
      g_wheelR.integral = 0.0f;
      Serial.print(F("OK PID "));
      Serial.print(g_kp, 4); Serial.print(' ');
      Serial.print(g_ki, 4); Serial.print(' ');
      Serial.println(g_kd, 4);
    }
  } else if (cmd == 'F' || cmd == 'f') {
    if (parseFloats(line + 1, vals, 4) == 4) {
      g_wheelL.ff0 = vals[0];
      g_wheelL.kff = vals[1];
      g_wheelR.ff0 = vals[2];
      g_wheelR.kff = vals[3];
      Serial.println(F("OK FF"));
    }
  } else if (cmd == 'W' || cmd == 'w') {
    if (parseFloats(line + 1, vals, 1) == 1) {
      long wd = (long)vals[0];
      if (wd < 100) wd = 100;
      if (wd > 2000) wd = 2000;
      g_watchdogMs = (unsigned long)wd;
      Serial.print(F("OK WD "));
      Serial.println(g_watchdogMs);
    }
  } else if (cmd == '?') {
    emitTelemetry(nowMs);
  } else if (cmd == 'H' || cmd == 'h') {
    printInfo();
  }
}

void setup() {
  // Motors OFF immediately before anything else
  pinMode(PIN_MOTOR_L_EN, OUTPUT);
  pinMode(PIN_MOTOR_L_FWD, OUTPUT);
  pinMode(PIN_MOTOR_L_REV, OUTPUT);
  pinMode(PIN_MOTOR_R_EN, OUTPUT);
  pinMode(PIN_MOTOR_R_FWD, OUTPUT);
  pinMode(PIN_MOTOR_R_REV, OUTPUT);
  hardStopAll();

  // Encoders
  pinMode(PIN_ENC_L_A, INPUT_PULLUP);
  pinMode(PIN_ENC_L_B, INPUT_PULLUP);
  pinMode(PIN_ENC_R_A, INPUT_PULLUP);
  pinMode(PIN_ENC_R_B, INPUT_PULLUP);
  attachInterrupt(digitalPinToInterrupt(PIN_ENC_L_A), isrEncL, RISING);
  attachInterrupt(digitalPinToInterrupt(PIN_ENC_R_A), isrEncR, RISING);

  Serial.begin(115200);

  Wire.begin();
  Wire.setWireTimeout(25000, true);
  initIna219();
  updateIna219();

  unsigned long now = millis();
  g_lastPidMs = now;
  g_lastTelemMs = now;
  g_lastInaMs = now;
  g_lastCmdMs = now;

  printInfo();
}

void loop() {
  unsigned long now = millis();

  // 1. Non-blocking serial RX parser
  while (Serial.available() > 0) {
    char ch = (char)Serial.read();
    if (ch == '\r' || ch == '\n') {
      if (g_rxLen > 0) {
        g_rxBuf[g_rxLen] = '\0';
        handleCommand(g_rxBuf, now);
        g_rxLen = 0;
      }
    } else if (g_rxLen < sizeof(g_rxBuf) - 1) {
      g_rxBuf[g_rxLen++] = ch;
    } else {
      // Line overflow guard: discard until newline
      g_rxLen = 0;
    }
  }

  // 2. Watchdog 500ms: stop motors if active command has expired
  if (g_cmdActive && (now - g_lastCmdMs >= g_watchdogMs)) {
    hardStopAll();
    g_watchdogTripped = true;
  }

  // 3. Fixed 50Hz (20ms) PID loop
  if (now - g_lastPidMs >= PID_PERIOD_MS) {
    // Keep phase locked to 20ms grid without catching up bursts
    g_lastPidMs += PID_PERIOD_MS;
    if (now - g_lastPidMs >= PID_PERIOD_MS) {
      g_lastPidMs = now;
    }

    long encL, encR;
    noInterrupts();
    encL = g_encL;
    encR = g_encR;
    interrupts();

    updateWheelPid(g_wheelL, encL, PIN_MOTOR_L_FWD, PIN_MOTOR_L_REV, PIN_MOTOR_L_EN);
    updateWheelPid(g_wheelR, encR, PIN_MOTOR_R_FWD, PIN_MOTOR_R_REV, PIN_MOTOR_R_EN);
  }

  // 4. 5Hz INA219 polling
  if (now - g_lastInaMs >= INA_PERIOD_MS) {
    g_lastInaMs = now;
    updateIna219();
  }

  // 5. 20Hz telemetry stream
  if (now - g_lastTelemMs >= TELEM_PERIOD_MS) {
    g_lastTelemMs = now;
    emitTelemetry(now);
  }
}
