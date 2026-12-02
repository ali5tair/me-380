#pragma once

#include <Arduino.h>
#include <EEPROM.h>
#include <SCServo.h>
#include <limits.h>
#include <math.h>
#include <util/atomic.h>

// Shared hardware configuration, kinematics, servo helpers, and Z stepper
// driver for main.cpp and manual.cpp.

struct Point {
  float x, y;
};

// ---------------------------------------------------------------- presets

static const Point PICK = {136.0, 84.0};   // table frame, mm
// Box centre, table frame, mm. Shifted 15 mm toward the base along a line
// 14.155 deg CW of +Y (delta ≈ -3.67, -14.54).
static const Point PLACE = {-45.0, 159.0};

// ---------------------------------------------------------------- arm

static const float L1 = 90.72;  // shoulder axis to elbow axis, mm
static const float L2 = 111.01; // elbow axis to grip centre, mm

static const byte SHOULDER_ID = 1;
static const byte ELBOW_ID = 2;

// From the config.cpp jog test: +1 if "+" turns counter-clockwise viewed from above.
static const int SHOULDER_SIGN = 1;
static const int ELBOW_SIGN = 1;

static const float SHOULDER_LIMIT_DEG = 90.0;
static const float ELBOW_LIMIT_DEG = 85.0;
// Servo EEPROM limits written by config.cpp 'l' (95 and 90 deg).
static const int SHOULDER_EEPROM_COUNTS = 1081;
static const int ELBOW_EEPROM_COUNTS = 1024;

static const int CENTER = 2048;
static const float COUNTS_PER_DEG = 4096.0 / 360.0;

// Robot base yaw: clockwise from the table frame, viewed from above.
static const float BASE_YAW_DEG = 23.541508;

// Dead straight, the arm can't move radially at all (singular).
static const float ELBOW_MIN_BEND_DEG = 2.0;
// Near the servos' ~299 deg/s (MAX_SERVO_SPEED = 3400 counts/s).
static const float MAX_JOINT_SPEED_DEG = 290.0;

// Speed 0 means full speed to the servo, so never send it.
static const u16 MIN_SERVO_SPEED = 50;   // counts/s
static const u16 MAX_SERVO_SPEED = 3400; // counts/s

static const byte READ_TRIES = 5;
static const unsigned long TICK_MS = 20;

// ---------------------------------------------------------------- gripper

static const byte GRIPPER_ID = 3;
// Taught by config.cpp 'l' into MCU EEPROM (same layout as config.cpp).
static const int GRIPPER_EEPROM_ADDR = 0;
static const uint16_t GRIPPER_EEPROM_MAGIC = 0x4731; // 'G' '1'
struct GripperEeprom {
  uint16_t magic;
  uint16_t open;
  uint16_t close;
};
static int gripperOpen = 0;
static int gripperClose = 0;
static bool gripperReady = false;

// ---------------------------------------------------------------- Z

static const byte Z_STEP_PIN = 2;
static const byte Z_DIR_PIN = 3;
// Flip if "up" moves the carriage down.
static const byte Z_UP_LEVEL = HIGH;
// Driver ENABLE input, active low; must match Z_EN_PIN in config.cpp.
static const byte Z_EN_PIN = 4;
static const byte Z_ENABLED_LEVEL = LOW;

// Top limit switch, normally closed to GND, so a missing switch or broken
// wire reads as pressed.
static const byte Z_HOME_PIN = 8;
static const byte Z_SWITCH_PRESSED = HIGH;

static const float LEAD_MM = 8.0;
// Stepper driver DIP switches must be set to 800 pulses/rev (1/4 microstep).
static const float PULSES_PER_REV = 800;
static const float STEPS_PER_MM = PULSES_PER_REV / LEAD_MM;
static const float Z_TRAVEL_MM = 143.0;
static const float Z_MAX_MM = 0.0;
static const float Z_MIN_MM = -Z_TRAVEL_MM;

static const unsigned int STEP_PULSE_US = 5;
static const unsigned int DIR_SETUP_US = 10;

// Timer1 at /8 prescale: 2 MHz, so 65535 ticks (~31 steps/s) is the slowest rate
// and MIN_STEP_TICKS = 58 gives 34,483 steps/s (344.8 mm/s) max.
static const float TIMER_HZ = 2000000.0;
static const float MIN_STEP_RATE = 31.0;
static const uint16_t MIN_STEP_TICKS = 58;

// ---------------------------------------------------------------- bus

// TX2 = pin 16, RX2 = pin 17. Don't call Serial2.end(): the driver board pulls
// an undriven TX line low and corrupts the bus.
static const unsigned long BUS_BAUD = 1000000;

SMS_STS st;

static u8 jointIds[2] = {SHOULDER_ID, ELBOW_ID};

static volatile long zSteps = 0;
static volatile long zMinSteps = LONG_MIN;
static volatile long zMaxSteps = LONG_MAX;
static volatile int8_t zDir = 0;
static volatile bool switchPresent = true;
static int8_t zDirSet = 0;
static volatile uint8_t *zStepPort = nullptr;
static uint8_t zStepMask = 0;
static volatile uint8_t *zHomePort = nullptr;
static uint8_t zHomeMask = 0;

// ---------------------------------------------------------------- kinematics

static float wrapPi(float a)
{
  while (a > PI) {
    a -= TWO_PI;
  }
  while (a < -PI) {
    a += TWO_PI;
  }
  return a;
}

// dir +1 / -1 picks which side the elbow bends to. No joint limit check.
static bool ikSolve(Point p, int dir, float &t1, float &t2)
{
  float c2 = (p.x * p.x + p.y * p.y - L1 * L1 - L2 * L2) / (2 * L1 * L2);
  if (c2 > 1.0 || c2 < -1.0) {
    return false;
  }
  float a2 = dir * acos(c2);
  float a1 = atan2(p.y, p.x) - HALF_PI - atan2(L2 * sin(a2), L1 + L2 * cos(a2));
  t1 = degrees(wrapPi(a1));
  t2 = degrees(a2);
  return true;
}

static Point fk(float t1, float t2)
{
  float a1 = radians(t1) + HALF_PI;
  float a12 = a1 + radians(t2);
  return {L1 * cos(a1) + L2 * cos(a12), L1 * sin(a1) + L2 * sin(a12)};
}

static const float BASE_COS = cos(radians(BASE_YAW_DEG));
static const float BASE_SIN = sin(radians(BASE_YAW_DEG));

static Point tableToRobot(Point p)
{
  return {BASE_COS * p.x - BASE_SIN * p.y, BASE_SIN * p.x + BASE_COS * p.y};
}

static Point robotToTable(Point p)
{
  return {BASE_COS * p.x + BASE_SIN * p.y, -BASE_SIN * p.x + BASE_COS * p.y};
}

static s16 toCounts(float deg, int sign, int eepromCounts)
{
  long c = CENTER + lround(sign * deg * COUNTS_PER_DEG);
  return (s16)constrain(c, CENTER - eepromCounts, CENTER + eepromCounts);
}

// ---------------------------------------------------------------- servos

static int readPosRetry(byte id)
{
  for (byte i = 0; i < READ_TRIES; i++) {
    int v = st.ReadPos(id);
    if (v >= 0) {
      return v;
    }
    delay(5);
  }
  return -1;
}

static int readWordRetry(byte id, byte addr)
{
  for (byte i = 0; i < READ_TRIES; i++) {
    int v = st.readWord(id, addr);
    if (v >= 0) {
      return v;
    }
    delay(5);
  }
  return -1;
}

// The arm still runs if this fails, with the gripper left alone.
// With protocolLog=true, messages use manual.cpp's I/E serial prefix format.
static void initGripper(bool protocolLog = false)
{
  auto logErr = [protocolLog](const __FlashStringHelper *msg) {
    if (protocolLog) {
      Serial.print(F("E "));
    }
    Serial.println(msg);
  };
  int raw = readPosRetry(GRIPPER_ID);
  if (raw < 0) {
    logErr(F("gripper (ID 3) not responding"));
    return;
  }
  int lo = readWordRetry(GRIPPER_ID, SMS_STS_MIN_ANGLE_LIMIT_L);
  int hi = readWordRetry(GRIPPER_ID, SMS_STS_MAX_ANGLE_LIMIT_L);
  if (lo < 0 || hi < 0) {
    logErr(F("gripper angle limit read failed"));
    return;
  }
  GripperEeprom slot;
  EEPROM.get(GRIPPER_EEPROM_ADDR, slot);
  if (slot.magic != GRIPPER_EEPROM_MAGIC || slot.open == slot.close ||
      !((slot.open == (uint16_t)lo && slot.close == (uint16_t)hi) ||
        (slot.open == (uint16_t)hi && slot.close == (uint16_t)lo))) {
    logErr(F("gripper open/close missing or mismatched; run config.cpp 'l'"));
    return;
  }
  gripperOpen = slot.open;
  gripperClose = slot.close;
  st.WritePosEx(GRIPPER_ID, raw, MIN_SERVO_SPEED, 0);
  st.EnableTorque(GRIPPER_ID, 1);
  gripperReady = true;
  if (protocolLog) {
    Serial.print(F("I "));
  }
  Serial.print(F("Gripper open="));
  Serial.print(gripperOpen);
  Serial.print(F(" close="));
  Serial.println(gripperClose);
}

// ---------------------------------------------------------------- Z stepper

static void initZPins()
{
  pinMode(Z_STEP_PIN, OUTPUT);
  pinMode(Z_DIR_PIN, OUTPUT);
  digitalWrite(Z_STEP_PIN, LOW);
  digitalWrite(Z_EN_PIN, Z_ENABLED_LEVEL);
  pinMode(Z_EN_PIN, OUTPUT);
  pinMode(Z_HOME_PIN, INPUT_PULLUP);
  zStepPort = portOutputRegister(digitalPinToPort(Z_STEP_PIN));
  zStepMask = digitalPinToBitMask(Z_STEP_PIN);
  zHomePort = portInputRegister(digitalPinToPort(Z_HOME_PIN));
  zHomeMask = digitalPinToBitMask(Z_HOME_PIN);
}

static void initZTimer()
{
  ATOMIC_BLOCK(ATOMIC_RESTORESTATE)
  {
    TCCR1A = 0;
    TCCR1B = _BV(WGM12) | _BV(CS11); // CTC, /8
    OCR1A = 65535;
    TCNT1 = 0;
    TIMSK1 = _BV(OCIE1A);
  }
}

static inline bool zSwitchPressed()
{
  return ((*zHomePort & zHomeMask) != 0) == (Z_SWITCH_PRESSED == HIGH);
}

// Uses direct port I/O so the ISR stays well under the 20 us Serial2 RX
// overrun window at 1 Mbps while servos are polled during motion.
ISR(TIMER1_COMPA_vect)
{
  int8_t d = zDir;
  if (d == 0) {
    return;
  }
  if (d > 0) {
    if (zSteps >= zMaxSteps) {
      return;
    }
    if (switchPresent && zSwitchPressed()) {
      return;
    }
  } else if (zSteps <= zMinSteps) {
    return;
  }
  *zStepPort |= zStepMask;
  delayMicroseconds(STEP_PULSE_US);
  *zStepPort &= ~zStepMask;
  zSteps += d;
}

static long readZSteps()
{
  long s;
  ATOMIC_BLOCK(ATOMIC_RESTORESTATE)
  {
    s = zSteps;
  }
  return s;
}

static void setZSteps(long s)
{
  ATOMIC_BLOCK(ATOMIC_RESTORESTATE)
  {
    zSteps = s;
  }
}

static void setZLimits(long lo, long hi)
{
  ATOMIC_BLOCK(ATOMIC_RESTORESTATE)
  {
    zMinSteps = lo;
    zMaxSteps = hi;
  }
}

// Signed steps/s, positive = up. The ISR enforces the soft limits.
static void setZRate(float stepsPerSec)
{
  float rate = fabs(stepsPerSec);
  int8_t dir = 0;
  if (rate >= MIN_STEP_RATE) {
    dir = stepsPerSec > 0 ? 1 : -1;
  }
  if (dir != zDirSet) {
    zDir = 0;
    if (dir != 0) {
      digitalWrite(Z_DIR_PIN, dir > 0 ? Z_UP_LEVEL : !Z_UP_LEVEL);
      delayMicroseconds(DIR_SETUP_US);
    }
    zDirSet = dir;
  }
  if (dir == 0) {
    return;
  }
  uint16_t top = (uint16_t)constrain(TIMER_HZ / rate, (float)MIN_STEP_TICKS, 65535.0f) - 1;
  ATOMIC_BLOCK(ATOMIC_RESTORESTATE)
  {
    OCR1A = top;
    // In CTC mode a compare value below the counter would wait for a full wrap.
    if (TCNT1 >= top) {
      TCNT1 = 0;
    }
    zDir = dir;
  }
}
