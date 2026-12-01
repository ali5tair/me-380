#include "robot.h"

// SCARA Cartesian jog. Driven by host/jog.py over USB serial (115200).
//
// Table frame (used for V and P): origin at the shoulder axis, +Y is the
// base plate's forward edge direction, +X is to its right, viewed from above.
// The robot frame has +Y along the straight arm (shoulder at 0) and is turned
// BASE_YAW_DEG clockwise from the table frame.
// Joint angles are 0 when straight and positive CCW viewed from above; the
// elbow angle is relative to link 1. Straight = 2048 on each servo, set with
// config.cpp 'c', so XY needs no homing: the servos are absolute.
//
// XY jogging is resolved-rate (differential) IK: each tick solves a damped
// least squares step with the joint limits as box constraints. When the jog
// direction pushes a joint into its limit, the tool slides along the
// direction the other joint can still move instead of stopping.
//
// Z is 0 at the top limit switch and negative going down (carriage travel).
//
// Commands (one per line):
//   V vx vy vz   jog velocity, mm/s, table frame. Resend at least every WATCHDOG_MS.
//   S            stop now
//   H            home Z
//   F            swing the elbow to the other side, tool stays at the same XY
//   O            open the gripper
//   C            close the gripper
//   1            move XY over the cube (PICK), without changing Z
//   2            move XY above the target (PLACE), without changing Z
//   M            move straight out (0, 0) with Z at -75 mm (measure)
// Replies:
//   P x y z t1 t2   table-frame position (mm) and joint angles (deg), every REPORT_MS
//   I <text>        info
//   E <text>        error or limit hit

// ---------------------------------------------------------------- presets

static const float MEASURE_Z_MM = -75.0; // straight out (0, 0), 75 mm down

// ---------------------------------------------------------------- arm / gripper / Z

// Elbow side used when the arm starts within ELBOW_SIDE_BAND_DEG of straight
// (-1 = clockwise viewed from above). Starting inside the band swings to that
// side, bent by ELBOW_SIDE_BAND_DEG, with the F flip motion.
static const int PREFERRED_ELBOW_DIR = -1;
static const float ELBOW_SIDE_BAND_DEG = 5.0;

// Damped least squares: damping in mm (Jacobian units, mm/rad). Only bites
// near the straight-arm singularity, where it trades accuracy for bounded
// joint motion.
static const float DLS_LAMBDA = 4.0;
// Gauss-Newton passes per tick; the tool lands within IK_TOL_MM of the target.
static const byte IK_ITERATIONS = 3;
static const float IK_TOL_MM = 0.001;
// Elbow flip swing speed: 1.2 deg per 20 ms tick = 60 deg/s.
static const float FLIP_DEG_PER_TICK = 1.2;
static const float SERVO_SPEED_MARGIN = 1.25;

static const u16 GRIPPER_SPEED = 1000; // counts/s
static const byte GRIPPER_ACC = 50;

static const float Z_HOME_SPEED = 5.0;    // mm/s
static const float Z_HOME_CLEAR_MM = 5.0; // mm below the switch after home

// ---------------------------------------------------------------- jog

static const float XY_MAX_SPEED = 100.0; // mm/s
static const float XY_ACC = 600.0;       // mm/s^2
static const float Z_MAX_SPEED = 40.0;   // mm/s
static const float Z_ACC = 100.0;        // mm/s^2

static const unsigned long REPORT_MS = 100;
static const unsigned long WATCHDOG_MS = 300;

// ---------------------------------------------------------------- state

static bool ready = false;
static bool homed = false;
static bool warnedNotHomed = false;
static int elbowDir = 1;
static float curT1 = 0, curT2 = 0; // commanded joint angles, deg
static s16 curCounts[2] = {CENTER, CENTER};
static Point pos = {0, L1 + L2};

static float cmdVx = 0, cmdVy = 0, cmdVz = 0; // from the host, table frame
static float vx = 0, vy = 0, vz = 0;          // ramped
static unsigned long lastCmdMs = 0;
static bool xyBlocked = false;
static bool swinging = false;
static float swingT1 = 0, swingT2 = 0;
static int swingDir = 1;
static bool zBlocked = false;
static bool zMoving = false;
static float zTargetMm = 0;

// ---------------------------------------------------------------- kinematics

// Tool distance from the shoulder axis for an elbow angle.
static float reachAt(float t2)
{
  return sqrt(L1 * L1 + L2 * L2 + 2 * L1 * L2 * cos(radians(t2)));
}

// Joint range for jogging, deg. The elbow stays on its locked side.
static void jogBounds(float lo[2], float hi[2])
{
  lo[0] = -SHOULDER_LIMIT_DEG;
  hi[0] = SHOULDER_LIMIT_DEG;
  if (elbowDir > 0) {
    lo[1] = ELBOW_MIN_BEND_DEG;
    hi[1] = ELBOW_LIMIT_DEG;
  } else {
    lo[1] = -ELBOW_LIMIT_DEG;
    hi[1] = -ELBOW_MIN_BEND_DEG;
  }
}

// One damped least squares step with box bounds on the joint change d (rad):
//   minimise |J d - e|^2 + DLS_LAMBDA^2 |d|^2  subject to  lo <= d <= hi
// The cost is convex, so the optimum is the free minimum if that is inside
// the box, else the best of the four edge minima. With two joints that
// enumeration is the exact active-set solution.
static void dlsBoxStep(const float J[2][2], const float e[2], const float lo[2],
                       const float hi[2], float d[2])
{
  float H[2][2], g[2];
  for (byte i = 0; i < 2; i++) {
    g[i] = J[0][i] * e[0] + J[1][i] * e[1];
    for (byte j = 0; j < 2; j++) {
      H[i][j] = J[0][i] * J[0][j] + J[1][i] * J[1][j];
    }
    H[i][i] += DLS_LAMBDA * DLS_LAMBDA;
  }
  float det = H[0][0] * H[1][1] - H[0][1] * H[1][0];
  d[0] = (H[1][1] * g[0] - H[0][1] * g[1]) / det;
  d[1] = (H[0][0] * g[1] - H[1][0] * g[0]) / det;
  if (d[0] >= lo[0] && d[0] <= hi[0] && d[1] >= lo[1] && d[1] <= hi[1]) {
    return;
  }
  float best = INFINITY;
  for (byte i = 0; i < 2; i++) {
    byte j = 1 - i;
    for (byte k = 0; k < 2; k++) {
      float di = k ? hi[i] : lo[i];
      float dj = constrain((g[j] - H[j][i] * di) / H[j][j], lo[j], hi[j]);
      float cost = 0.5 * (H[i][i] * di * di + 2 * H[i][j] * di * dj + H[j][j] * dj * dj) -
                   g[i] * di - g[j] * dj;
      if (cost < best) {
        best = cost;
        d[i] = di;
        d[j] = dj;
      }
    }
  }
}

// How far past the software limits, in total degrees. 0 = inside.
static float limitExcess(float t1, float t2)
{
  return max(0.0f, fabs(t1) - SHOULDER_LIMIT_DEG) + max(0.0f, fabs(t2) - ELBOW_LIMIT_DEG);
}

// The side the elbow is physically on; dead straight counts as preferred.
static int elbowSideOf(float t2)
{
  if (t2 == 0) {
    return PREFERRED_ELBOW_DIR;
  }
  return t2 < 0 ? -1 : 1;
}

// ---------------------------------------------------------------- servos

// Streams one tick's worth of motion: speed is set so each joint arrives
// about when the next goal is sent.
static void sendJoints(float t1, float t2)
{
  s16 target[2] = {toCounts(t1, SHOULDER_SIGN, SHOULDER_EEPROM_COUNTS),
                   toCounts(t2, ELBOW_SIGN, ELBOW_EEPROM_COUNTS)};
  u16 speed[2];
  u8 acc[2] = {0, 0};
  for (byte i = 0; i < 2; i++) {
    float cps = abs(target[i] - curCounts[i]) * (1000.0 / TICK_MS) * SERVO_SPEED_MARGIN;
    speed[i] = (u16)constrain(cps, MIN_SERVO_SPEED, MAX_SERVO_SPEED);
    curCounts[i] = target[i];
  }
  st.SyncWritePosEx(jointIds, 2, target, speed, acc);
  curT1 = t1;
  curT2 = t2;
}

static bool initArm()
{
  int raw[2];
  for (byte i = 0; i < 2; i++) {
    raw[i] = readPosRetry(jointIds[i]);
    if (raw[i] < 0) {
      Serial.print(F("E servo ID "));
      Serial.print(jointIds[i]);
      Serial.println(F(" not responding. Check power and wiring, then reset."));
      return false;
    }
  }
  for (byte i = 0; i < 2; i++) {
    st.WritePosEx(jointIds[i], raw[i], MIN_SERVO_SPEED, 0);
    st.EnableTorque(jointIds[i], 1);
    curCounts[i] = raw[i];
  }
  curT1 = SHOULDER_SIGN * (raw[0] - CENTER) / COUNTS_PER_DEG;
  curT2 = ELBOW_SIGN * (raw[1] - CENTER) / COUNTS_PER_DEG;
  elbowDir = elbowSideOf(curT2);
  pos = fk(curT1, curT2);

  Serial.print(F("I start shoulder "));
  Serial.print(curT1, 1);
  Serial.print(F(" deg, elbow "));
  Serial.print(curT2, 1);
  Serial.print(F(" deg, elbow side "));
  Serial.println(elbowDir > 0 ? F("+") : F("-"));
  if (limitExcess(curT1, curT2) > 0) {
    Serial.println(F("E start pose is outside the software limits; jog back inside"));
  }
  return true;
}

static void moveGripper(int target)
{
  if (!gripperReady) {
    Serial.println(F("E gripper not available"));
    return;
  }
  st.WritePosEx(GRIPPER_ID, target, GRIPPER_SPEED, GRIPPER_ACC);
}

// ---------------------------------------------------------------- homing

// Moves up until the switch closes. Fails after maxMm without finding it.
static bool seekSwitch(float speed, float maxMm)
{
  long start = readZSteps();
  long maxSteps = lround(maxMm * STEPS_PER_MM);
  setZRate(speed * STEPS_PER_MM);
  while (!zSwitchPressed()) {
    if (readZSteps() - start > maxSteps) {
      setZRate(0);
      return false;
    }
  }
  setZRate(0);
  return true;
}

static void moveZDown(float mm, float speed)
{
  long end = readZSteps() - lround(mm * STEPS_PER_MM);
  setZRate(-speed * STEPS_PER_MM);
  while (readZSteps() > end) {
  }
  setZRate(0);
}

static bool homeZ()
{
  vz = 0;
  setZRate(0);
  Serial.println(F("I homing Z"));
  setZLimits(LONG_MIN, LONG_MAX);
  bool ok = seekSwitch(Z_HOME_SPEED, Z_TRAVEL_MM + 10);
  if (ok) {
    setZSteps(lround(Z_MAX_MM * STEPS_PER_MM));
    setZLimits(lround(Z_MIN_MM * STEPS_PER_MM), lround(Z_MAX_MM * STEPS_PER_MM));
    moveZDown(Z_HOME_CLEAR_MM, Z_HOME_SPEED);
    homed = true;
    Serial.println(F("I Z homed"));
    return true;
  } else {
    Serial.println(F("E Z switch not found; Z position unknown"));
    setZLimits(lround(Z_MIN_MM * STEPS_PER_MM), lround(Z_MAX_MM * STEPS_PER_MM));
    return false;
  }
}

// ---------------------------------------------------------------- jog

static float approach(float from, float to, float maxDelta)
{
  if (to > from + maxDelta) {
    return from + maxDelta;
  }
  if (to < from - maxDelta) {
    return from - maxDelta;
  }
  return to;
}

// Resolved-rate step toward target (robot frame). Joints that would pass
// their jog bounds are pinned there and the rest of the motion is the least
// squares best, so the tool slides along the limit. A joint already outside
// its bounds may only move back toward them.
static bool stepToward(Point target)
{
  float lo[2], hi[2];
  jogBounds(lo, hi);
  float q0[2] = {radians(curT1), radians(curT2)};
  float q[2] = {q0[0], q0[1]};
  for (byte it = 0; it < IK_ITERATIONS; it++) {
    float a1 = q[0] + HALF_PI;
    float a12 = a1 + q[1];
    float c1 = L1 * cos(a1), s1 = L1 * sin(a1);
    float c12 = L2 * cos(a12), s12 = L2 * sin(a12);
    float e[2] = {target.x - (c1 + c12), target.y - (s1 + s12)};
    if (fabs(e[0]) < IK_TOL_MM && fabs(e[1]) < IK_TOL_MM) {
      break;
    }
    float J[2][2] = {{-s1 - s12, -s12}, {c1 + c12, c12}};
    float dlo[2], dhi[2], d[2];
    for (byte i = 0; i < 2; i++) {
      dlo[i] = min(0.0f, radians(lo[i]) - q[i]);
      dhi[i] = max(0.0f, radians(hi[i]) - q[i]);
    }
    dlsBoxStep(J, e, dlo, dhi, d);
    q[0] += d[0];
    q[1] += d[1];
  }

  float dq[2] = {degrees(q[0] - q0[0]), degrees(q[1] - q0[1])};
  float maxStep = MAX_JOINT_SPEED_DEG * TICK_MS / 1000.0;
  float far = max(fabs(dq[0]), fabs(dq[1]));
  if (far > maxStep) {
    dq[0] *= maxStep / far;
    dq[1] *= maxStep / far;
  }
  float t1 = curT1 + dq[0];
  float t2 = curT2 + dq[1];
  Point p = fk(t1, t2);
  float moved = hypot(p.x - pos.x, p.y - pos.y);
  float wanted = hypot(target.x - pos.x, target.y - pos.y);
  if (moved < 0.01 * wanted) {
    return false;
  }
  sendJoints(t1, t2);
  pos = p;
  return true;
}

static void jogXY(float dt)
{
  vx = approach(vx, cmdVx, XY_ACC * dt);
  vy = approach(vy, cmdVy, XY_ACC * dt);
  if (vx == 0 && vy == 0) {
    xyBlocked = false;
    return;
  }
  Point d = tableToRobot({vx * dt, vy * dt});
  bool moved = stepToward({pos.x + d.x, pos.y + d.y});
  if (!moved && !xyBlocked) {
    Serial.println(F("E XY limit"));
  }
  xyBlocked = !moved;
}

static void beginSwing(float t1, float t2, int dir)
{
  swingT1 = t1;
  swingT2 = t2;
  swingDir = dir;
  swinging = true;
  vx = vy = 0;
  xyBlocked = false;
}

// Joint-space swing to elbow side dir. Keeps the tool's XY when the elbow is
// bent at least ELBOW_SIDE_BAND_DEG; closer to straight it also bends to that
// angle, keeping the tool's direction from the shoulder (moves < 0.2 mm).
static bool startSwing(int dir)
{
  Point p = pos;
  if (fabs(curT2) < ELBOW_SIDE_BAND_DEG) {
    float k = reachAt(ELBOW_SIDE_BAND_DEG) / hypot(pos.x, pos.y);
    p = {pos.x * k, pos.y * k};
  }
  float t1, t2;
  if (!ikSolve(p, dir, t1, t2) || limitExcess(t1, t2) > 0) {
    return false;
  }
  beginSwing(t1, t2, dir);
  return true;
}

static void startFlip()
{
  if (startSwing(-elbowDir)) {
    Serial.println(F("I flipping elbow"));
  } else {
    Serial.println(F("E other elbow side is outside the joint limits here"));
  }
}

// Joint-space move to a table-frame XY preset without changing Z. Keeps the
// current elbow side if it fits inside the limits, else tries the other side.
static void startGoto(Point targetTable, const __FlashStringHelper *name)
{
  Point p = tableToRobot(targetTable);
  int baseDir = swinging ? swingDir : elbowDir;
  float t1, t2;
  for (byte i = 0; i < 2; i++) {
    int dir = i ? -baseDir : baseDir;
    if (ikSolve(p, dir, t1, t2) && limitExcess(t1, t2) <= 0 &&
        fabs(t2) >= ELBOW_MIN_BEND_DEG) {
      beginSwing(t1, t2, dir);
      Serial.print(F("I moving to "));
      Serial.println(name);
      return;
    }
  }
  Serial.print(F("E can't reach "));
  Serial.println(name);
}

// Joint-space move to straight out (0, 0) with Z at MEASURE_Z_MM.
static void startMeasure()
{
  beginSwing(0, 0, elbowSideOf(0));
  zTargetMm = constrain(MEASURE_Z_MM, Z_MIN_MM, Z_MAX_MM);
  zMoving = true;
  zBlocked = false;
  Serial.println(F("I moving to measure"));
}

static void stepSwing()
{
  float d1 = swingT1 - curT1;
  float d2 = swingT2 - curT2;
  float far = max(fabs(d1), fabs(d2));
  if (far <= FLIP_DEG_PER_TICK) {
    sendJoints(swingT1, swingT2);
    pos = fk(swingT1, swingT2);
    bool flipped = (elbowDir != swingDir);
    elbowDir = swingDir;
    swinging = false;
    if (flipped) {
      Serial.print(F("I elbow side "));
      Serial.println(elbowDir > 0 ? F("+") : F("-"));
    } else {
      Serial.println(F("I arrived"));
    }
    return;
  }
  float k = FLIP_DEG_PER_TICK / far;
  sendJoints(curT1 + d1 * k, curT2 + d2 * k);
  pos = fk(curT1, curT2);
}

static void stepZTarget(float dt)
{
  float z = readZSteps() / STEPS_PER_MM;
  float err = zTargetMm - z;
  if (fabs(err) <= 0.1f) {
    vz = 0;
    setZRate(0);
    zMoving = false;
    return;
  }
  float maxSpeed = min(Z_MAX_SPEED, sqrt(2 * Z_ACC * fabs(err)));
  float target = err > 0 ? maxSpeed : -maxSpeed;
  vz = approach(vz, target, Z_ACC * dt);
  setZRate(vz * STEPS_PER_MM);
}

static void jogZ(float dt)
{
  float z = readZSteps() / STEPS_PER_MM;
  // Cap speed so it can still stop at Z_ACC before each soft limit.
  float upMax = sqrt(2 * Z_ACC * max(0.0f, Z_MAX_MM - z));
  float downMax = sqrt(2 * Z_ACC * max(0.0f, z - Z_MIN_MM));
  float target = constrain(cmdVz, -downMax, upMax);
  vz = approach(vz, target, Z_ACC * dt);
  setZRate(vz * STEPS_PER_MM);

  bool blocked = (cmdVz > 0 && upMax < 0.1) || (cmdVz < 0 && downMax < 0.1);
  if (blocked && !zBlocked) {
    Serial.println(F("E Z limit"));
  }
  zBlocked = blocked;
}

static void stopAll()
{
  cmdVx = cmdVy = cmdVz = 0;
  vx = vy = vz = 0;
  zMoving = false;
  setZRate(0);
}

static void report()
{
  Point p = robotToTable(pos);
  Serial.print(F("P "));
  Serial.print(p.x, 2);
  Serial.print(' ');
  Serial.print(p.y, 2);
  Serial.print(' ');
  Serial.print(readZSteps() / STEPS_PER_MM, 2);
  Serial.print(' ');
  Serial.print(curT1, 1);
  Serial.print(' ');
  Serial.println(curT2, 1);
}

// ---------------------------------------------------------------- commands

static char line[48];
static byte lineLen = 0;

static void handleVelocity(char *s)
{
  char *end;
  float v[3];
  for (byte i = 0; i < 3; i++) {
    v[i] = strtod(s, &end);
    if (end == s) {
      Serial.println(F("E bad V command"));
      return;
    }
    s = end;
  }
  float mag = sqrt(v[0] * v[0] + v[1] * v[1]);
  float scale = mag > XY_MAX_SPEED ? XY_MAX_SPEED / mag : 1.0;
  cmdVx = v[0] * scale;
  cmdVy = v[1] * scale;
  cmdVz = constrain(v[2], -Z_MAX_SPEED, Z_MAX_SPEED);
  if (cmdVz != 0) {
    zMoving = false;
  }
  lastCmdMs = millis();
}

static void handleLine(char *s)
{
  if (!homed && s[0] != 'H' && s[0] != 'S') {
    if (s[0] != 'V' || !warnedNotHomed) {
      Serial.println(F("E not homed; press H to home"));
      if (s[0] == 'V') {
        warnedNotHomed = true;
      }
    }
    return;
  }
  switch (s[0]) {
  case 'V': handleVelocity(s + 1); break;
  case 'S':
    stopAll();
    warnedNotHomed = false;
    if (swinging) {
      swinging = false;
      pos = fk(curT1, curT2);
      elbowDir = elbowSideOf(curT2);
      if (fabs(curT2) < ELBOW_MIN_BEND_DEG) {
        Serial.println(F("E elbow stopped nearly straight; press F to bend it"));
      }
    }
    break;
  case 'F':
    if (!swinging) {
      startFlip();
    }
    break;
  case 'H': {
    stopAll();
    warnedNotHomed = false;
    bool firstHome = !homed;
    if (homeZ() && firstHome && fabs(curT2) < ELBOW_SIDE_BAND_DEG) {
      if (startSwing(PREFERRED_ELBOW_DIR)) {
        Serial.println(F("I bending elbow off straight"));
      } else {
        Serial.println(F("E can't bend elbow off straight here; jog or press F"));
      }
    }
    break;
  }
  case 'O': moveGripper(gripperOpen); break;
  case 'C': moveGripper(gripperClose); break;
  case '1': startGoto(PICK, F("cube")); break;
  case '2': startGoto(PLACE, F("target")); break;
  case 'M': startMeasure(); break;
  default: Serial.println(F("E unknown command")); break;
  }
}

static void readCommands()
{
  while (Serial.available()) {
    char c = Serial.read();
    if (c == '\n' || c == '\r') {
      if (lineLen > 0) {
        line[lineLen] = 0;
        lineLen = 0;
        if (ready) {
          handleLine(line);
        }
      }
    } else if (lineLen < sizeof(line) - 1) {
      line[lineLen++] = c;
    }
  }
}

// ----------------------------------------------------------------

static unsigned long lastTickMs = 0;
static unsigned long lastReportMs = 0;

void setup()
{
  initZPins();

  Serial.begin(115200);
  Serial2.begin(BUS_BAUD);
  st.pSerial = &Serial2;
  st.IOTimeOut = 5;
  delay(1000);
  Serial.println(F("I *** SCARA jog ***"));

  initZTimer();
  if (!initArm()) {
    return;
  }
  initGripper(true);
  ready = true;
  lastTickMs = millis();
  Serial.println(F("I press H to home Z before moving"));
}

void loop()
{
  readCommands();
  if (!ready) {
    return;
  }
  unsigned long now = millis();
  if (now - lastCmdMs > WATCHDOG_MS) {
    cmdVx = cmdVy = cmdVz = 0;
  }
  if (homed && now - lastTickMs >= TICK_MS) {
    float dt = min((now - lastTickMs) / 1000.0, 0.05);
    lastTickMs = now;
    if (swinging) {
      stepSwing();
    } else {
      jogXY(dt);
    }
    if (zMoving) {
      stepZTarget(dt);
    } else {
      jogZ(dt);
    }
  }
  if (now - lastReportMs >= REPORT_MS) {
    lastReportMs = now;
    report();
  }
}
