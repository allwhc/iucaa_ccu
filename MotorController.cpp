#include "MotorController.h"

static const uint16_t STEP_PULSE_US = 3;   // TMC2208 needs >=~2us; use 3us

void MotorController::begin(SystemConfig* cfg) {
  C = cfg;
  for (uint8_t m = 0; m < NUM_MOTORS; m++) {
    pinMode(STEP_PIN[m], OUTPUT);
    pinMode(DIR_PIN[m],  OUTPUT);
    pinMode(EN_PIN[m],   OUTPUT);
    pinMode(SENSOR_PWR_PIN[m], OUTPUT);
    for (uint8_t s = 0; s < 3; s++) pinMode(SENSOR_PIN[m][s], INPUT_PULLUP);

    digitalWrite(STEP_PIN[m], LOW);
    disable(m);                 // drivers off at boot (safe)
    setSensorPower(m, false);

    st[m].currentPos = 0;
    st[m].targetPos  = 0;
    st[m].status     = ST_DISABLED;
    st[m].homed      = false;
    st[m].sensorPowered = false;
    st[m].lastStepUs = micros();
    setSpeed(m, C->motor[m].maxSpeed);
    homePhase[m] = 0;
    st[m].pendingSlotMove = false;
    st[m].pendingOffset   = 0;
  }
}

void MotorController::enable(uint8_t m) {
  bool activeLow = C->motor[m].enableActiveLow;
  digitalWrite(EN_PIN[m], activeLow ? LOW : HIGH);
  if (st[m].status == ST_DISABLED) st[m].status = ST_IDLE;
}

void MotorController::disable(uint8_t m) {
  bool activeLow = C->motor[m].enableActiveLow;
  digitalWrite(EN_PIN[m], activeLow ? HIGH : LOW);
  st[m].status = ST_DISABLED;
}

void MotorController::disableAll() { for (uint8_t m=0;m<NUM_MOTORS;m++) disable(m); }

void MotorController::setSensorPower(uint8_t m, bool on) {
  bool activeHigh = C->motor[m].sensorPwrActiveHigh;
  digitalWrite(SENSOR_PWR_PIN[m], (on == activeHigh) ? HIGH : LOW);
  st[m].sensorPowered = on;
}

void MotorController::setSpeed(uint8_t m, uint16_t sps) {
  if (sps < 1) sps = 1;
  st[m].speed = sps;
  st[m].stepIntervalUs = 1000000UL / sps;
}

void MotorController::applyDir(uint8_t m, bool positive) {
  bool inv = C->motor[m].directionInverted;
  bool level = positive ^ inv;            // map logical dir -> pin level
  digitalWrite(DIR_PIN[m], level ? HIGH : LOW);
  st[m].dirPositive = positive;
}

void MotorController::pulse(uint8_t m) {
  digitalWrite(STEP_PIN[m], HIGH);
  delayMicroseconds(STEP_PULSE_US);
  digitalWrite(STEP_PIN[m], LOW);
  st[m].currentPos += st[m].dirPositive ? +1 : -1;
}

bool MotorController::readSensor(uint8_t m, uint8_t which) {
  int raw = digitalRead(SENSOR_PIN[m][which]);
  bool triggered = C->motor[m].limitActiveLow ? (raw == LOW) : (raw == HIGH);
  return triggered;
}

uint8_t MotorController::sensorBits(uint8_t m) {
  uint8_t b = 0;
  if (readSensor(m, SENSOR_LIMIT1)) b |= USE_L1;
  if (readSensor(m, SENSOR_LIMIT2)) b |= USE_L2;
  if (readSensor(m, SENSOR_HOME))   b |= USE_HOME;
  return b;
}

// Block positive motion on L2 (far limit), negative motion on L1 (near limit).
bool MotorController::limitBlocksMotion(uint8_t m, bool movingPositive) {
  if (!C->limitMonitoring) return false;
  uint8_t mask = C->motor[m].sensorMask;
  if (movingPositive && (mask & USE_L2) && readSensor(m, SENSOR_LIMIT2)) return true;
  if (!movingPositive && (mask & USE_L1) && readSensor(m, SENSOR_LIMIT1)) return true;
  return false;
}

void MotorController::moveTo(uint8_t m, int32_t absPos) {
  if (st[m].status == ST_DISABLED) enable(m);
  st[m].targetPos = absPos;
  setSpeed(m, C->motor[m].maxSpeed);
  st[m].status = ST_MOVING;
  st[m].lastStepUs = micros();
}

void MotorController::moveRel(uint8_t m, int32_t delta) {
  moveTo(m, st[m].currentPos + delta);
}

void MotorController::zero(uint8_t m) {
  // Only safe when not actively moving; snap target to the new origin too.
  st[m].currentPos = 0;
  st[m].targetPos  = 0;
}

void MotorController::stop(uint8_t m) {
  st[m].targetPos = st[m].currentPos;
  if (st[m].status == ST_MOVING || st[m].status == ST_HOMING)
    st[m].status = ST_IDLE;
}

void MotorController::emergencyStopAll() {
  for (uint8_t m=0;m<NUM_MOTORS;m++){ st[m].targetPos = st[m].currentPos; }
  disableAll();
}

void MotorController::startHoming(uint8_t m) {
  if (!(C->motor[m].sensorMask & USE_HOME)) { st[m].status = ST_FAULT; return; }
  enable(m);
  setSpeed(m, C->motor[m].homingSpeed);
  homePhase[m] = 0;
  st[m].status = ST_HOMING;
  st[m].lastStepUs = micros();
}

void MotorController::gotoSlotOffset(uint8_t m, int32_t offset) {
  // "Re-home every move": always home first, then auto-GOTO the offset.
  st[m].pendingSlotMove = true;
  st[m].pendingOffset   = offset;
  startHoming(m);
}

void MotorController::serviceMove(uint8_t m, uint32_t now) {
  if (st[m].currentPos == st[m].targetPos) { st[m].status = ST_IDLE; return; }
  if ((uint32_t)(now - st[m].lastStepUs) < st[m].stepIntervalUs) return;

  bool positive = st[m].targetPos > st[m].currentPos;
  if (limitBlocksMotion(m, positive)) {
    st[m].status = ST_LIMIT;
    st[m].targetPos = st[m].currentPos;
    return;
  }
  applyDir(m, positive);
  pulse(m);
  st[m].lastStepUs = now;

  // circular wrap
  int32_t spr = C->motor[m].stepsPerRev;
  if (C->motor[m].motionType == MOTION_CIRCULAR && spr > 0) {
    if (st[m].currentPos >= spr)  st[m].currentPos -= spr, st[m].targetPos -= spr;
    if (st[m].currentPos <= -spr) st[m].currentPos += spr, st[m].targetPos += spr;
  }
}

void MotorController::serviceHoming(uint8_t m, uint32_t now) {
  if ((uint32_t)(now - st[m].lastStepUs) < st[m].stepIntervalUs) return;
  MotorConfig& mc = C->motor[m];
  bool homeHit = readSensor(m, SENSOR_HOME);

  switch (homePhase[m]) {
    case 0: // fast seek toward home
      if (homeHit) {
        homePhase[m] = 1;
        st[m].backoffLeft = mc.backoffSteps;
        return;
      }
      applyDir(m, mc.homingDir > 0);
      pulse(m);
      break;
    case 1: // back off a fixed distance away from home
      applyDir(m, mc.homingDir < 0);     // opposite of seek
      pulse(m);
      if (--st[m].backoffLeft <= 0) {
        homePhase[m] = 2;
        uint16_t slow = mc.homingSpeed / 3;
        setSpeed(m, slow ? slow : 1);
      }
      break;
    case 2: // slow re-approach; zero on home edge
      if (homeHit) {
        st[m].currentPos = 0;
        st[m].targetPos  = 0;
        st[m].homed  = true;
        setSpeed(m, mc.maxSpeed);
        if (st[m].pendingSlotMove) {       // chained slot move after homing
          st[m].pendingSlotMove = false;
          moveTo(m, st[m].pendingOffset);  // sets ST_MOVING
        } else {
          st[m].status = ST_IDLE;
        }
        return;
      }
      applyDir(m, mc.homingDir > 0);
      pulse(m);
      break;
  }
  st[m].lastStepUs = now;
}

void MotorController::update() {
  uint32_t now = micros();
  for (uint8_t m = 0; m < NUM_MOTORS; m++) {
    if (st[m].status == ST_MOVING) serviceMove(m, now);
    else if (st[m].status == ST_HOMING) serviceHoming(m, now);
  }
}
