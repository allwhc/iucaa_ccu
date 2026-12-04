#pragma once
#include <Arduino.h>
#include "PinConfiguration.h"

// ---- Motion type ----
enum MotionType : uint8_t { MOTION_LINEAR = 0, MOTION_CIRCULAR = 1 };

// ---- Which sensors a given axis actually uses ----
//  Linear axes often use the two end limits (+ optional home);
//  circular axes may use only a home index. Mask bits: b0=L1, b1=L2, b2=HOME.
#define USE_L1   0x01
#define USE_L2   0x02
#define USE_HOME 0x04

// ---- Motor state machine ----
enum MotorStatus : uint8_t {
  ST_DISABLED = 0, ST_IDLE, ST_MOVING, ST_HOMING, ST_LIMIT, ST_FAULT
};

// Persisted per-motor configuration (stored in EEPROM)
struct MotorConfig {
  bool     directionInverted;
  bool     enableActiveLow;
  bool     limitActiveLow;
  bool     sensorPwrActiveHigh;
  uint8_t  motionType;        // MotionType
  uint8_t  sensorMask;        // which of the 3 sensors are fitted/used
  uint16_t maxSpeed;          // steps/s
  uint16_t homingSpeed;       // steps/s
  uint16_t acceleration;      // steps/s^2 (reserved for profile use)
  int32_t  backoffSteps;      // steps to back off after hitting home
  int8_t   homingDir;         // +1 or -1
  int32_t  stepsPerRev;       // for circular wrap (0 = ignore)
};

// Live per-motor state (not persisted)
struct MotorState {
  volatile int32_t currentPos;
  int32_t  targetPos;
  uint16_t speed;             // current steps/s
  bool     dirPositive;
  MotorStatus status;
  bool     homed;
  bool     sensorPowered;
  uint32_t stepIntervalUs;
  uint32_t lastStepUs;
  int32_t  backoffLeft;       // remaining backoff steps during homing
  bool     pendingSlotMove;   // after homing, auto-GOTO pendingOffset
  int32_t  pendingOffset;     // target step offset for the pending slot move
};

#define NUM_SLOTS 8                 // named positions per motor (filters/HWP angles)
#define LAMP_NAME_LEN 16            // max chars (incl. NUL) per lamp name

// System-wide persisted config
struct SystemConfig {
  uint32_t magic;             // validity marker
  uint32_t baud;
  bool     limitMonitoring;
  bool     autoHomeOnBoot;
  MotorConfig motor[NUM_MOTORS];
  int32_t  slotOffset[NUM_MOTORS][NUM_SLOTS];  // step offset from Home per slot
  char     lampName[NUM_MOTORS][LAMP_NAME_LEN]; // operator names for the 6 relays/lamps
};

#define CONFIG_MAGIC  0x574C5033UL   // 'WLP3' (bumped: added lampName[][])
