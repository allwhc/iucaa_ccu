#pragma once
#include "Config.h"

// Non-blocking stepper control for all NUM_MOTORS axes.
class MotorController {
public:
  void begin(SystemConfig* cfg);

  // -- driver enable --
  void enable(uint8_t m);
  void disable(uint8_t m);
  void disableAll();

  // -- sensor power --
  void setSensorPower(uint8_t m, bool on);

  // -- motion --
  void moveTo(uint8_t m, int32_t absPos);
  void moveRel(uint8_t m, int32_t delta);
  void zero(uint8_t m);          // define current position as 0 (no motion)
  void stop(uint8_t m);          // graceful stop at next step
  void emergencyStopAll();       // stop + disable all drivers
  void startHoming(uint8_t m);
  // Re-home, then automatically move to an absolute step offset from Home.
  // This is the "select named position" primitive (filters / HWP angles).
  void gotoSlotOffset(uint8_t m, int32_t offset);

  // -- queries --
  bool     readSensor(uint8_t m, uint8_t which);   // logical (true=triggered)
  uint8_t  sensorBits(uint8_t m);                  // b0=L1 b1=L2 b2=HOME
  int32_t  position(uint8_t m)   { return st[m].currentPos; }
  MotorStatus status(uint8_t m)  { return st[m].status; }
  bool     isMoving(uint8_t m)   { return st[m].status == ST_MOVING ||
                                          st[m].status == ST_HOMING; }
  MotorState& state(uint8_t m)   { return st[m]; }

  // call as often as possible from loop()
  void update();

private:
  SystemConfig* C = nullptr;
  MotorState    st[NUM_MOTORS];

  void   applyDir(uint8_t m, bool positive);
  void   pulse(uint8_t m);
  void   setSpeed(uint8_t m, uint16_t sps);
  bool   limitBlocksMotion(uint8_t m, bool movingPositive);
  void   serviceMove(uint8_t m, uint32_t now);
  void   serviceHoming(uint8_t m, uint32_t now);

  // homing sub-phase
  uint8_t homePhase[NUM_MOTORS];   // 0 seek, 1 backoff, 2 reapproach, 3 done
};
