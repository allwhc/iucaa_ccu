#pragma once
#include <EEPROM.h>
#include "Config.h"

// The Mega has no NVS; we use the on-chip 4KB EEPROM as the persistence store.
namespace Storage {

  inline void loadDefaults(SystemConfig& c) {
    c.magic = CONFIG_MAGIC;
    c.baud  = CMD_BAUD;
    c.limitMonitoring = true;
    c.autoHomeOnBoot  = false;
    for (uint8_t m = 0; m < NUM_MOTORS; m++) {
      MotorConfig& mc = c.motor[m];
      mc.directionInverted   = false;
      mc.enableActiveLow     = EN_ACTIVE_LOW;
      mc.limitActiveLow      = LIMIT_ACTIVE_LOW;
      mc.sensorPwrActiveHigh = SENSORPWR_ACTIVE_HIGH;
      mc.motionType          = MOTION_LINEAR;
      mc.sensorMask          = USE_L1 | USE_L2 | USE_HOME;
      mc.maxSpeed            = 1200;
      mc.homingSpeed         = 600;
      mc.acceleration        = 2000;
      mc.backoffSteps        = 200;
      mc.homingDir           = -1;
      mc.stepsPerRev         = 0;
      for (uint8_t s = 0; s < NUM_SLOTS; s++) c.slotOffset[m][s] = 0;
    }
    static const char* defLamp[NUM_MOTORS] =
      { "zinc", "neon", "helium", "copper", "halogen", "led" };
    for (uint8_t m = 0; m < NUM_MOTORS; m++) {
      strncpy(c.lampName[m], defLamp[m], LAMP_NAME_LEN - 1);
      c.lampName[m][LAMP_NAME_LEN - 1] = '\0';
    }
  }

  inline void save(const SystemConfig& c) {
    EEPROM.put(0, c);
  }

  inline bool load(SystemConfig& c) {
    EEPROM.get(0, c);
    if (c.magic != CONFIG_MAGIC) {
      loadDefaults(c);
      save(c);
      return false;      // was invalid -> defaults written
    }
    return true;
  }
}
