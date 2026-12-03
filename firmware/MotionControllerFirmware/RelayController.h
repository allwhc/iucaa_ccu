#pragma once
#include "Config.h"

// 6 relays, each driven through a TLP127 opto. Active level per RELAY_ACTIVE_HIGH.
class RelayController {
public:
  void begin() {
    for (uint8_t r = 0; r < NUM_MOTORS; r++) {
      pinMode(RELAY_PIN[r], OUTPUT);
      set(r, false);                 // safe default: all off
    }
  }
  void set(uint8_t r, bool on) {
    if (r >= NUM_MOTORS) return;
    bool level = RELAY_ACTIVE_HIGH ? on : !on;
    digitalWrite(RELAY_PIN[r], level ? HIGH : LOW);
    stateBits = on ? (stateBits | (1 << r)) : (stateBits & ~(1 << r));
  }
  bool get(uint8_t r) { return (r < NUM_MOTORS) && (stateBits & (1 << r)); }
  void allOff() { for (uint8_t r=0;r<NUM_MOTORS;r++) set(r,false); }
  uint8_t bits() { return stateBits; }
private:
  uint8_t stateBits = 0;
};
