// ============================================================================
//  IUCAA / WALOP Motion Controller  -  Arduino Mega 2560 firmware
//  6 stepper axes (TMC2208) + 3 opto-interrupter sensors each + sensor power
//  switching + 6 relays (via TLP127) + RS232/USB command protocol + EEPROM.
//
//  Pin assignments are VERIFIED from Controller_2026-11-18.net and the
//  schematic. See PinConfiguration.h.
//
//  Command port : Serial1 (RS232/DB9, 115200 8N1)  -- also mirrored on USB.
// ============================================================================
#include "Config.h"
#include "Storage.h"
#include "MotorController.h"
#include "RelayController.h"
#include "SerialProtocol.h"

SystemConfig    gCfg;
MotorController motors;
RelayController relays;
SerialProtocol  proto;

// ---- Status LED (D13) : 0=off, 1=on, 2=blink (heartbeat) ----
uint8_t  gLedMode = 2;              // default heartbeat so a bare board shows life
void setLedMode(uint8_t m){ gLedMode = m; }
uint8_t  getLedMode(){ return gLedMode; }
void serviceLed(){
  static uint32_t t=0; static bool s=false;
  if(gLedMode==0){ digitalWrite(STATUS_LED_PIN,LOW); return; }
  if(gLedMode==1){ digitalWrite(STATUS_LED_PIN,HIGH); return; }
  uint32_t now=millis();
  if(now-t>=500){ t=now; s=!s; digitalWrite(STATUS_LED_PIN,s?HIGH:LOW); }  // blink ~1Hz
}

// edge-detect sensor/limit events for async reporting
uint8_t  lastSens[NUM_MOTORS];
MotorStatus lastStat[NUM_MOTORS];

void setup() {
  USB_SERIAL.begin(CMD_BAUD);
  Storage::load(gCfg);                 // loads defaults+saves if EEPROM blank
  CMD_SERIAL.begin(gCfg.baud ? gCfg.baud : CMD_BAUD);

  pinMode(STATUS_LED_PIN, OUTPUT);
  relays.begin();
  motors.begin(&gCfg);
  proto.begin(&CMD_SERIAL, &USB_SERIAL, &motors, &relays, &gCfg);

  for (uint8_t m=0;m<NUM_MOTORS;m++){ lastSens[m]=0; lastStat[m]=ST_DISABLED; }

  proto.emit(F("EVT,BOOT,IUCAA-WALOP-MC,v1"));

  if (gCfg.autoHomeOnBoot)
    for (uint8_t m=0;m<NUM_MOTORS;m++) motors.startHoming(m);
}

void loop() {
  motors.update();      // highest priority: keep steps flowing
  proto.poll();         // handle incoming commands
  serviceLed();         // status/heartbeat LED on D13
  reportEvents();       // async EVT lines on change
}

void reportEvents() {
  static uint32_t lastScan = 0;
  uint32_t now = millis();
  if (now - lastScan < 20) return;     // ~50 Hz event scan
  lastScan = now;

  for (uint8_t m=0;m<NUM_MOTORS;m++) {
    // status transitions
    MotorStatus s = motors.status(m);
    if (s != lastStat[m]) {
      if (s == ST_LIMIT)  proto.emit(String("EVT,LIMIT,")+(m+1)+","+motors.position(m));
      if (s == ST_IDLE && lastStat[m]==ST_HOMING)
                           proto.emit(String("EVT,HOMED,")+(m+1));
      if (s == ST_IDLE && lastStat[m]==ST_MOVING)
                           proto.emit(String("EVT,DONE,")+(m+1)+","+motors.position(m));
      if (s == ST_FAULT)   proto.emit(String("EVT,FAULT,")+(m+1));
      lastStat[m]=s;
    }
    // sensor transitions (only when sensors powered, to avoid noise)
    if (motors.state(m).sensorPowered) {
      uint8_t b = motors.sensorBits(m);
      if (b != lastSens[m]) {
        proto.emit(String("EVT,SENS,")+(m+1)+","+((b&USE_L1)?1:0)+","+((b&USE_L2)?1:0)+","+((b&USE_HOME)?1:0));
        lastSens[m]=b;
      }
    }
  }
}
