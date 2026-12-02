#pragma once
// ============================================================================
//  IUCAA / WALOP Motion Controller  -  PinConfiguration.h
//  Verified from Controller_2026-11-18.net + schematic (page 1 pad decode).
//  Arduino Mega 2560.  DO NOT guess these values - they are extracted.
// ============================================================================
#include <Arduino.h>

#define NUM_MOTORS 6

// ---- TMC2208 control (STEP/DIR/EN) : direct Arduino -> driver ----
static const uint8_t STEP_PIN[NUM_MOTORS] = { 22, 23, 24, 25, 26, 27 };
static const uint8_t DIR_PIN [NUM_MOTORS] = { 28, 29, 30, 31, 32, 33 };
static const uint8_t EN_PIN  [NUM_MOTORS] = { 34, 35, 36, 37, 38, 39 };

// ---- Sensors per motor: index 0=Limit1, 1=Limit2, 2=Home ----
//  Read DIRECTLY off the sensor net (the 74LS07 only drives indicator LEDs).
static const uint8_t SENSOR_PIN[NUM_MOTORS][3] = {
  { 40, 41, 42 },   // M1
  { 43, 44, 45 },   // M2
  { 46, 47, 48 },   // M3
  { 49, A1, A2 },   // M4
  { A3, A4, A5 },   // M5
  { A6, A7, A8 },   // M6
};
#define SENSOR_LIMIT1 0
#define SENSOR_LIMIT2 1
#define SENSOR_HOME   2

// ---- Per-motor sensor-power enable (BC846B -> Si2323DS P-MOSFET -> +5V) ----
static const uint8_t SENSOR_PWR_PIN[NUM_MOTORS] = { A9, A10, A11, A12, A13, A14 };

// ---- Relay outputs (Arduino -> TLP127 opto -> relay coil) ----
//  RLY1..RLY5 switch 230VAC Lamp1..Lamp5 on the U2 connector (U2 pins 1..10).
//  RLY6 switches the 5VDC LED indicator (L6_LED, U2 pin 11 / DB9 U3-3).
//  index:   0=RLY1/Lamp1 .. 4=RLY5/Lamp5, 5=RLY6/LED
static const uint8_t RELAY_PIN[NUM_MOTORS] = { 7, 6, 5, 4, 3, 2 };

// ---- On-board status LED (Mega built-in LED on D13) ----
//  D13 is only routed to spare header P1-6 on this PCB (no load) -> safe to use
//  as a heartbeat / connectivity test indicator.
#define STATUS_LED_PIN 13

// ---- Command UART ----
#define CMD_SERIAL   Serial1      // TX1=D18, RX1=D19  (RS232 / DB9 path)
#define USB_SERIAL   Serial       // USB debug / secondary command path
#define CMD_BAUD     115200UL

// ---- Default polarities (confirm on bench, then lock) ----
#define EN_ACTIVE_LOW          true   // TMC2208 EN pin is active-LOW
#define LIMIT_ACTIVE_LOW       true   // opto-interrupter default; tune per unit
#define RELAY_ACTIVE_HIGH      true
#define SENSORPWR_ACTIVE_HIGH  true
