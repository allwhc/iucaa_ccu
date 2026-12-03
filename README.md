# IUCAA IGO — Common Controller Unit (CCU)

Six-axis stepper motion controller for the IUCAA IGO calibration unit: filter wheels,
polarimeter half-wave plate, instrument-mode drive and calibration lamps.
Built around an **Arduino Mega 2560**, commanded over **RS232 and USB**.

## Contents

| Path | What |
|------|------|
| `index.html` | Web UI (**Common Controller Unit**) — deploy target for Netlify |
| `MotionController_UI.html` | Same UI (kept for reference; identical to `index.html`) |
| `firmware/MotionControllerFirmware/` | Arduino Mega 2560 firmware |
| `netlify.toml` | Netlify config (serves `index.html` at the site root) |

## Web UI

Open `index.html` in **Chrome / Edge / Opera** (desktop) — it uses the Web Serial API to
connect to the controller's COM port (USB or a USB-RS232 adapter).

Three screens:
- **Common Control Unit** (default): Instrument Mode (Polarimetry / Non-Polarimetry),
  Polarimeter HWP angle, CU Wheel 1 & 2 filters, and lamps. Named positions only, with a
  loading/progress overlay during motion when *Feedback mode* is on.
- **Board Test**: per-motor jog / go-to / zero / home, limit & sensor display, raw relays,
  LED / ping, live command log (savable).
- **Assignment / Setup**: motor roles, motion type, mode-limit mapping, HWP angles and filter
  names + step offsets (jog + **Capture** to teach), relay→lamp names, feedback toggle.
  "Push offsets → EEPROM" stores positions on the board.

> Web Serial requires a Chromium browser over `https://` (Netlify provides this) or `file://`.

## Firmware

Command interface: framed ASCII with XOR checksum + sequence ACK/NAK, over Serial1 (RS232)
and Serial0 (USB) simultaneously.

```bash
# Compile
arduino-cli compile --fqbn arduino:avr:mega:cpu=atmega2560 firmware/MotionControllerFirmware

# Upload (replace COMx)
arduino-cli upload -p COMx --fqbn arduino:avr:mega:cpu=atmega2560 firmware/MotionControllerFirmware
```

## Deploy on Netlify

Point Netlify at this repo's `main` branch. No build step — it serves `index.html` at the root.

## Authors

Vishal Jain · Pravin Chordia · Kalpesh Chillal — IUCAA
