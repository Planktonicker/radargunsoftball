## 🥎 DIY Softball Radar Speed Gun

A handheld, battery-powered radar speed gun for tracking pitch and exit velocity, built from scratch on cheap hardware and a 24GHz Doppler radar module.

### What it is

A "Cheap Yellow Display" ESP32 board (CYD ESP32-2432S028R — ESP32 + 320×240 touchscreen + speaker, all in one) reads speed data from a TR21M 24GHz Doppler radar module over UART, and turns it into a calibrated, voice-announced, session-tracked speed gun. No laptop, no external receiver — point it, throw, hear the number.

### Hardware

- **CYD ESP32-2432S028R** — display, touch, speaker, microSD
- **TR21M/HLK-LD2415H 24G 24GHz radar module** — outputs calibrated speed (mph/km/h) over a clean UART text protocol
- 18650 battery + boost converter, in a custom 3D-printed enclosure

### Features

- **Live capture with peak-hold**: opens a window on the first valid reading and keeps the *highest* speed seen — so a fast bat/ball speed correctly wins over a slower preceding pitch in the same swing
- **Calibration menu**: speed offset, radar sensitivity, pitch-angle compensation, min-speed gate, adjustable peak window, cooldown — all pushed live to the radar module where applicable
- **Radar read-back**: query the module's actual stored settings and see them decoded on-screen, to catch any mismatch between what you set and what's really configured
- **Aim Assist mode**: a live raw-speed readout (bypassing all filtering) for sweeping the gun to find the radar's true boresight before a session
- **Sessions**: top hits per session, stored to flash/SD, with history and export
- **Companion phone web app**: connects over WiFi AP, mirrors live readings, calibration, aim assist, and session export/recording — no app install, just a browser

### What I've learned building this

This project turned out to be as much an RF/antenna problem as a firmware one. The TR21M's beam is narrow (~±20°/±8° 3dB), so a thrown ball — in the beam for tens of milliseconds — is easy to miss on geometry alone, no software can recover a frame the radar never produced. The fixes that actually moved the needle were aiming down the ball's flight line rather than across it, working at a 3–8m sweet spot (close enough for signal, far enough for dwell time), and mounting the module transverse to widen the vertical beam for arcing hits. Cheaper wide-beam radar alternatives exist, but trade away the clean calibrated UART output and pick up indoor clutter — not worth it for this build.

**Status:** actively developed, field-testing in progress.
