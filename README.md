## ESP32 Bluetooth Mouse

A tilt-controlled Bluetooth HID mouse built on the ESP32C3, using the
ICM-42670-P IMU to translate board inclination into cursor movement over BLE
— including multi-level acceleration based on tilt magnitude.

**Stack:** ESP-IDF · C++ · I2C (IMU) · Bluetooth HID · FreeRTOS

### Overview

Reads accelerometer/gyroscope data from the ICM-42670-P over I2C, classifies
board tilt into directional and magnitude bands, and drives a standard
Bluetooth HID mouse profile so the board pairs with and controls any
Bluetooth host (tested against a Raspberry Pi) like a normal wireless mouse.

### Highlights

- **IMU-based orientation sensing** — reads tilt from the ICM-42670-P and
  classifies it into UP/DOWN and LEFT/RIGHT components, with both axes
  reported simultaneously when the board is tilted diagonally
- **BLE HID mouse device** — built on the ESP-IDF Bluetooth HID example,
  repurposed from a media-control demo into a functional pointing device that
  pairs with and is recognized as a mouse by a host machine
- **Tiered acceleration** — inclination is bucketed into multiple intensity
  levels (e.g. a slight tilt vs. a full tilt), each mapped to a different
  cursor speed, so small movements are precise and large tilts move the
  cursor faster
- **Real-time direction logging** — live UP/DOWN/LEFT/RIGHT state streamed to
  the terminal for debugging and demoing without a host connection

### How it works

The IMU is polled continuously to determine the board's current orientation.
Each axis is evaluated independently, so a diagonal tilt reports both a
vertical and a horizontal component at once rather than forcing a single
direction.

Rather than a simple on/off tilt detection, the magnitude of the inclination
is bucketed into discrete levels — a slight tilt registers as a low-speed
movement, while a more extreme tilt registers as a high-speed one. This
tiered mapping gives the mouse a basic acceleration curve: small, deliberate
tilts produce fine cursor control, while larger tilts move the cursor faster
across the screen, similar to how a trackpad or joystick ramps sensitivity
with input intensity.

The resulting movement deltas are packaged as standard Bluetooth HID mouse
reports and transmitted over BLE. Because the board presents itself as a
standard HID mouse device, it pairs with and is recognized natively by any
Bluetooth host — no custom driver or host-side software required.
