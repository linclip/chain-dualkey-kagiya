# Changelog

## v0.20.0 — BLE support

- BLE HID mode: flip the front switch to the left (BLE) position to use the DualKey wirelessly — keyboard, media keys and mouse, with all layers and assignments working as in USB mode
- Pairing: with no stored bond the device advertises for pairing (body LEDs blink blue); afterwards it reconnects to the bonded host automatically. Clear the bond by holding both body keys for 5 seconds in BLE mode, or from the config page
- Config page: new BLE section with the display-unit behaviour in BLE mode (off / layer digit only / always on), battery level with charging state, and a bond-clear button
- Battery level is reported to the host over BLE
- Fixed the body LED power drive: on battery power the LEDs were starved and showed dim red only

## v0.17.0 — First public release

Initial public release of Kagiya, a custom firmware for the M5Stack Chain DualKey.

- 4 layers (toggle / momentary / cycle, with a configurable cycle limit)
- Freely assignable actions for the body keys and every connected Chain unit, identified by hardware UID so assignments follow a unit wherever it is plugged in: ordinary keys with modifier combinations, media keys, mouse actions (click-and-hold and wheel) and layer actions
- Whole-setup rotation in 90° steps, triggered from the both-keys press or an assigned key, so the placement can be rotated without redoing per-unit orientation settings
- Supported units: Chain Key, Chain Encoder (the push button also detects double-click), Chain Joystick (key directions or mouse movement, switchable per layer), Chain Angle (brightness master or layer select), Chain RGB, Chain Mono and Unit Puzzle
- Display units (RGB / Mono / Puzzle) show the layer number in the layer colour and an animated 8×8 face that reacts to input
- Configuration from a browser over WebHID (Chrome / Edge), stored on the device itself
