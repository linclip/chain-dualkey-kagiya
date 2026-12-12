# Changelog

## v0.17.0 — First public release

Initial public release of Kagiya, a custom firmware for the M5Stack Chain DualKey.

- 4 layers (toggle / momentary / cycle, with a configurable cycle limit)
- Freely assignable actions for the body keys and every connected Chain unit, identified by hardware UID so assignments follow a unit wherever it is plugged in: ordinary keys with modifier combinations, media keys, mouse actions (click-and-hold and wheel) and layer actions
- Whole-setup rotation in 90° steps, triggered from the both-keys press or an assigned key, so the placement can be rotated without redoing per-unit orientation settings
- Supported units: Chain Key, Chain Encoder (the push button also detects double-click), Chain Joystick (key directions or mouse movement, switchable per layer), Chain Angle (brightness master or layer select), Chain RGB, Chain Mono and Unit Puzzle
- Display units (RGB / Mono / Puzzle) show the layer number in the layer colour and an animated 8×8 face that reacts to input
- Configuration from a browser over WebHID (Chrome / Edge), stored on the device itself
