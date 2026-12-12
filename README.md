# Kagiya — Chain DualKey Custom Firmware

Custom firmware for the M5Stack Chain DualKey. It turns the DualKey and its connected Chain units into a freely assignable macropad (macro keypad / one-handed keypad) for shortcuts and media control.

With the official firmware, units chained to the DualKey can only be assigned preset key combinations — a plain letter key such as A–Z, or an arbitrary combination with modifier keys, cannot be assigned. Kagiya lets you assign any key, media key, mouse action or layer action to the body keys and to every connected Chain unit. Configuration is done from a browser over WebHID and is stored on the device.

[Japanese README](README.ja.md)

![Kagiya with Chain units and the configuration page](docs/Kagiya-dualkey.jpg)

## Features

- 4 layers (toggle / momentary / cycle, with a configurable cycle limit)
- Assignable actions: ordinary keys (with modifier combinations), media keys, mouse (click-and-hold, wheel), and layer actions
- Units are identified by their hardware UID, so assignments follow a unit wherever it is plugged in
- Supported units: Chain Key / Chain Encoder / Chain Joystick / Chain Angle / Chain RGB / Chain Mono / Unit Puzzle
- Chain Angle can take a role: brightness master or layer select
- Display units (RGB / Mono / Puzzle) show the layer number and an 8×8 face
- LED brightness (body / units / displays) is adjustable from the config page
- The config page switches between Japanese and English

## Orientation

The DualKey is meant to be used with the front slide switch facing **toward you** and the USB connector at the **back**. Each unit's orientation setting (0° / 90° / 180° / 270°) is specified as a rotation relative to this standard placement.

## Requirements

- M5Stack Chain DualKey
- Chrome or Edge (WebHID is required)
- USB cable

## Installation

Flash it with M5Burner: search for "Kagiya" in the firmware list (Chain DualKey).

From a development environment, build and flash it as a PlatformIO project (see platformio.ini).

If a flash does not go through, hold the body Key1 while connecting USB to boot into download mode (Key1 is wired to the ESP32-S3 BOOT pin).
If the DualKey is already running, hold both body keys for 3 seconds to enter download mode without unplugging USB (this still works even if simultaneous-press layer cycling is turned off in settings).

## Configuration

Open the config page in Chrome / Edge and choose the DualKey from "Connect".

- Hosted page: https://linclip.github.io/chain-dualkey-kagiya/
- Or download index.html from this repository and open it

## Note: Connecting a Unit Puzzle

The Unit Puzzle is a display-only unit and does not speak the Chain bus protocol. Nothing else can be connected to the bus a Puzzle is plugged into (either the left or the right bus is fine); the other bus works as usual. The connection is detected at boot, so plug the Puzzle in before powering the DualKey on.

## Note: Chain Angle and volume

A Chain Angle would make a natural volume knob, but USB HID volume control only offers relative "up / down" steps — there is no way to set an absolute volume level, so a knob angle cannot be mapped to a volume. Kagiya instead gives the Angle two roles: brightness master and layer select. For volume, assign "Volume ±" to a Chain Encoder's rotation.

## License

MIT License
