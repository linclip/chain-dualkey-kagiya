# Kagiya — Chain DualKey Custom Firmware

Custom firmware for the M5Stack Chain DualKey. It turns the DualKey and its connected Chain modules into a freely assignable macropad (macro keypad / one-handed keypad) for shortcuts and media control.

With the official firmware, modules chained to the DualKey can only be assigned preset key combinations — a plain letter key such as A–Z, or an arbitrary combination with modifier keys, cannot be assigned. Kagiya lets you assign any key, media key, mouse action or layer action to the body keys and to every connected Chain module. Configuration is done from a browser over WebHID and is stored on the device: just plug in a USB cable and open the page, with no Wi-Fi connection or app installation needed (the official firmware requires joining the device's Wi-Fi access point to change settings).

[Japanese README](README.ja.md)

![Kagiya with Chain modules and the configuration page](docs/Kagiya-dualkey.jpg)

## Features

- 4 layers (toggle / momentary / cycle, with a configurable cycle limit)
- BLE wireless mode (front switch): keyboard, media keys and mouse over Bluetooth LE, reconnecting automatically to the bonded host
- Assignable actions: ordinary keys (with modifier combinations), media keys, mouse (click-and-hold, wheel), and layer actions
- Whole-setup rotation in 90° steps, from the both-keys press or an assigned key
- Chain Encoder push detects double-click, assignable separately from the single push
- Modules are identified by their hardware UID, so assignments follow a module wherever it is plugged in
- Supported modules: Chain Key / Chain Encoder / Chain Joystick / Chain Angle / Chain RGB / Chain Mono / Unit Puzzle
- Chain Angle can take a role: brightness master or layer select
- Display modules (RGB / Mono / Puzzle) show the layer number and an 8×8 face
- LED brightness (body / modules / displays) is adjustable from the config page
- The config page switches between Japanese and English

## Orientation

The DualKey is meant to be used with the front slide switch facing **toward you** and the USB connector at the **back**. Each module's orientation setting (0° / 90° / 180° / 270°) is specified as a rotation relative to this standard placement.

## BLE mode

The front slide switch selects the mode: the **left end is BLE**, and the middle and right end (WIFI) are USB. The middle position also disconnects the battery, so the device runs on USB power only there; use it while charging and for everyday USB use to be kind to the battery. Flipping the switch restarts the device into the selected mode.

Pairing: with no stored bond, the body LEDs blink blue and the device appears as "Kagiya" in the host's Bluetooth settings. After pairing, it reconnects automatically whenever it is switched to BLE. To pair with a different host, clear the bond first by holding both body keys for 5 seconds in BLE mode, or with the button on the config page (which takes effect on the next BLE boot).

In BLE mode the input-module LEDs stay off and only the body LEDs show the layer colour. Display modules can be set to off, layer-digit only (the default), or always on, from the config page. The battery level is reported to the host. Configuration itself is done over USB.

## Requirements

- M5Stack Chain DualKey
- Chrome or Edge (WebHID is required)
- USB cable

## Installation

Flash it with M5Burner: search for "Kagiya" in the firmware list (Chain DualKey). Note that writing with M5Burner resets the stored settings and BLE pairing; updating with PlatformIO keeps them.

From a development environment, build and flash it as a PlatformIO project (see platformio.ini).

If a flash does not go through, hold the body Key1 while connecting USB to boot into download mode (Key1 is wired to the ESP32-S3 BOOT pin).
If the DualKey is already running, hold both body keys for 3 seconds to enter download mode without unplugging USB (USB mode only; this still works even if simultaneous-press layer cycling is turned off in settings).

## Configuration

Open the config page in Chrome / Edge and choose the DualKey from "Connect".

- Hosted page: https://linclip.github.io/chain-dualkey-kagiya/
- Or download index.html from this repository and open it

## Note: Connecting a Unit Puzzle

The Unit Puzzle is a display-only module and does not speak the Chain bus protocol. Nothing else can be connected to the bus a Puzzle is plugged into (either the left or the right bus is fine); the other bus works as usual. The connection is detected at boot, so plug the Puzzle in before powering the DualKey on.

## Note: Chain Angle and volume

A Chain Angle would make a natural volume knob, but USB HID volume control only offers relative "up / down" steps — there is no way to set an absolute volume level, so a knob angle cannot be mapped to a volume. Kagiya instead gives the Angle two roles: brightness master and layer select. For volume, assign "Volume ±" to a Chain Encoder's rotation.

## License

MIT License
