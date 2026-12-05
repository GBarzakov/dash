# Vendored from https://github.com/ThiloZ/EDLSerial

Upstream: ThiloZ/EDLSerial (MIT License), vendored so `emuedl.ino` builds without a separate Library Manager install.

## Arduino IDE

Copy or symlink this `EDLSerial` folder into your Arduino sketchbook `libraries/` directory, e.g.:

```text
~/Arduino/libraries/EDLSerial
```

Then open `emuedl.ino` and compile for ESP32.

## PlatformIO

Add a local lib dependency pointing at this folder, or place it under `lib/EDLSerial`.
