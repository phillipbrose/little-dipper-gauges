# Little Dipper Gauges (Philia)

This is the software for the engine and tank gauges on my boat, Little Dipper. The phone app is called Philia. It is a web page served by an ESP32-S3 over the board’s own Wi-Fi access point.

The later sketch in this repository — `LittleDipperGauges/LittleDipperGauges.ino` — is the version that works. I am still refining it, and not every gauge is perfect yet. The earlier Raspberry Pi Pico and ESPHome attempts did not work. I am keeping those files here only as history.

A full list of the boards, senders, modules, pin map, and software I used or discussed is in [HARDWARE.md](HARDWARE.md). Wiring diagrams and a pin table drawn from the sketch are in [WIRING.md](WIRING.md).

## What the working sketch does

It runs on a Lonely Binary ESP32-S3 Gold (N16R8). In the Arduino IDE, set the board to ESP32S3 Dev Module, with OPI PSRAM, 16MB flash, QIO 80MHz, USB Mode “Hardware CDC and JTAG,” and use the `partitions.csv` in that folder (16M flash, 3MB APP / 9.9MB FATFS, with OTA slots).

The board starts its own access point. After you join it, open http://gauges, http://gauges.local, or http://192.168.4.1. The Philia interface has three bottom tabs: Gauges, Diagnostics, and Settings.

On Gauges you get Faria-style analog faces for the tachometer, engine temperature, oil pressure, left and right fuel (analog and digital), and battery volts. There is also a night-dim mode.

Diagnostics has charts and readouts for fuel vs. RPM, temperature and oil over time, temperature and oil vs. RPM, an oil envelope, fuel use, left/right fuel split, warm-up, alarm history, battery, and the current session.

Settings covers calibration (including Faria match points), alarm setpoints, engine hours and oil-change interval, optional email and text alerts, joining a 2.4 GHz home or hotspot network, firmware upload and OTA, and OpenCPN over UDP port 10110 (NMEA 0183).

## Before you flash

This copy has no real passwords in it. Set them before you load the sketch.

1. In `LittleDipperGauges.ino`, set `AP_PASS` to the Wi-Fi password for the access point, and set `OTA_PASS` to the password for network firmware updates.
2. The default access-point name is `LittleDipper` (`boatName`). You can change it in the sketch or later in Settings.
3. Load the sketch over UART the first time. After that you can update from Settings → Firmware upload, or from the Arduino IDE Network Port, using the OTA password you set in `OTA_PASS`.

## Earlier iterations (these did not work)

`earlier-iterations/pico/` holds MicroPython experiments from before the working sketch: a time-of-flight distance script (`main.py`), ultrasonic tank-level scripts (`distance.py` and `distance_ai_web.py`), and a simple fuel-level web page (`fuel_tank_web.py`). Those attempts did not work. The PiicoDev libraries used by `main.py` are not in this repository; they come from Core Electronics’ PiicoDev.

`earlier-iterations/pico/from-grok/` holds additional Pico W scripts I saved from those earlier conversations (a combined gauge dashboard, a Holley fuel-level page, and a tachometer with an OLED). Those attempts did not work either. Set any Wi-Fi name and password in those files to your own values before running them.

`earlier-iterations/esphome/gaugebox.yaml` is an earlier ESPHome config for a “gaugebox” (temperature in the box, tachometer, and engine hours). That attempt did not work either. Put your Wi-Fi name and password in ESPHome’s `secrets.yaml` as `wifi_ssid` and `wifi_password`, and replace the Dallas sensor address placeholder with your sensor’s ROM address.

## Credit

I built this with help from Grok.
