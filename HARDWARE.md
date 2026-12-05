# Hardware and software

This is the hardware and software I used, or discussed, while building the gauges on my boat, Little Dipper. The phone app is called Philia. I built this with help from Grok.

The later build — a Lonely Binary ESP32-S3 Gold (N16R8) serving the Philia web page — is the version that works. I am still refining it, and not every gauge is perfect yet. The earlier Raspberry Pi Pico W attempts did not work. I am keeping notes on those below as history.

Some items were only planned or suggested in those conversations. I mark those as planned. Pin numbers also shifted as the build went along, so treat the working sketch in this repository as the authority for what is actually flashed.

I have left out Wi-Fi names, passwords, and other personal details.

## Current build (Little Dipper / Philia, ESP32-S3)

### Boards and modules

My first board was a classic ESP32 “ESP-32D” / ESP32-DevKitC clone, 30-pin, seated in a 38-pin ESP32-DevKitC screw-terminal breakout hat. It went into a brownout boot loop, and a close-up showed a 5 V burn. I scrapped that board.

The board I use now is a Lonely Binary Gold Edition ESP32-S3-WROOM-1U (N16R8: 16 MB flash and 8 MB PSRAM). It has two USB-C ports (one labeled UART, one labeled USB), a U.FL / IPEX antenna connector, 5 V and GND pins, and a lever-style screw “hat.” It has no separate on-board temperature probe, only the chip’s own die sensor.

Other modules I used or discussed for this build:

- Stemedu “little blue” 0–25 V voltage-sensor boards (a 30 kΩ + 7.5 kΩ divider, divide-by-5, screw terminals and a header marked S / − / +). I bought a pack and used one board per analog signal (temperature, oil, left fuel, right fuel).
- A PC817 optocoupler isolator module for the tach signal (INPUT + from the tach, OUT to the S3).
- CANABLOX boards with ADS1115 ADCs over I2C (the listing I was looking at covered addresses 0x48–0x4A, 12 channels, with a short JST-SH / Qwiic-style cable). This was part of the design discussion; the analog senders I actually wired in the later part of the same build went through the Stemedu divider boards.
- INA219 DC current-monitor modules (0.1 Ω shunt, 0–26 V, 3.2 A). I concluded they are not the right parts for oil or fuel level. A later plan was to use them on the bilge pumps (planned).
- A suggested DC 0–25 V sensor, INA219 / INA226, or DFRobot Gravity analog divider if the volts reading was jumpy, along with a common-ground check and a fused sense lead.

The Lonely Binary Gold board also has a WS2812-style RGB LED on GPIO 2 and a red power LED.

### Senders and sensors

These are on the boat, or were discussed as part of this build:

- The existing Faria gauges at the helm: RPM ×100 tachometer, temperature, oil pressure, and two fuel gauges. The sender terminal on those gauges is stamped S / SIG / SEND.
- Engine water-temperature and oil-pressure senders, tapped in parallel with the Faria gauges. The conversations also refer to Faria-style senders and a Faria water-temp sender.
- Holley fuel-level units on the house bank (Holley Easy Level / Holley-style tank senders). Signal wires: white “GAS L” (left) and white/red “GAS R” (right); red is power, black is ground. The Holley curve I was working with is about 2.7 V empty to 0.63 V full.
- Tach pulse through the PC817 isolator. I set pulses-per-revolution in the sketch (I tried 5, then 4 so idle would better match the Faria). I was also advised to buy a laser tachometer as a true shaft-speed reference (planned). The Faria tach has a pole/cylinder switch on the back.

Planned, not part of the working gauge set yet:

- XKC-Y25-NPN stick-on liquid sensors (black-water high, fresh-water low, diesel low).
- A sealed marine bilge float switch.
- A DS18B20 temperature-probe pack (1-Wire), including a later plan for a waterproof probe on the water heater.
- Start-battery and house-battery voltage sense, and a leftover 25 V module for a water-tank reading.

### Pin map

These are the pin numbers from my Grok notes for the Lonely Binary S3. I changed some of them later in the working sketch (for example the temperature input, because the hat has no GPIO 4), so treat the sketch as the authority for what is flashed.

From the later map in those notes:

- GPIO 4 — temperature sender, after the divider (later moved in the sketch)
- GPIO 5 — oil sender, after the divider
- GPIO 6 — tach, from the isolator OUT (jumpers: 3.3 V, GND, and GPIO 6)
- GPIO 7 — left fuel (GAS L)
- GPIO 10 — right fuel (GAS R); this was moved off GPIO 8
- GPIO 8 and 9 — left unused in that map

On the classic ESP32 I had first used GPIO 34 and 35 for temperature and oil. Those are not usable the same way on the S3 (GPIO 35 / 36 / 37 are tied up with the octal PSRAM).

Further / planned assignments from the same conversations (some of these reuse pins already listed above, so they are a later plan, not a second official map):

- GPIO 8 — water tank (planned), leftover 25 V module
- GPIO 9 — water-heater DS18B20, with a 4.7 kΩ pull-up to 3.3 V (planned)
- GPIO 13 / 14 — I2C for INA219 modules (bilge pumps, planned)
- Engine-board plan: XKC black / fresh / diesel on GPIO 11 / 12 / 13, bilge float on 14, DS18B20 on 4 or 11, start-battery ADC on 1, house-battery ADC on 2 (planned)
- Helm-board plan: tank switches on 12, 13, 14, and 18; DS18B20 on 11 (planned)
- CANABLOX plan: SDA on GPIO 16, SCL on GPIO 17, VDD to 3.3 V, GND to GND

### Dividers and passives

- Oil / temp / fuel divider discussed as 20 kΩ series + 10 kΩ to ground + 0.1 µF ceramic at the pin (a 3:1 divider, so 10 V at the sender becomes 3.3 V). A 33 kΩ / 10 kΩ pair was suggested as a better fit for the Holley. If the signal stays under 3 V, a filter only (10 kΩ + 0.1 µF to ground) was suggested.
- The Stemedu 0–25 V boards are a 30 kΩ + 7.5 kΩ pack (divide by 5). The sketch multiplies the reading by 5. Optional 0.1 µF or 1 µF caps across S and ground.
- 100 nF (and in places 100 nF or 22 pF was asked about) on analog lines; 100–470 µF electrolytic across 5 V and ground for Wi-Fi current spikes.
- 4.7 kΩ pull-ups (or the pin’s internal pull-up); 10 kΩ pull-up for NPN probes.
- A 2–3 A fuse on the Holley red lead at the battery.

### Power

- A 12 V to 5 V USB-C adapter, at least 2 A, fused.
- One 5 V source only: either the 5 V pin from a Wago or USB, never both at once. On the boat I leave both USB-C ports empty and use the UART port for programming.

### Connectors, enclosure, and tools

- Wago 221 lever connectors (including 5-lever and 221-412 2-wire), with separate Wagos for the ground, 3.3 V, and 5 V buses, and two-port Wagos per signal. A beige 5-position 5 mm PCB screw terminal did not fit the S3.
- Qwiic-to-Dupont cable (for the CANABLOX / Qwiic discussion).
- Marine tinned 18 AWG 6- or 8-conductor cable (Ancor or similar), heat-shrink, hot glue, and a ziplock “tent” idea for the box.
- Enclosure options I looked at: a TICONN IP67 box about 5.9 × 3.9 × 2.8 inches with 3/8 inch and 1/2 inch glands; a Zulkit IP65 box of the same size, or a Zulkit IP65 junction box about 150 × 100 × 70 mm, hinged; Heyiarbeit / LeMotech 150 × 110 × 70 mm IP65/67 boxes; an IP67 vent plug (Gore / M12 breather); a wooden helm box.
- Antenna: IPEX / U.FL pigtail to an SMA bulkhead and a 2.4 GHz whip or duck antenna (a HiLetgo female SMA pigtail and a TUOLNK SMA-to-IPEX pigtail were among the parts I looked at). Optional IP67 USB-C panel mount, and PG7 / PG9 cable glands.
- Tools: Weller Pyropen WSTA3 (butane) soldering iron, and a multimeter.

### Software

- Arduino IDE 2.x, with the “esp32 by Espressif Systems” core from Boards Manager.
- Board: ESP32S3 Dev Module. PSRAM: OPI PSRAM. Flash: 16 MB. USB mode and upload: UART0 / Hardware CDC, USB CDC On Boot enabled for the USB port. Core Debug Level: Verbose. Use the `partitions.csv` in the sketch folder (16 MB flash, 3 MB APP / 9.9 MB FATFS, with OTA slots).
- The working sketch is `LittleDipperGauges/LittleDipperGauges.ino`. It includes Wi-Fi and a web server, and it serves the Philia page (Faria-style faces with the word “Philia” in gold italic) over the board’s own access point at http://gauges, http://gauges.local, or http://192.168.4.1. Tabs are Gauges, Diagnostics, and Settings. Features I added along the way include Faria match, empty / full (and gallons) fuel calibration, a diagnostics log, charts such as fuel vs. RPM, alarm lamps, and OTA or UART firmware upload.
- First load is over UART. Later updates can go through Settings → Firmware upload, or the Arduino IDE network port.

## Boat communications

This work is in progress, separate from the gauge sketch (though the sketch can also send NMEA 0183 over UDP port 10110 for OpenCPN).

- OpenCPN, through a USB-to-serial / NMEA RS-422 adapter, into the VHF radio’s NMEA IN+ / IN−.
- A GPS module into the VHF NMEA input (the conversations cover RS-422 vs. 3.3 V TTL, and a small TTL-to-RS-422 board).
- Starlink, with a travel router and an OpenWrt box that can also take a 5G modem (M.2 or USB) as a second WAN.
- Garmin NMEA out was mentioned. NMEA out from the S3 itself was proposed.

## Earlier Pico W attempts (these did not work)

Before the ESP32-S3 sketch, I tried this on a Raspberry Pi Pico W, with MicroPython. Those attempts did not work. I preferred the Pico W at first for real-time sensing (PIO for tach pulses, and the ADC), and thought of the ESP32 more for wireless, with an optional full Raspberry Pi later. The files from those experiments are under `earlier-iterations/pico/`, including scripts I saved from the Grok conversations in `earlier-iterations/pico/from-grok/`.

### Tachometer / RPM

- MSD 8293 Blaster 2 high-performance coil, an ACS712 current sensor, and a 4N28 optocoupler, into a Pico W, with an SSD1306 128×64 OLED. The saved script uses GP0 for the tach input (4 pulses per revolution, 8-cylinder) and I2C on GP4 / GP5. That script is `pico_w_tachometer_oled_2025-03-22.py`.
- Another discussion used 12 V tach pulses into the Pico W through either a 10 kΩ / 3.3 kΩ divider or a 4N25 optocoupler (anode through 1 kΩ, collector to GP15, emitter to ground, 10 kΩ pull-up to 3.3 V), with an optional 0.1 µF capacitor, in MicroPython (`machine.Pin`, `ticks_ms`).

### Fuel

- Holley 19-250-1 Easy Level fuel reader / sender (laser, PWM, 12 V, tanks 4–39 inches). I tried reading it on a Pico W and serving a web page, including a canvas needle gauge that refreshed every three seconds. The saved script is `pico_w_holley_fuel_gauge_2025-03-22.py`.
- A discussion about wiring an ADC0816 (16-channel 8-bit ADC) to a Pico W to read a Holley Easy Level sending unit, with about 220 Ω to VCC.

### Water temperature, oil, and a combined dashboard

- Mopar 318 water-temperature and oil-pressure sending units into the Pico W ADC (GP26 / GP27 / GP28 were discussed), with 10 kΩ and 5 kΩ dividers, and a 128×64 SSD1306 OLED on I2C0 (SDA GP8, SCL GP9). MicroPython firmware from the official UF2 image.
- A later combined dashboard script, `pico_w_gauge_dashboard.py`, used the Pico W as its own access point and served SVG gauges in a MicroPython `uasyncio` web server on port 80, reloading every 0.25 s, with an engine-hours counter. The pins in that script are: GP26 fuel left, GP22 fuel right, GP28 water temp, GP23 tachometer, ADC4 (VSYS/3) system voltage, GP27 oil pressure, and GP29 transmission pressure. Fuel was scaled 0–100 L to 26.4 gallons.

### Other conversion ideas (suggested only)

For converting a mechanical float gauge (Osculati / Moeller-style), the conversations also suggested: an AS5600 magnetic rotary sensor with a diametric magnet (Rob Tillaart AS5600 library, or ESPHome’s AS5600 support), a capacitive diesel probe, JSN-SR04T or DS1603L ultrasonic sensors, a VL53L1X time-of-flight sensor, a potentiometer modification, a Moeller conversion capsule (33–240 Ω), or an XKC-Y26 diesel-heater level sensor. I did not treat these as the working build.
