# Wiring

These are the wiring diagrams for the gauges on my boat, Little Dipper. I drew them from my working sketch (`LittleDipperGauges/LittleDipperGauges.ino`) and from my notes of my Grok conversations. The sketch is the authority for pin numbers and scaling. Where my notes disagree with the sketch, I followed the sketch and said so below. Where I don't have a value, the diagram says "not documented" instead of guessing.

**Please read this before you copy anything.**

- These diagrams are drawn from my sketch and my notes. I did not measure them off the finished boat.
- The boat's 12 V system must be fused. The fuse rating for my 5 V supply is not documented. My notes only mention a 2 to 3 A fuse on the Holley red power lead at the battery.
- ESP32-S3 pins are 3.3 V at most. Never connect a 12 V sender or tach wire straight to a GPIO pin.
- Verify every connection against your own hardware, your own modules and your own boat before you power anything.
- This is a hobby project that is still in progress. It is not marine-certified, and I am not giving engineering advice.

## System overview

![System overview](wiring/01-system-overview.png)

The same overview in text, so GitHub draws it natively:

```mermaid
flowchart LR
    BAT["Boat 12 V battery system"] --> FUSE["Fuse (rating not documented)"]
    FUSE --> CONV["12 V/24 V to 5 V USB-C converter"]
    CONV -->|"5 V pin"| ESP["ESP32-S3 Gold (N16R8)<br/>LittleDipperGauges.ino"]

    TEMP["Engine temp sender"] --> M1["Stemedu module, divide by 5"] -->|"GPIO 9"| ESP
    OIL["Oil pressure sender"] --> M2["Stemedu module, divide by 5"] -->|"GPIO 5"| ESP
    FL["Holley fuel sender, left"] --> M3["Stemedu module, divide by 5"] -->|"GPIO 7"| ESP
    FR["Holley fuel sender, right"] --> M4["Stemedu module, divide by 5"] -->|"GPIO 10"| ESP
    TACH["Tach pulse"] --> PC["PC817 optocoupler module"] -->|"GPIO 6"| ESP
    VBAT["Boat 12 V sense"] --> M5["Divide-by-5 divider"] -->|"GPIO 8"| ESP

    ESP -->|"own WiFi access point, web server port 80"| PHONE["Phone: Philia web app"]
    ESP -->|"NMEA 0183 over UDP port 10110"| OCPN["OpenCPN"]
    OCPN -.->|"planned / work in progress"| VHF["USB-serial adapter, then VHF NMEA IN"]
```

## Pin table

This table comes from the sketch. The GPIO numbers are the `PIN_*` constants in `LittleDipperGauges.ino`.

| GPIO | Signal | Source | Conditioning | Status |
|---|---|---|---|---|
| 9 | Engine temperature | Engine water-temp sender, tapped in parallel with the Faria gauge | Stemedu 0-25 V module (30 kOhm + 7.5 kOhm, divide by 5). The sketch multiplies by 5. | Working. The sketch maps 0.40 V to 100 F and 2.80 V to 250 F at the sender. |
| 5 | Oil pressure | Oil-pressure sender, tapped in parallel with the Faria gauge | Same module and divide by 5 | Working. 0.40 V is 0 psi and 2.80 V is 80 psi at the sender. |
| 7 | Left fuel | Holley sender, white wire "GAS L" | Same module and divide by 5 | Working. Defaults are 2.80 V empty and 0.63 V full at the sender. Empty and Full can be set in Settings. |
| 10 | Right fuel | Holley sender, white/red wire "GAS R" | Same module and divide by 5 | Working. Same defaults as left fuel. My notes say this was moved off GPIO 8. |
| 6 | Tach | Tach pulse through the PC817 module OUT | PC817 isolator. In the ESP32, `INPUT_PULLUP` with a falling-edge interrupt. Pulses under 400 microseconds apart are ignored. | Working, still being calibrated. The sketch uses 4 pulses per revolution. |
| 8 | Battery volts | Boat 12 V, through a divide-by-5 divider | The sketch multiplies by 5 and by a match scale (`battScale`, starts at 1.000) | Working. Default low-battery alarm is 11.80 V. |
| 15 | Ignition on | none | none | Reserved. The sketch defines `PIN_IGN` but never reads it. |

Other details from the sketch: the analog pins use a 12-bit ADC at 11 dB attenuation, averaged over 24 readings. The board makes its own WiFi access point and serves the Philia web page on port 80. It also sends `$IIRPM` and `$IIXDR` NMEA 0183 sentences over UDP port 10110 once a second.

Power: 5 V comes in on the 5 V pin from the 12 V/24 V-to-5 V USB-C converter. I use one 5 V source only, never the 5 V pin and USB together. Both USB-C ports stay empty on the boat, and I program through the UART port.

## Diagrams

### Analog sender inputs

Temperature, oil, left fuel and right fuel each go through a divide-by-5 module to one ADC pin.

![Analog sender inputs](wiring/02-analog-sender-inputs.png)

### Tach input

![Tach input](wiring/03-tach-input.png)

### Voltage sense and I2C

Battery volts on GPIO 8 are in the sketch. The I2C parts are only in my notes. The sketch has no I2C code.

![Voltage sense and I2C](wiring/04-voltage-sense-and-i2c.png)

### Planned additions

None of these are in the sketch. They are marked PLANNED in the diagram.

![Planned additions](wiring/05-planned-additions.png)

Each diagram is also in `wiring/` as an SVG file with the same name.

## Where my notes and the sketch disagree

I followed the sketch every time.

1. **Temperature pin.** My notes put the temperature sender on GPIO 4. The sketch uses GPIO 9, with the comment that the hat has no GPIO 4. I used GPIO 9.
2. **Divider.** My notes discuss a 20 kOhm / 10 kOhm / 0.1 uF divider (3:1) and a 33 kOhm / 10 kOhm pair for the Holley. The sketch divides by 5 (`DIVIDER_RATIO = 5`), which matches the Stemedu 0-25 V modules. I drew the modules, and I did not draw the other resistor values as if they were wired.
3. **Holley empty voltage.** My notes say about 2.7 V empty and 0.63 V full. The sketch defaults are 2.80 V empty and 0.63 V full. I used the sketch values.
4. **I2C.** My notes plan INA219 modules on GPIO 13 / 14 and a CANABLOX ADS1115 board on GPIO 16 / 17. The sketch has no I2C code. I marked both as planned and did not choose between them.
5. **Planned pins that collide with the sketch.** My notes later name GPIO 9 for a water-heater DS18B20 and GPIO 8 for the water tank. The sketch already uses GPIO 9 for temperature and GPIO 8 for battery volts. Other plans in my notes also reuse GPIO 11, 12, 13 and 14 for different things. These need new pins before I build them.
6. **Battery sense.** My notes plan the start and house battery on GPIO 1 and 2. The sketch reads battery volts on GPIO 8. I drew GPIO 8 as working and GPIO 1 and 2 as planned.

## Not documented

I did not find these in the sketch or my notes, so the diagrams do not state them: the fuse rating for the 5 V supply, which converter feeds what (there are two in the photos), where the tach signal is tapped on the engine, the PC817 module's return side and output-side type, the XKC sensor power, the bilge float type, and the I2C pull-up resistors.
