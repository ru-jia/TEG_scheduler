# TEG fan control build

## 1. Wiring

Use two 30-row breadboards with **row 1 at left** and **row 30 at right**.
From top to bottom, use the same orientation as the November 24 build
(**T−, T+, j–f, center gap, e–a, B−, B+**). All connections below use
the `a–e` strips. Leave the long rails unused and keep all modules off-board.

**FM** means female at the module's male header and male at the breadboard.
Connect the two XIAOs to the laptop with separate USB data cables. Leave
the breadboards unconnected to each other.

### Board 1 · nRF52840 and SHT40

| Section | Component pin or starting point | Board hole or destination | Connection | Color |
| --- | --- | --- | --- | --- |
| 3.3 V · row 5 | XIAO nRF52840 `3V3` | `5a` | FM jumper | Red |
| 3.3 V · row 5 | SHT40 `VIN` | `5e` | FM jumper | Red |
| Ground · row 8 | XIAO nRF52840 `GND` | `8a` | FM jumper | Black |
| Ground · row 8 | SHT40 `GND` | `8e` | FM jumper | Black |
| SDA · row 12 | XIAO nRF52840 D4 / `SDA` | `12a` | FM jumper | Blue |
| SDA · row 12 | SHT40 `SDA` | `12e` | FM jumper | Blue |
| SCL · row 16 | XIAO nRF52840 D5 / `SCL` | `16a` | FM jumper | Green |
| SCL · row 16 | SHT40 `SCL` | `16e` | FM jumper | Green |
| USB | XIAO nRF52840 USB-C | Laptop | USB data cable | Any |

### Board 2 · ESP32C3, MOSFET driver and fan

| Section | Component pin or starting point | Board hole or destination | Connection | Color |
| --- | --- | --- | --- | --- |
| PWM · row 9 | XIAO ESP32C3 D2 / GPIO4 | `9a` | FM jumper | Yellow |
| PWM · row 9 | Adafruit 5648 header `In` | `9c` | FM jumper | Yellow |
| Ground · row 12 | XIAO ESP32C3 `GND` | `12a` | FM jumper | Black |
| Ground · row 12 | Adafruit 5648 header `GND` | `12c` | FM jumper | Black |
| Ground · row 12 | Regulated 5 V supply `−` | `12b` | Supply lead with a male pin at the breadboard | Black |
| Pull-down | 10 kΩ resistor | `9e ↔ 12e` | Direct resistor leads | — |
| Fan supply · row 15 | Regulated 5 V supply `+` | `15a` | Supply lead with a male pin at the breadboard | Red |
| Fan supply · row 15 | Adafruit 5648 header `V+` | `15c` | FM jumper | Red |
| Fan output | Fan positive lead | Adafruit 5648 spring terminal `+` | Existing stripped fan wire | Red |
| Fan output | Fan negative lead | Adafruit 5648 switched spring terminal `−` | Existing stripped fan wire | Black |
| USB | XIAO ESP32C3 USB-C | Laptop | USB data cable | Any |

Use the 5648 header pins labeled `In`, `V+` and `GND`. Leave the header
`Out` pin free.

## 2. Multimeter probe points

| Board | Check | Red probe | Black probe | Expected |
| --- | --- | --- | --- | --- |
| 1 | SHT40 supply | `5c` | `8c` | About 3.3 V with the nRF on USB |
| 2 | Fan supply | `15d` | `12d` | About 5 V with the bench supply on |
| 2 | PWM pull-down | `9d` | `12d` | About 10 kΩ with power off and the ESP32 and driver jumpers removed from row 9 |

## 3. Placement

Clip the SHT40 in the warm air just above or beside the hot plate. Aim the
fan across the sensor. Keep the sensor opening clear and the breakout,
wires and tape off the hot surface.
