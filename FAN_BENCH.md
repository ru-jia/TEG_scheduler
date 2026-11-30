# Fan temperature control bench plan

Laptop USB powers the XIAO nRF52840, and its 3.3 V pin powers the SHT40.
The ESP32C3 receives temperature over BLE and drives the fan through the
MOSFET board. The hot plate supplies the heat for the experiment.

Use two 30-row breadboards. Place each with row 1 on the left. Use the
`a–e` half for all connections below. On each board, holes `a` through
`e` of a single numbered row share a strip. Leave the long power rails
unused. The modules sit off-board and connect to the strips with jumpers.

## Board 1 — nRF52840 and SHT40

Unplug USB and fan power before rewiring. If dismantling the previous circuit,
disconnect the TEG and discharge its storage capacitor through a resistor
before removing it. Remove the ADS1115, LTC3108, capacitor and voltage dividers
from this setup. Leave nRF D0 and D1 unconnected.

| Net | XIAO nRF52840 jumper | SHT40 jumper |
| --- | --- | --- |
| 3.3 V | `3V3` → `5a` | `VIN` → `5e` |
| Ground | `GND` → `8a` | `GND` → `8e` |
| SDA | `D4 / SDA` → `12a` | `SDA` → `12e` |
| SCL | `D5 / SCL` → `16a` | `SCL` → `16e` |

Connect the nRF USB-C to the laptop with a data-capable cable. Measure
about 3.3 V at `5c` with the black probe at `8c`.
[SHT40 breakout pinout](https://learn.adafruit.com/adafruit-sht40-temperature-humidity-sensor/pinouts)

The November 22 nRF firmware still emits its 15-field CSV. The ADS1115
read can fail and D0/D1 can float while the SHT40 still reports normally.
For this build, check `temperature_C` and `sht_status`. The ESP controls
the fan from those two fields and ignores the voltage channels.

## Board 2 — ESP32C3 and fan driver

| From | To |
| --- | --- |
| ESP32C3 D2 / GPIO4 | `9a`, with MOSFET driver `In` at `9c` |
| ESP32C3 GND | `12a`, with driver `GND` at `12c` |
| 10 kΩ pull-down | `9e ↔ 12e` |
| Regulated 5 V bench supply | Supply + to driver `V+`, supply 0 V to `12b` |
| Fan red and black leads | Red to driver spring terminal `+`, black to switched spring terminal `−` |

Leave the driver's header `Out` free. Connect the ESP to USB for logs.
Use only one source on driver `V+`. The November 22 build also used
ESP USB-derived 5 V at `V+`. If using that wiring, remove the separate
5 V supply and watch for voltage sag or ESP resets at fan startup. Both
boards can use laptop USB. The ESP32 and MOSFET driver share a ground.
BLE carries the temperature between the two setups. Leave the breadboards
unconnected. The fan is rated 5 V, 0.2 A. The driver provides the flyback
diode for switching the two-wire fan supply.
[Fan specifications](https://www.adafruit.com/product/6103) · [Driver pinout](https://learn.adafruit.com/adafruit-mosfet-driver/pinouts) · [Driver schematic](https://learn.adafruit.com/adafruit-mosfet-driver/downloads)

## Hot plate and sensor placement

Mount the SHT40 on a clip or stand in the warm air just above or beside
the plate, with the fan blowing across the sensor. Keep the sensor port
open and the breakout, jumper wires and any tape off the hot surface.
Start at a low, steady plate setting. The controlled variable is the air
temperature at the SHT40. Directly taping the breakout to the plate would
couple it to the plate temperature and could leave the fan with too little
influence on the reading. [Sensirion temperature sensor design guide](https://sensirion.com/media/documents/FC5BED84/662A065D/Sensirion_Temperature_Sensors_Design_Guide_V1.pdf)

## Flash and test

1. With fan power disconnected, verify the sensor's 3.3 V strip and flash the
   November 22 nRF image once if the energy PID is currently installed.
   In the `TEG_scheduler` checkout, use
   `build-fan-sensor/TEG_scheduler/zephyr/zephyr.uf2`.
   Verify USB CSV at about one second per row with a plausible room
   temperature and `sht_status = 0`. An ADS read error and arbitrary D0/D1
   readings are expected because those inputs are unused.
2. Upload the receiver sketch with Arduino ESP32 core 4.0.0,
   **XIAO_ESP32C3**, and **USB CDC On Boot** enabled. Use the 115200 monitor.
   Disconnect phone BLE clients so the ESP can subscribe. With
   `enableFanOutput = false`, verify `RX` and `PID` rows arrive about every
   five seconds and agree with the nRF temperature. Warm and cool the sensor
   through 27 °C. A positive error requests more cooling. Check zero duty on
   disconnect and 15 seconds without fresh temperature. Reconnect and check
   that the next valid row starts with a cleared integral.
3. With motor power still disconnected, set `enableFanOutput = true`,
   upload, and scope Board 2 `9d` (GPIO4) against `12d` (ground). Verify it
   idles low and the first
   request from off gives 500 ms at full duty before PWM. Then connect fan
   power and verify startup and sustained rotation. The initial 1 kHz frequency,
   50% minimum running duty and 500 ms kick are provisional. If the motor
   stalls at partial duty, bring the minimum to 100% for full-speed on/off
   commissioning. Characterize the usable duty range before reducing it.
   The fan has no tach lead, so the logs report duty and temperature.
4. For a closed-loop run, fix the hot plate setting, sensor height and fan
   position. Measure settled temperatures with the fan off and fully on. Choose a
   setpoint between them for that heat input. If the two temperatures are
   nearly the same, reposition the sensor or fan before tuning. Start with
   the sketch's PI settings and keep `kd = 0` until the proportional and integral response
   is repeatable. Log the response to a repeatable heat change. Record steady
   error, settling time, peak temperature and time at saturated duty.

The provisional settings are 27 °C, 20 %/°C proportional gain and
0.2 %/(°C·s) integral gain. The sketch implements a derivative term on measured
temperature with a configurable gain. It uses elapsed BLE receive time for
integration and differentiation. `PID` logs the temperature, target, error,
three contributions and requested duty. `PWM` logs changes in drive duty after
startup boost and minimum-duty handling, with an output-mode label.
