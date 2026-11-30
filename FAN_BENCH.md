# Fan temperature control bench plan

The SHT40 and ADS1115 return to the XIAO nRF52840's 3.3 V rail. The nRF
publishes the original 15-field CSV to `TEG_XIAO` BLE clients about every
five seconds. The ESP32C3 uses `temperature_C` with `sht_status = 0` for
feedback. VIN, VOUT and VSTORE are telemetry.

## Convert the November 24 wiring

Use the November 22 breadboard orientation, with row 1 at left and row 63 at
right. The positions below are the moves from the November 24 build.
Disconnect USB, any battery, the fan supply and the TEG before moving wires.

| Connection | Move or verify |
| --- | --- |
| ADS1115 VDD | Move from `26i` to `T+#42` (nRF 3V3). |
| SHT40 VIN | Move from `26g` to `T+#48` (nRF 3V3). |
| nRF 3V3 and GND | Verify `B+#34` and `B−#34`. Verify the `T+ ↔ B+` bridge at rail hole 36 and the `T− ↔ B−` bridge at rail hole 32. |
| I²C | Keep SDA on row 52 and SCL on row 56, top strips. Check both lines idle near 3.3 V with only the nRF powered. |
| ADS1115 input | Keep ADDR at `T−#45` and A0 at `5f` (TEG+). |
| LTC3108 VS2 | Remove the `14h ↔ T−#14` ground jumper before adding `8h ↔ 14h`. VS1 remains tied to VAUX. This restores the 5 V VOUT setting used by the November 22 VOUT calibration. |
| LTC3108 VOUT and VSTORE | Keep the ADC dividers and separate XIAO inputs. D0 is at `30j` for VOUT and D1 at `30e` for VSTORE. The source nodes are `26h` and `26c`, referenced to `B−#50`. |

The 0.1 F capacitor at `20e/18e` is optional for this loop. Leave it
connected for the first November 22 comparison if you want VSTORE telemetry.
To remove it, disconnect the sources, discharge the capacitor through a
resistor and verify near 0 V at `26c`. Remove the capacitor, its jumpers
`20a ↔ 26d` and `18a ↔ B−#13`, and the LTC3108 VSTORE lead at `26e`.
The D1 divider's 330 kΩ leg still ties D1 to sensor ground. Treat VSTORE
readings as unused in that configuration. Keep the LTC3108's VOUT and VAUX
bypass capacitors in place. [LTC3108 datasheet](https://www.analog.com/media/en/technical-documentation/data-sheets/LTC3108.pdf)

## Fan wiring

| From | To |
| --- | --- |
| ESP32C3 D2 / GPIO4 | `59a`, with MOSFET driver `In` at `59c` |
| ESP32C3 GND | `62a`, with driver `GND` at `62c` |
| 10 kΩ pull-down | `59e ↔ 62e` |
| Regulated 5 V bench supply | Supply + to driver `V+`, supply 0 V to `62b` |
| Fan red and black leads | Red to driver spring terminal `+`, black to switched spring terminal `−` |

Leave the driver's header `Out` free. Connect the ESP to USB for logs.
Use only one source on driver `V+`. The November 22 build also used
ESP USB-derived 5 V at `V+`. If using that wiring, remove the separate
5 V supply and watch for voltage sag or ESP resets at fan startup. Keep the
fan ground strip off the sensor rails. Once the USB telemetry check passes,
the nRF can use its protected LiPo with its USB unplugged so the nodes do
not share the laptop USB ground. The fan is rated 5 V, 0.2 A. The driver
provides the flyback diode for switching the two-wire fan's supply.
[Fan specifications](https://www.adafruit.com/product/6103) · [Driver pinout](https://learn.adafruit.com/adafruit-mosfet-driver/pinouts) · [Driver schematic](https://learn.adafruit.com/adafruit-mosfet-driver/downloads)

## Flash and test

1. With fan power disconnected, verify the sensor rail and flash the
   November 22 nRF image once if the energy PID is currently installed.
   The [build instructions](README.md#build-and-flash) give the UF2 path.
   Verify USB CSV at about one second per row with a valid temperature.
2. Upload the receiver sketch with Arduino ESP32 core 4.0.0,
   **XIAO_ESP32C3**, and **USB CDC On Boot** enabled. Use the 115200 monitor.
   Disconnect phone BLE clients so the ESP can subscribe. With
   `enableFanOutput = false`, verify `RX` and `PID` rows arrive about every
   five seconds and agree with the nRF temperature. Warm and cool the sensor
   through 27 °C. A positive error requests more cooling. Check zero duty on
   disconnect and 15 seconds without fresh temperature. Reconnect and check
   that the next valid row starts with a cleared integral.
3. With motor power still disconnected, set `enableFanOutput = true`,
   upload, and scope GPIO4 against row 62. Verify it idles low and the first
   request from off gives 500 ms at full duty before PWM. Then connect fan
   power and verify startup and sustained rotation. The initial 1 kHz frequency,
   50% minimum running duty and 500 ms kick are provisional. If the motor
   stalls at partial duty, bring the minimum to 100% for full-speed on/off
   commissioning. Characterize the usable duty range before reducing it.
   The fan has no tach lead, so the logs report duty and temperature.
4. For a closed-loop run, fix the heat input and SHT40 placement. First
   measure settled temperatures with the fan off and fully on. Choose a
   setpoint between them for that heat input. Keep the sensor in a location
   where airflow measurably changes its temperature. Start with the sketch's
   PI settings and keep `kd = 0` until the proportional and integral response
   is repeatable. Log the response to a repeatable heat change. Record steady
   error, settling time, peak temperature and time at saturated duty.

The provisional settings are 27 °C, 20 %/°C proportional gain and
0.2 %/(°C·s) integral gain. The sketch implements a derivative term on measured
temperature with a configurable gain. It uses elapsed BLE receive time for
integration and differentiation. `PID` logs the temperature, target, error,
three contributions and requested duty. `PWM` logs changes in drive duty after
startup boost and minimum-duty handling, with an output-mode label.

## Archived VSTORE observation

On November 29, `Kp700Ki175Kd0.csv` logged up to 5.93 V. The later
`fix500mstest.csv` also logged up to 7.28 V at a fixed 500 ms interval.
Both exceed the earlier 0.608–5.180 V calibration range, and the LTC3108
normally charges VSTORE up to its VAUX clamp (about 5.25 V typical).
`vst_status = 0` means conversion succeeded. The source voltage still needs
a simultaneous meter measurement at `26c` against `B−#50` to tell whether
the source itself rose or the D1 measurement chain read high. USB backfeed is
an open hypothesis. The archived firmware selects the next interval after
reading VSTORE, so changing interval can change later load and sample timing.
[LTC3108 datasheet](https://www.analog.com/media/en/technical-documentation/data-sheets/LTC3108.pdf)
