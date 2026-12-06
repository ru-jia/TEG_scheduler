# TEG fan temperature controller

The XIAO nRF52840 runs the November 22 sensor firmware from `6f3b332`
(nRF Connect SDK 3.3.4 / Zephyr). It reads the SHT40 and sends temperatures
over BLE about every five seconds. The XIAO ESP32C3 runs the temperature PID
and drives the fan through the Adafruit 5648 MOSFET driver.

Follow the [breadboard wiring plan](FAN_BENCH.md) for the
USB-powered SHT40 and hot-plate setup. The ESP32 sketch
[`TEG_Fan_Receiver.ino`](esp32/TEG_Fan_Receiver/TEG_Fan_Receiver.ino)
boots with the fan off. A serial start command begins a timed trial after
valid BLE temperature arrives. The controller holds a 32 °C target by
varying full-speed on-time in 30-second windows.

The interval-control experiment and its unresolved VSTORE issue are saved
on the [energy PID archive branch](https://github.com/ru-jia/TEG_scheduler/tree/archive/energy-pid-2026-11-29).

## Sensor telemetry

USB serial at 115200 baud prints a row about once per second. BLE sends the
same fields about every five seconds.

```text
time_s,vst_adc_raw,d1_voltage_V,vst_voltage_V,vout_adc_raw,d0_voltage_V,vout_voltage_V,vin_adc_raw,vin_mV,temperature_C,humidity_pct,vst_status,vout_status,ads_status,sht_status
```

Use `temperature_C` when `sht_status = 0`. Ignore the voltage fields and
ADS status with the optional hardware disconnected. The historical voltage
wiring and calibration are documented in the [November 22 README](https://github.com/ru-jia/TEG_scheduler/blob/6f3b332/README.md).

### Save USB data

Install `pyserial` in your Python environment, then close other serial monitors.
Run from this project directory:

```sh
python3 tools/capture_csv.py --list
python3 tools/capture_csv.py /dev/cu.usbmodemXXXX ./fan-sensor.csv --duration 600
```

Use a fresh output filename for each run. Omit `--duration` to record until
Ctrl-C. The script excludes comment lines and flushes each CSV row to disk.
If SHT readings fail, check the four wires and cycle power.

## Phone BLE test

1. In Nordic nRF Connect for Mobile, scan and connect to `TEG_XIAO`.
2. Open Nordic UART Service (`6e400001…`); enable TX notifications (`6e400003…`).
3. Select UTF-8/text to see CSV about every 5 seconds, using the columns above.

Keep USB power connected; the serial monitor can stay closed. With a small
MTU, join notification fragments through the newline to reconstruct a row.
Advertising restarts on disconnect; reconnection still needs testing.

`BLE_TEST_INTERVAL_MS = 5000` controls the current test interval.
`INITIAL_TX_INTERVAL_MS = 300000` is reserved for later scheduling.

## Build and flash

Run in this directory from an nRF Connect SDK 3.3.4 terminal:

```sh
west build -b xiao_ble/nrf52840 -d build-fan-sensor --sysbuild .
```

Double-press RESET; copy `build-fan-sensor/TEG_scheduler/zephyr/zephyr.uf2`
to the XIAO bootloader drive. Firmware runs automatically after flashing.

## Files

| File | Purpose |
| --- | --- |
| `src/main.c` | Measurements, conversion, USB output |
| `src/ble_output.c`, `.h` | BLE advertising, connections, NUS output |
| `prj.conf` | Zephyr features |
| `boards/xiao_ble_nrf52840.overlay` | ADC pin, gain, resolution |
| `CMakeLists.txt` | Build definition |
| `esp32/TEG_Fan_Receiver/TEG_Fan_Receiver.ino` | BLE receiver and time-proportioned fan PI controller |
| `tools/fan_trial.py` | ESP32 profile builder and experiment recorder |

## Fan gain trials

Run `python3 tools/fan_trial.py build` to build the P-only baseline and
the PI combinations of Kp 6, 8 or 10 with Ki 0.04, 0.08 or 0.10. Each
image is under `build-fan-trials/<profile>`. Flash the selected folder
using Arduino CLI's `upload --input-dir` with FQBN
`esp32:esp32:XIAO_ESP32C3:CDCOnBoot=default`.

With the operator's permission for an individual run, use
`python3 tools/fan_trial.py run <profile> --esp <port> --nrf <port> --output <folder>`.
The recorder verifies the flashed profile, waits for a stable fan-off
baseline and starts one eight-minute run. Each timestamped result folder
contains a temperature trace, controller windows, one-minute summaries,
response metrics, and the settings and end reason. A run stops on stale
or invalid temperature, loss of BLE, the serial stop command, or the time
limit. The firmware requires another start command after any stop.

For the 12-minute P-only comparison, build `p12_kp02 p12_kp04 p12_kp08`
with `tools/fan_trial.py build`. With the operator's approval for all
three trials, run `tools/fan_trial.py sweep --esp <port> --nrf <port>
--output <new-folder>` using the same build directory. The sweep flashes
each profile, requires four stable 30-second fan-off windows within
41.1 ± 0.2 °C, and records every gain for 12 active minutes. Its
`window_summary.csv` reports complete controller windows for rescoring.
The firmware also stops if the host stops sending keepalives.

## Open-loop fan baseline

The [FanBaseline sketch](esp32/FanBaseline/FanBaseline.ino) drives the fan
at 0%, 100%, or 50% duty. It starts at 0% and also turns the fan off if the
recorder loses contact. The [baseline recorder](tools/record_baseline.py)
uses the existing nRF USB temperature stream and records the original
sensor uptime alongside host elapsed time and ESP32 command acknowledgements.

The recorder measures the fan-off baseline, runs the fan at 100%, then
waits with the fan off until the reading stabilizes within 0.2 °C of the
first baseline. It starts the 50% phase from that recovered condition.
Each powered phase lasts at least five minutes and times out at eight
minutes. The stability check compares the means of three consecutive
20-second blocks and requires a spread of at most 0.2 °C. A sensor timestamp
gap or reset aborts the run and is preserved in the trace.

Compile and upload the sketch with Arduino CLI using the same board
configuration as the gain trials. With operator permission for the
sequence, run `python3 tools/record_baseline.py --sensor <nRF-port>
--fan <ESP32-port> --plate <setting> --notes <setup> --output <new-folder>`.
The output folder contains the combined trace, both raw serial logs, and a
run summary with phase durations and stabilized temperatures.

Add `--windowed` to run the 32 °C holding-duty experiment. The ESP32
switches the fan at full power for the requested fraction of each
30-second window and prints a timestamp at each transition. Before each
trial the recorder requires four complete fan-off windows within
40.9–41.3 °C, with a spread of at most 0.2 °C. It starts at 25%,
finds settings on either side of 32 °C, and measures the interpolated
holding command in its own trial. Each powered trial lasts five to
twelve minutes. The recorder excludes unsettled trials from interpolation.
