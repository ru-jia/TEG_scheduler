# PI fan controller with a terminal-entered target

The ESP32-C3 profile `pi12_kp08_ki006_target` uses Kp = 8, Ki = 0.06, a 25% fan bias, a 30-second control window, and a 12-minute trial. The default temperature target is 32.00 °C.

## Run from Terminal

Run `./record-trial.command` from this folder and type the target in Celsius. Press Enter at the prompt to use 32 °C. You can also pass a target directly, for example `./record-trial.command 34.5`.

The recorder detects the ESP32 and nRF52840 by USB identity. To select ports manually, pass the target, ESP32 port, and nRF52840 port in that order. Use an empty string for either port to keep automatic detection for that board.

The recorder sends the target, verifies it in the ESP32 configuration response, and logs the accepted target and the stable one-minute starting temperature. It starts the fan after the stable fan-off baseline is above the requested target. Each trial uses one target for its entire capture. Run the command again with the next target for a separate trial.

At the ESP32 serial console, send `T 34.50` with a line ending to change the idle target, and send `?` to query the current configuration. Use the recorder for a timed trial and its host keepalive. The setpoint returns to 32 °C when the board reboots, and the recorder reapplies the chosen value before each run.

The archive includes the compiled firmware, exact sketch and header, recorder, toolchain version, and checksums. Trial records include the firmware and recorder hashes.

## Project the live preview

Open `demo.command` from Finder or run `./demo.command` in Terminal. It opens the dashboard in your default browser and prompts for the target in Terminal. The dashboard follows the new run, refreshes from the CSVs about every 1.5 seconds, and offers a run selector for earlier captures in this folder. The server binds to this Mac only.

For the live demo, warm the fan-off sensor toward 42 °C before your slot and enter the tested 32 °C target. Project the browser during the one-minute baseline, then point out the fan duty command during the first cooldown windows and the controller average as it returns toward the target. Keep Terminal open for the full run. The browser stays available after a normal completion until you press Enter in Terminal.

The temperature and duty plots share a time axis. During warm-up the controller commands 0% duty. Once the trial begins, the duty readout follows the window commands directly from `controller.csv` and reports how many seconds the fan is commanded on in each 30-second window.

If the hardware or BLE link is unavailable, open `replay-demo.command` to display the completed 32 °C, Ki = 0.06 bench run without connecting to the boards. To review runs from this folder on their own, run `/usr/bin/python3 preview.py --open`. To review a different archive, add `--runs` followed by the path to its `runs` folder.

### Compare the run with the model

The dashed thermal prediction starts from the initial SHT40 reading and advances using the logged fan GPIO transitions. It uses the switched model fit from `outputs/bode_analysis/plant_model.json` and the run’s fan-off baseline. The preview reports the latest measured-minus-predicted error and the RMSE across the trial samples collected so far. The logged GPIO command reflects the controller’s action. The rig has no fan-speed sensor.

Expand **Modeled Bode plot** to show magnitude and phase of the closed-loop reference-to-temperature transfer function, `Y/R = L/(1+L)`. It reads the controller gains from the selected run and uses the separate sampled plant model scaled to the poster’s local gain of 0.2 °C per duty point around 32 °C. The time-domain comparison checks behavior along the logged trajectory. Measuring the frequency response directly would require a run with a varying reference.

The **Performance review** uses raw readings for the 10–90% cooldown time and three-minute peak-to-peak ripple. The signed and absolute errors use completed 30-second means from minute two onward, and the cold undershoot uses the lowest completed window mean. A settling time starts at the first window in a streak of at least four consecutive means within ±0.3 °C. During a live run it is provisional and clears if the mean leaves the band.
