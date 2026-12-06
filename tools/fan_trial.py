"""Build ESP32 fan profiles and capture one explicitly authorized bench run."""

import argparse
from collections import deque
import csv
from datetime import datetime
import math
from pathlib import Path
import shutil
import statistics
import subprocess
import time

PROFILES = {"p_kp08": (8, 0.0)}
P_SWEEP = ("p12_kp02", "p12_kp04", "p12_kp08")
PROFILES.update({name: (gain, 0.0) for name, gain in zip(P_SWEEP, (2, 4, 8))})
SWEEP_RUN_SECONDS = 720
PROFILES.update({
    f"pi_kp{kp:02d}_ki{round(ki * 100):03d}": (kp, ki)
    for kp in (6, 8, 10)
    for ki in (0.04, 0.08, 0.10)
})
ROOT = Path(__file__).resolve().parents[1]
FQBN = "esp32:esp32:XIAO_ESP32C3:CDCOnBoot=default"
DEFAULT_CLI = Path("/Applications/Arduino IDE.app/Contents/Resources/app/lib/backend/resources/arduino-cli")
DEFAULT_BUILD = ROOT / "build-fan-trials"


def build(args):
    out = args.build_dir.resolve()
    sketch = out / "work" / "TEG_Fan_Receiver"
    sketch.mkdir(parents=True, exist_ok=True)
    shutil.copyfile(ROOT / "esp32" / sketch.name / f"{sketch.name}.ino", sketch / f"{sketch.name}.ino")
    for name in args.profiles or PROFILES:
        kp, ki = PROFILES[name]
        sweep_config = (f"#define FAN_RUN_MS {SWEEP_RUN_SECONDS * 1000}\n"
                        "#define FAN_HOST_KEEPALIVE_MS 6000\n") if name in P_SWEEP else ""
        (sketch / "FanTrialConfig.h").write_text(
            f'#define FAN_TRIAL "{name}"\n#define FAN_KP {kp}.0\n#define FAN_KI {ki}\n'
            + sweep_config
        )
        print(f"Building {name} (Kp={kp}, Ki={ki})", flush=True)
        subprocess.run([
            str(args.cli), "compile", "--fqbn", FQBN, "--build-path", str(out / "cache"),
            "--output-dir", str(out / name), str(sketch),
        ], check=True)


def sample(line):
    fields = line.split(",")
    if len(fields) != 15:
        return None
    try:
        return float(fields[0]), float(fields[9]), int(fields[14])
    except ValueError:
        return None


def write_minutes(path, data, target):
    with path.open("x", newline="") as file:
        writer = csv.writer(file)
        writer.writerow(["minute_after_start", "samples", "mean_temperature_C", "minimum_C",
                         "maximum_C", "mean_error_C", "mean_command_pct"])
        for minute in sorted(data):
            temperatures, commands = data[minute]
            if not temperatures:
                continue
            mean = statistics.mean(temperatures)
            writer.writerow([minute, len(temperatures), f"{mean:.3f}", f"{min(temperatures):.2f}",
                             f"{max(temperatures):.2f}", f"{mean-target:.3f}",
                             f"{statistics.mean(commands):.3f}" if commands else ""])


def write_metrics(folder, initial, target, reason, sweep=False):
    with (folder / "trace.csv").open() as trace:
        active = [(float(row["seconds_from_start"]), float(row["temperature_C"]))
                  for row in csv.DictReader(trace)
                  if row["phase"] == "active" and row["sht_status"] == "0"
                  and math.isfinite(float(row["temperature_C"]))]
    with (folder / "controller.csv").open() as controller:
        commands = list(csv.DictReader(controller))
    # A window counts as complete when the ESP reports the start of the next one.
    boundaries = [float(row["seconds_from_start"]) for row in commands]
    if reason == "completed":
        boundaries.append(float(SWEEP_RUN_SECONDS if sweep else 480))
    windows = []
    for a, b in zip(boundaries, boundaries[1:]):
        values = [value for t, value in active if a <= t < b]
        if len(values) >= 20:
            windows.append((b, statistics.mean(values)))

    score = {"complete_windows": len(windows)}
    if initial is not None:
        score["fan_off_mean_C"] = initial
        threshold_10 = initial + 0.10 * (target - initial)
        threshold_90 = initial + 0.90 * (target - initial)
        t10 = next((t for t, temp in windows if temp <= threshold_10), None)
        t90 = next((t for t, temp in windows if temp <= threshold_90), None)
        score["time_to_90pct_s"] = t90
        score["response_10_to_90_s"] = t90 - t10 if t10 is not None and t90 is not None else None
    if windows:
        score["peak_cold_overshoot_C"] = max(0, target - min(temp for _, temp in windows))
    if reason == "completed" and len(windows) == 16:
        score["settled_s"] = next((t for i, (t, _) in enumerate(windows[:-2])
                                  if all(abs(temp - target) <= 0.5 for _, temp in windows[i:])), None)
    if sweep and reason == "completed" and len(windows) == len(commands) == 24:
        score["settled_s"] = next((boundaries[i] for i in range(21)
                                  if all(abs(temp - target) <= 0.5 for _, temp in windows[i:])), None)
    if reason == "completed":
        tail = [temp for t, temp in active if t >= (540 if sweep else 360)]
        if sweep and len(tail) >= 140:
            score["final_3min_signed_error_C"] = statistics.mean(tail) - target
            score["final_3min_raw_ripple_C"] = max(tail) - min(tail)
            settled = score.get("settled_s")
            score["settled_followup_s"] = SWEEP_RUN_SECONDS - settled if settled is not None else None
        if not sweep and len(tail) >= 90:
            score["final_2min_signed_error_C"] = statistics.mean(tail) - target
            score["final_2min_raw_ripple_C"] = max(tail) - min(tail)
            prior_minute = [temp for t, temp in active if 360 <= t < 420]
            final_minute = [temp for t, temp in active if t >= 420]
            if prior_minute and final_minute:
                score["final_minute_drift_C"] = statistics.mean(final_minute) - statistics.mean(prior_minute)
    score["windows_at_0pct"] = sum(float(row["command_pct"]) == 0 for row in commands)
    score["windows_at_100pct"] = sum(float(row["command_pct"]) == 100 for row in commands)
    if sweep:
        with (folder / "window_summary.csv").open("x", newline="") as file:
            writer = csv.writer(file)
            writer.writerow(["window", "start_s", "end_s", "samples", "mean_temperature_C"])
            for number, (a, b) in enumerate(zip(boundaries, boundaries[1:]), 1):
                values = [value for t, value in active if a <= t < b]
                writer.writerow([number, f"{a:.3f}", f"{b:.3f}", len(values),
                                 f"{statistics.mean(values):.3f}" if values else ""])
    with (folder / "metrics.csv").open("x", newline="") as file:
        writer = csv.writer(file)
        writer.writerow(["metric", "value"])
        for name, value in score.items():
            writer.writerow([name, f"{value:.3f}" if isinstance(value, float) else value])


def capture(args):
    import serial
    from record_baseline import BASELINE_TOLERANCE_C, complete_window_means

    stamp = datetime.now().astimezone().strftime("%Y%m%d_%H%M%S")
    folder = args.output / f"{stamp}_{args.profile}"
    folder.mkdir(parents=True, exist_ok=False)
    print(f"CAPTURE {folder}", flush=True)
    minute_data = {}
    target = 32.0
    reason = "capture_interrupted"
    start = None
    initial = None
    sweep = args.profile in P_SWEEP
    run_seconds = SWEEP_RUN_SECONDS if sweep else 480
    accept_current_start = getattr(args, "accept_current_start", False)
    with (
        serial.Serial(args.esp, 115200, timeout=0.2, write_timeout=1) as esp,
        serial.Serial(args.nrf, 115200, timeout=0.2) as nrf,
        (folder / "trace.csv").open("x", newline="") as trace,
        (folder / "controller.csv").open("x", newline="") as controller,
        (folder / "serial.log").open("x") as raw,
    ):
        temperatures = csv.writer(trace)
        events = csv.writer(controller)
        temperatures.writerow(["logged_at", "phase", "seconds_from_start", "nrf_uptime_s",
                               "temperature_C", "sht_status", "setpoint_C", "window", "command_pct", "fan_on"])
        events.writerow(["seconds_from_start", "esp_ms", "window", "input_mean_C", "error_C",
                         "p_pct", "i_pct", "command_pct", "on_ms", "samples"])
        state = {"window": "", "command": "", "fan": 0}
        config = None
        latest_ble = None
        baseline = deque()
        previous_uptime = None
        last_valid_nrf = None

        def read_esp():
            nonlocal config, latest_ble, reason, start
            line = esp.readline().decode(errors="replace").strip()
            if not line:
                return
            at = time.monotonic()
            raw.write(f"{datetime.now().astimezone().isoformat(timespec='milliseconds')} {line}\n")
            raw.flush()
            fields = line.split(",")
            if fields[0] == "CONFIG":
                config = fields[1:]
            elif fields[0] == "TEMP":
                latest_ble = at
            elif fields[0] == "START":
                start = at
                print(line, flush=True)
            elif fields[0] == "FAN":
                state["fan"] = int(fields[2])
            elif fields[0] == "WINDOW":
                state["window"], state["command"] = int(fields[2]), float(fields[7])
                events.writerow([f"{at-start:.3f}", *fields[1:]])
                controller.flush()
                print(line, flush=True)
            elif fields[0] in ("END", "REJECT"):
                reason = fields[-1]
                print(line, flush=True)

        def read_nrf(phase):
            nonlocal previous_uptime, last_valid_nrf
            line = nrf.readline().decode(errors="replace").strip()
            reading = sample(line)
            if reading is None:
                return
            uptime, temperature, status = reading
            now = time.monotonic()
            elapsed = now - start if start is not None else None
            temperatures.writerow([
                datetime.now().astimezone().isoformat(timespec="milliseconds"), phase,
                "" if elapsed is None else f"{elapsed:.3f}", uptime, temperature, status,
                target, state["window"], state["command"], state["fan"],
            ])
            trace.flush()
            if sweep:
                if previous_uptime is not None and not 0 < uptime - previous_uptime <= 1.5:
                    raise RuntimeError(f"nRF timestamp discontinuity at {uptime:.3f} s")
                previous_uptime = uptime
                if status == 0 and math.isfinite(temperature):
                    last_valid_nrf = now
            if status == 0 and math.isfinite(temperature) and phase == "baseline":
                baseline.append((now, temperature))
                while len(baseline) > 1 and baseline[1][0] <= now - (155 if sweep else 60):
                    baseline.popleft()
            elif status == 0 and math.isfinite(temperature) and phase == "active" and elapsed is not None:
                values, commands = minute_data.setdefault(int(elapsed // 60) + 1, ([], []))
                values.append(temperature)
                if state["command"] != "":
                    commands.append(state["command"])

        try:
            esp.write(b"S?")
            limit = time.monotonic() + 20
            while config is None and time.monotonic() < limit:
                read_esp()
            if config != [args.profile, *(f"{v:.3f}" for v in PROFILES[args.profile]), "0",
                          "32.00", "25.0", "30000", str(run_seconds * 1000)]:
                raise RuntimeError(f"ESP32 profile verification failed: {config!r}")
            print(f"CONFIG {' '.join(config)}", flush=True)
            nrf.reset_input_buffer()
            baseline_started = time.monotonic()
            last_valid_nrf = baseline_started
            next_report = baseline_started + 60
            reason = "baseline_timeout"
            limit = time.monotonic() + args.baseline_timeout
            while time.monotonic() < limit:
                read_esp()
                read_nrf("baseline")
                now = time.monotonic()
                if sweep:
                    if now - last_valid_nrf > 5:
                        raise RuntimeError("No valid SHT40 USB reading for five seconds")
                    windows = complete_window_means(
                        [(at - baseline_started, temp) for at, temp in baseline], now - baseline_started)
                    if now >= next_report:
                        latest = baseline[-1][1] if baseline else float("nan")
                        print(f"BASELINE waiting: latest {latest:.2f} C, windows {windows}", flush=True)
                        next_report += 60
                    if accept_current_start and now - baseline_started >= 30 and latest_ble and now - latest_ble < 8:
                        samples = [temp for at, temp in baseline if now - at < 30]
                        if len(samples) >= 26:
                            initial = statistics.mean(samples)
                            print(f"BASELINE operator accepted {initial:.2f} C, last 30 seconds", flush=True)
                            break
                    if (windows and max(windows) - min(windows) <= 0.2
                            and all(abs(temp - args.baseline_c) <= BASELINE_TOLERANCE_C + 1e-9 for temp in windows)
                            and latest_ble and now - latest_ble < 8):
                        initial = statistics.mean(windows)
                        print(f"BASELINE qualified at {initial:.2f} C, windows {windows}", flush=True)
                        break
                    continue
                if not baseline or now - baseline[0][0] < 60 or len(baseline) < 45:
                    continue
                early = [v for t, v in baseline if t < now - 45]
                late = [v for t, v in baseline if t > now - 15]
                if not early or not late:
                    continue
                candidate = statistics.mean(late)
                drift = candidate - statistics.mean(early)
                if candidate > target + 1 and abs(drift) < 0.2 and latest_ble and now - latest_ble < 8:
                    initial = candidate
                    print(f"BASELINE {initial:.2f} C, trailing drift {drift:+.2f} C", flush=True)
                    break
            else:
                raise RuntimeError("Fan-off temperature did not satisfy the start criteria")
            reason = "start_timeout"
            esp.write(b"F")
            for _ in range(25):
                read_esp()
                if start is not None:
                    break
                if reason != "start_timeout":
                    raise RuntimeError(f"ESP32 declined start: {reason}")
            else:
                raise RuntimeError("ESP32 did not confirm start")
            reason = "capture_interrupted"
            next_keepalive = start
            while reason == "capture_interrupted" and time.monotonic() - start <= run_seconds + 10:
                now = time.monotonic()
                if sweep and now >= next_keepalive:
                    if now - last_valid_nrf > 5:
                        raise RuntimeError("No valid SHT40 USB reading for five seconds")
                    esp.write(b"K")
                    next_keepalive = now + 1
                read_esp()
                read_nrf("active" if reason == "capture_interrupted" else "after")
            if reason == "capture_interrupted":
                reason = "end_timeout"
                raise RuntimeError("ESP32 did not confirm end")
            limit = time.monotonic() + 10
            while time.monotonic() < limit:
                read_esp()
                read_nrf("after")
        except serial.SerialException:
            reason = "serial_error"
            raise
        finally:
            try:
                esp.write(b"S")
            except serial.SerialException:
                pass  # The firmware stops on its own timeout or loss of temperature.
            trace.flush()
            controller.flush()
            write_minutes(folder / "minute_summary.csv", minute_data, target)
            write_metrics(folder, initial, target, reason, sweep=sweep)
            with (folder / "run.txt").open("x") as metadata:
                kp, ki = PROFILES[args.profile]
                metadata.write(f"Profile: {args.profile}\nKp: {kp}\nKi: {ki}\nKd: 0\n"
                               f"Setpoint °C: {target}\nWindow s: 30\nBias %: 25\nRun s: {run_seconds}\n"
                               f"Fan-off reference °C: {args.baseline_c if sweep else 'legacy stability gate'}\n"
                               f"Start rule: {'operator accepted current 30-second baseline' if accept_current_start else 'standard baseline gate'}\n"
                               f"Initial fan-off mean °C: {initial}\n"
                               f"Capture: {stamp}\nEnd reason: {reason}\n")
    if reason != "completed":
        raise SystemExit(f"Run ended early: {reason}. Partial records are in {folder}.")


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    sub = parser.add_subparsers(dest="action", required=True)
    builder = sub.add_parser("build")
    builder.add_argument("profiles", nargs="*")
    builder.add_argument("--cli", type=Path, default=DEFAULT_CLI)
    builder.add_argument("--build-dir", type=Path, default=DEFAULT_BUILD)
    run = sub.add_parser("run", help="Start one authorized run after the fan-off baseline settles")
    run.add_argument("profile", choices=PROFILES)
    run.add_argument("--esp", required=True)
    run.add_argument("--nrf", required=True)
    run.add_argument("--output", type=Path, required=True)
    run.add_argument("--baseline-timeout", type=float, default=480)
    run.add_argument("--baseline-c", type=float, default=41.1)
    run.add_argument("--accept-current-start", action="store_true",
                     help="Use a measured 30-second baseline for an operator-approved P profile exception")
    sweep = sub.add_parser("sweep", help="Flash and run each authorized 12-minute P profile")
    sweep.add_argument("--esp", required=True)
    sweep.add_argument("--nrf", required=True)
    sweep.add_argument("--output", type=Path, required=True)
    sweep.add_argument("--baseline-timeout", type=float, default=1500)
    sweep.add_argument("--baseline-c", type=float, default=41.1)
    sweep.add_argument("--cli", type=Path, default=DEFAULT_CLI)
    sweep.add_argument("--build-dir", type=Path, default=DEFAULT_BUILD)
    args = parser.parse_args()
    if args.action != "build" and not math.isfinite(args.baseline_c):
        parser.error("--baseline-c must be finite")
    if args.action == "run" and args.accept_current_start and args.profile not in P_SWEEP:
        parser.error("--accept-current-start is only supported by the 12-minute P profiles")
    if args.action == "build":
        unknown = set(args.profiles) - PROFILES.keys()
        if unknown:
            parser.error(f"unknown profiles: {', '.join(sorted(unknown))}")
        build(args)
    elif args.action == "sweep":
        for profile in P_SWEEP:
            if not (args.build_dir / profile / "TEG_Fan_Receiver.ino.bin").is_file():
                parser.error(f"Build {profile} before running the sweep")
        args.output.mkdir()
        for profile in P_SWEEP:
            subprocess.run([str(args.cli), "upload", "--fqbn", FQBN, "--port", args.esp,
                            "--input-dir", str(args.build_dir / profile),
                            str(args.build_dir / "work" / "TEG_Fan_Receiver")], check=True)
            time.sleep(2)
            args.profile = profile
            capture(args)
    else:
        capture(args)


if __name__ == "__main__":
    main()
