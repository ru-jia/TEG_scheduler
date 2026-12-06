"""Record independent fan steps with a continuous USB SHT40 log."""
import argparse
import csv
from datetime import datetime
import json
import math
from pathlib import Path
import signal
import statistics
import time

import serial


MIN_POWERED_SECONDS = 300
MAX_POWERED_SECONDS = 480
WINDOW_SECONDS = 30
WINDOWED_MAX_SECONDS = 720
BASELINE_C = 41.1
BASELINE_TOLERANCE_C = 0.2
WARM_START_TOLERANCE_C = 1.0
TARGET_C = 32.0


def settled_temperature(samples):
    """Require adequate readings in each 20-second block of the last minute."""
    end = samples[-1][0]
    blocks = [
        [temp for t, temp in samples if end - hi < t <= end - lo]
        for lo, hi in ((40, 60), (20, 40), (0, 20))
    ]
    if any(len(block) < 17 for block in blocks):
        return None
    means = [statistics.mean(block) for block in blocks]
    if max(means) - min(means) <= 0.2:
        return statistics.mean(temp for block in blocks for temp in block)
    return None


def timestamp():
    return datetime.now().astimezone().isoformat(timespec="milliseconds")


def complete_window_means(samples, elapsed):
    end = int(elapsed // WINDOW_SECONDS) * WINDOW_SECONDS
    start = end - 4 * WINDOW_SECONDS
    if start < 0:
        return []
    windows = [[] for _ in range(4)]
    for t, temperature in reversed(samples):
        if t >= end:
            continue
        if t < start:
            break
        windows[int((t - start) // WINDOW_SECONDS)].append(temperature)
    return [statistics.mean(window) for window in windows] if all(len(w) >= 26 for w in windows) else []


def choose_bracket_trial(measured):
    if not measured:
        return 25
    first = measured[25]
    if abs(first - TARGET_C) <= 0.2:
        return next((duty for duty in (20, 30) if duty not in measured), None)
    if len(measured) == 1:
        return 40 if first > TARGET_C else 15
    if all(temp > TARGET_C for temp in measured.values()):
        duty = max(measured) + 10
        return duty if duty <= 100 else None
    if all(temp < TARGET_C for temp in measured.values()):
        duty = min(measured) - 10
        return duty if duty > 0 else None
    return None


def stop_on_signal(signum, frame):
    raise KeyboardInterrupt(f"Received signal {signum}")


def run(args, path):
    started = time.monotonic()
    events = []
    result = {"plate_setting": args.plate, "started_at": timestamp(), "events": events,
              "outcome": "incomplete", "notes": args.notes,
              "powered_min_s": MIN_POWERED_SECONDS,
              "powered_max_s": WINDOWED_MAX_SECONDS if args.windowed else MAX_POWERED_SECONDS}
    if args.windowed:
        result.update(mode="full_speed_time_proportioning", window_s=WINDOW_SECONDS,
                      target_c=TARGET_C, baseline_c=args.baseline_c,
                      baseline_tolerance_c=BASELINE_TOLERANCE_C)
        if args.resume_from:
            result["resumed_from"] = str(args.resume_from)
            result["first_warm_start_accepted_by_operator"] = args.accept_first_warm_start
    else:
        result["pwm_hz"] = 1000
    try:
        with (
            serial.Serial(args.sensor, 115200, timeout=0.25, exclusive=True) as sensor,
            serial.Serial(args.fan, 115200, timeout=0.25, write_timeout=0.5, exclusive=True) as fan,
            (path / "trace.csv").open("x", newline="", buffering=1) as trace,
            (path / "sensor.log").open("x", buffering=1) as sensor_log,
            (path / "fan.log").open("x", buffering=1) as fan_log,
        ):
            writer = csv.writer(trace)
            writer.writerow(["captured_at", "elapsed_s", "phase", "phase_elapsed_s",
                             "fan_command_pct", "nrf_uptime_s", "nrf_interval_s",
                             "temperature_C", "humidity_pct", "sht_status"])
            previous_uptime = None
            last_valid = time.monotonic()

            def exchange(command, expected):
                fan_log.write(f"{timestamp()} > {command!r}\n")
                fan.write(command)
                deadline = time.monotonic() + 1.5
                while time.monotonic() < deadline:
                    line = fan.readline().decode(errors="replace").strip()
                    if not line:
                        continue
                    fan_log.write(f"{timestamp()} < {line}\n")
                    fields = line.split(",")
                    if len(fields) == 4 and fields[:3] == ["BASELINE_V1", str(expected), "1"]:
                        return int(fields[3])
                raise RuntimeError(f"No ESP32 acknowledgement for {command!r} at {expected}%")

            def phase(name, command, duty, minimum, maximum, reference=None, accept_warm=False):
                nonlocal previous_uptime, last_valid
                esp_ms = exchange(command, duty)
                start = time.monotonic()
                event = {"phase": name, "duty_pct": duty, "started_at": timestamp(),
                         "elapsed_s": round(start - started, 3), "esp_ms": esp_ms}
                events.append(event)
                print(f"{name} started at {duty}%", flush=True)
                samples = []
                next_heartbeat = start + 1.0
                next_update = 30
                trailing = None
                means = []
                while (now := time.monotonic()) - start < maximum:
                    if now - last_valid > 5:
                        raise RuntimeError("No valid SHT40 reading for five seconds")
                    if duty and now >= next_heartbeat:
                        exchange(b"K", duty)
                        next_heartbeat = time.monotonic() + 1.0
                    line = sensor.readline()
                    if not line:
                        continue
                    captured = timestamp()
                    now = time.monotonic()
                    elapsed = now - start
                    decoded = line.decode(errors="replace").strip()
                    sensor_log.write(f"{captured} {decoded}\n")
                    row = decoded.split(",")
                    if len(row) != 15:
                        continue
                    try:
                        uptime, temp, humidity = float(row[0]), float(row[9]), float(row[10])
                        status = int(row[14])
                    except ValueError:
                        continue
                    gap = None if previous_uptime is None else uptime - previous_uptime
                    previous_uptime = uptime
                    writer.writerow([captured, round(now - started, 3), name, round(elapsed, 3),
                                     duty, row[0], "" if gap is None else round(gap, 3),
                                     row[9], row[10], status])
                    if gap is not None and not 0 < gap <= 1.5:
                        raise RuntimeError(f"nRF timestamp discontinuity of {gap:.3f} s in {name}")
                    if status or not math.isfinite(temp):
                        continue
                    last_valid = now
                    if args.windowed:
                        samples.append((elapsed, temp))
                        means = complete_window_means(samples, elapsed)
                        trailing = statistics.mean(means) if means and max(means) - min(means) <= 0.2 else None
                        matched = duty > 0 or all(
                            abs(t - args.baseline_c) <= BASELINE_TOLERANCE_C + 1e-9
                            for t in means
                        )
                        if accept_warm and len(samples) >= 12:
                            temperatures = [t for _, t in samples]
                            trailing = statistics.mean(temperatures)
                            matched = abs(trailing - args.baseline_c) <= WARM_START_TOLERANCE_C + 1e-9
                    else:
                        samples.append((uptime, temp))
                        trailing = settled_temperature(samples)
                        matched = reference is None or (trailing is not None and abs(trailing - reference) <= 0.2)
                    if elapsed >= next_update:
                        stable = f", stable mean {trailing:.2f} C" if trailing is not None else ""
                        print(f"{name} {elapsed:.0f} s, latest {temp:.2f} C{stable}", flush=True)
                        next_update += 30
                    if elapsed >= minimum and trailing is not None and matched:
                        event.update(duration_s=round(elapsed, 3), stable_mean_c=round(trailing, 4),
                                     valid_samples=len(samples),
                                     outcome="operator_accepted_warm_start" if accept_warm else "settled")
                        if means:
                            event["final_window_means_c"] = [round(t, 4) for t in means]
                        print(f"{name} {event['outcome']} at {trailing:.2f} C after {elapsed:.0f} s", flush=True)
                        return trailing
                event.update(duration_s=round(time.monotonic() - start, 3), valid_samples=len(samples),
                             outcome="timed_out")
                if means:
                    event["final_window_means_c"] = [round(t, 4) for t in means]
                if not duty:
                    raise RuntimeError(f"{name} did not reach the required stable baseline")
                print(f"{name} reached the time limit before settling", flush=True)
                return None

            def trial(duty, label, accept_warm=False):
                phase(f"fan_off_before_{label}", b"S", 0, 15 if accept_warm else 120,
                      120 if accept_warm else 1500, accept_warm=accept_warm)
                return phase(label, bytes([128 + duty]), duty, MIN_POWERED_SECONDS, WINDOWED_MAX_SECONDS)

            try:
                exchange(b"S", 0)
                sensor.reset_input_buffer()
                if args.windowed:
                    measured = {}
                    if args.resume_from:
                        prior = json.loads(args.resume_from.read_text())
                        if prior.get("mode") != result["mode"] or prior.get("target_c") != TARGET_C:
                            raise ValueError("Cannot resume from a different experiment mode or target")
                        measured = {int(duty): temp for duty, temp in prior.get("prior_duty_means_c", {}).items()}
                        measured.update({e["duty_pct"]: e["stable_mean_c"] for e in prior["events"]
                                         if e["phase"].startswith("duty_") and e.get("outcome") == "settled"})
                        result["prior_duty_means_c"] = measured.copy()
                    accept_warm = args.accept_first_warm_start
                    while len(measured) < 6 and (duty := choose_bracket_trial(measured)) is not None:
                        temperature = trial(duty, f"duty_{duty:02d}", accept_warm)
                        accept_warm = False
                        if temperature is None:
                            result["outcome"] = "powered_phase_timeout"
                            return
                        measured[duty] = temperature
                    pairs = [(lo, hi) for lo in measured for hi in measured
                             if lo < hi and measured[lo] >= TARGET_C >= measured[hi]
                             and measured[lo] > measured[hi]]
                    if not pairs:
                        result["outcome"] = "no_bracket"
                        return
                    lo, hi = min(pairs, key=lambda pair: pair[1] - pair[0])
                    predicted = lo + (hi - lo) * (measured[lo] - TARGET_C) / (measured[lo] - measured[hi])
                    verification = round(predicted)
                    result["bracket_pct"] = [lo, hi]
                    result["estimated_holding_duty_pct"] = round(predicted, 2)
                    result["verification_duty_pct"] = verification
                    checked = measured.get(verification)
                    if checked is None:
                        checked = trial(verification, f"verify_{verification:02d}")
                    result["verification_temperature_c"] = checked
                    result["outcome"] = "completed" if checked is not None else "verification_timeout"
                else:
                    reference = phase("fan_off_baseline", b"?", 0, 180, 1200)
                    full = phase("fan_100", b"F", 100, MIN_POWERED_SECONDS, MAX_POWERED_SECONDS)
                    phase("fan_off_recovery", b"S", 0, 180, 1200, reference)
                    half = phase("fan_50", b"H", 50, MIN_POWERED_SECONDS, MAX_POWERED_SECONDS)
                    result["outcome"] = "completed" if full is not None and half is not None else "powered_phase_timeout"
            finally:
                esp_ms = exchange(b"S", 0)
                events.append({"phase": "fan_off_end", "started_at": timestamp(),
                               "duty_pct": 0, "esp_ms": esp_ms})
                print("ESP32 confirmed fan off", flush=True)
    except (Exception, KeyboardInterrupt) as error:
        result["outcome"] = "aborted"
        result["error"] = str(error)
        raise
    finally:
        result["ended_at"] = timestamp()
        with (path / "run.json").open("x") as output:
            json.dump(result, output, indent=2)
            output.write("\n")


if __name__ == "__main__":
    parser = argparse.ArgumentParser()
    parser.add_argument("--sensor", required=True)
    parser.add_argument("--fan", required=True)
    parser.add_argument("--plate", required=True)
    parser.add_argument("--notes", default="")
    parser.add_argument("--output", required=True, type=Path)
    parser.add_argument("--windowed", action="store_true")
    parser.add_argument("--baseline-c", type=float, default=BASELINE_C,
                        help="Fan-off reference for the windowed test, in °C (default: %(default)s)")
    parser.add_argument("--resume-from", type=Path)
    parser.add_argument("--accept-first-warm-start", action="store_true")
    args = parser.parse_args()
    if not math.isfinite(args.baseline_c):
        parser.error("--baseline-c must be finite")
    if args.accept_first_warm_start and not (args.windowed and args.resume_from):
        parser.error("--accept-first-warm-start requires --windowed and --resume-from")
    signal.signal(signal.SIGTERM, stop_on_signal)
    args.output.mkdir()
    run(args, args.output)
