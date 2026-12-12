#!/usr/bin/env python3
"""Serve the latest fan trial CSVs on loopback for the bench demo."""

import argparse
import cmath
import csv
from datetime import datetime
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
import io
import json
import math
from pathlib import Path
import signal
from statistics import mean
import subprocess
import sys
import threading
import time
from urllib.parse import parse_qs, urlsplit
import webbrowser

from preview_metrics import review_metrics


ROOT = Path(__file__).resolve().parent
PLANT = json.loads((ROOT / "preview-plant.json").read_text())
ASSETS = {
    "/": ("preview.html", "text/html"),
    "/preview.css": ("preview.css", "text/css"),
    "/preview.js": ("preview.js", "text/javascript"),
}


def csv_rows(path):
    try:
        data = path.read_bytes()
    except FileNotFoundError:
        return []
    # A request can arrive while the recorder is writing its newest row.
    complete = data[:data.rfind(b"\n") + 1]
    return list(csv.DictReader(io.StringIO(complete.decode("utf-8-sig"))))


def run_folders(runs):
    return sorted(
        (p for p in runs.glob("*") if p.is_dir() and not p.is_symlink()),
        key=lambda p: p.name,
        reverse=True,
    )


def serial_events(folder):
    try:
        return [
            line.partition(" ")[2].split(",") for line in (folder / "serial.log").read_text().splitlines()
        ]
    except FileNotFoundError:
        return []


def logged_gains(events, metadata):
    values = (metadata.get("Kp"), metadata.get("Ki"))
    if None in values:
        config = next((row for row in reversed(events) if len(row) == 9 and row[0] == "CONFIG"), None)
        if config:
            values = tuple(config[2:4])
    try:
        kp, ki = map(float, values)
    except (TypeError, ValueError):
        return None
    if all(math.isfinite(value) and value >= 0 for value in (kp, ki)) and (kp or ki):
        return kp, ki
    return None


def tracking_response(kp, ki):
    period = PLANT["sample_seconds"]
    a, b1, b0 = (PLANT[key] for key in ("pole", "b1", "b0"))
    # Match the local gain used by the poster Bode plot.
    scale = PLANT["poster_gain_C_per_duty_point"] * (1 - a) / abs(b1 + b0)
    log_low, log_high = -4, math.log10(math.pi / period)
    magnitude, phase = [], []
    phase_offset = 0.0
    for point in range(601):
        x = log_low + (log_high - log_low) * point / 600
        z = cmath.exp(1j * 10**x * period)
        controller = kp + ki * period * z / (z - 1)
        cooling = -scale * (b1 * z + b0) / (z * (z - a))
        loop = controller * cooling
        response = loop / (1 + loop)
        magnitude.append([x, 20 * math.log10(abs(response))])
        phase_deg = math.degrees(cmath.phase(response)) + phase_offset
        if phase:
            difference = phase_deg - phase[-1][1]
            correction = 360 * round(difference / 360)
            phase_offset -= correction
            phase_deg -= correction
        phase.append([x, phase_deg])
    return {
        "kp": kp, "ki": ki, "operatingTemperature": PLANT["operating_temperature_C"],
        "magnitude": magnitude, "phase": phase, "xRange": [log_low, log_high],
        "nyquist": math.pi / period,
    }


def fan_off_reference(samples, first_active, metadata):
    reference = metadata.get("Initial fan-off mean °C")
    if reference and reference != "None":
        return float(reference)
    if first_active is None:
        return None
    # Estimate the same fan-off reference from the final minute until run.txt is ready.
    started_at = (datetime.fromisoformat(first_active["logged_at"]).timestamp()
                  - float(first_active["seconds_from_start"]))
    baseline = [
        float(row["temperature_C"]) for row in samples
        if row["phase"] == "baseline" and row["sht_status"] == "0"
        and started_at - 60 <= datetime.fromisoformat(row["logged_at"]).timestamp() <= started_at
    ]
    return mean(baseline) if baseline else None


def thermal_prediction(active, commands, events, fan_off):
    start_index = next((index for index, row in enumerate(events)
                        if len(row) == 3 and row[0] == "START" and row[1].isdigit()), None)
    if not active or not commands or start_index is None or fan_off is None:
        return None
    temperature = float(commands[0]["input_mean_C"])
    start_ms = int(events[start_index][1])
    edges = [
        (((int(row[1]) - start_ms) % 2**32) / 1000, row[2] == "1")
        for row in events[start_index + 1:] if len(row) == 3 and row[0] == "FAN"
        and row[1].isdigit() and row[2] in ("0", "1")
    ]
    if not edges:
        return None
    model = PLANT["switched"]
    full_fan = fan_off - model["full_fan_drop_C"]
    elapsed, edge_index, on = 0.0, 0, False
    points, errors = [], []

    def advance(t, seconds, fan_on):
        equilibrium = full_fan if fan_on else fan_off
        tau = model["fan_on_time_constant_s"] if fan_on else model["fan_off_time_constant_s"]
        return equilibrium + (t - equilibrium) * math.exp(-seconds / tau)

    for at, measured in active:
        if at < elapsed:
            continue
        while edge_index < len(edges) and edges[edge_index][0] <= at:
            edge_time, new_state = edges[edge_index]
            temperature = advance(temperature, edge_time - elapsed, on)
            elapsed, on = edge_time, new_state
            edge_index += 1
        temperature = advance(temperature, at - elapsed, on)
        elapsed = at
        points.append([at, temperature])
        errors.append(measured - temperature)
    if not errors:
        return None
    return {
        "points": points, "count": len(errors),
        "rmse": math.sqrt(mean(error**2 for error in errors)), "lastError": errors[-1],
    }


def run_snapshot(runs, requested, previous):
    folders = run_folders(runs)
    if requested:
        folder = next((p for p in folders if p.name == requested), None)
    else:
        folder = next((p for p in folders if p.name not in previous), None)
    result = {"runs": [p.name for p in folders], "run": None}
    if folder is None:
        result["tracking"] = tracking_response(8, 0.06)
        return result

    notes = folder / "run.txt"
    try:
        metadata = dict(
            line.split(": ", 1) for line in notes.read_text().splitlines() if ": " in line
        )
    except FileNotFoundError:
        metadata = {}
    trace = folder / "trace.csv"
    samples = csv_rows(trace)
    commands = csv_rows(folder / "controller.csv")
    events = serial_events(folder)
    active_rows = [row for row in samples if row["phase"] == "active" and row["sht_status"] == "0"
                   and math.isfinite(float(row["temperature_C"]))]
    first_active = active_rows[0] if active_rows else None
    active = [(float(row["seconds_from_start"]), float(row["temperature_C"])) for row in active_rows]
    initial = fan_off_reference(samples, first_active, metadata)
    end_event = next((row for row in reversed(events) if len(row) == 3 and row[0] == "END"), None)
    end_reason = metadata.get("End reason") or (end_event[2] if end_event else None)
    config = next((row for row in reversed(events) if len(row) == 9 and row[0] == "CONFIG"), None)
    duration = metadata.get("Run s")
    if duration is None and config and config[8].isdigit():
        duration = int(config[8]) / 1000
    metrics = None
    if first_active:
        metrics = review_metrics(active, commands, initial, float(first_active["setpoint_C"]),
                                 end_reason, float(duration) if duration is not None else None)
    try:
        fresh = time.time() - trace.stat().st_mtime < 6
    except FileNotFoundError:
        fresh = False
    result["run"] = {
        "name": folder.name,
        "fresh": fresh,
        "endReason": end_reason,
        "duration": duration,
        "samples": samples,
        "commands": commands,
        "prediction": thermal_prediction(active, commands, events, initial),
        "metrics": metrics,
    }
    gains = logged_gains(events, metadata)
    result["tracking"] = tracking_response(*(gains or (8, 0.06)))
    result["tracking"]["fromRun"] = gains is not None
    return result


def handler_for(runs, previous):
    class PreviewHandler(BaseHTTPRequestHandler):
        def do_GET(self):
            url = urlsplit(self.path)
            if url.path == "/api/preview":
                choice = parse_qs(url.query).get("run", [None])[0]
                content = json.dumps(run_snapshot(runs, choice, previous)).encode()
                mime = "application/json"
            elif url.path in ASSETS:
                filename, mime = ASSETS[url.path]
                content = (ROOT / filename).read_bytes()
            else:
                self.send_error(404)
                return
            self.send_response(200)
            self.send_header("Content-Type", f"{mime}; charset=utf-8")
            self.send_header("Content-Length", str(len(content)))
            self.send_header("Cache-Control", "no-store")
            self.end_headers()
            self.wfile.write(content)

        def log_message(self, format, *args):
            pass

    return PreviewHandler


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--runs", type=Path, default=ROOT / "runs")
    parser.add_argument("--open", action="store_true", help="Open the preview in the default browser")
    parser.add_argument("--demo", action="store_true", help="Open the preview and launch the recorder")
    parser.add_argument("recorder_args", nargs="*", help="Optional target and serial ports for the recorder")
    args = parser.parse_args()
    previous = {p.name for p in run_folders(args.runs)} if args.demo else set()

    with ThreadingHTTPServer(("127.0.0.1", 0), handler_for(args.runs, previous)) as server:
        url = f"http://127.0.0.1:{server.server_port}/"
        print(f"CSV preview: {url}", flush=True)
        if args.open or args.demo:
            webbrowser.open(url)
        if not args.demo:
            try:
                server.serve_forever()
            except KeyboardInterrupt:
                pass
            return 0

        worker = threading.Thread(target=server.serve_forever, daemon=True)
        worker.start()
        try:
            # Terminal sends Ctrl+C to both processes. The recorder handles its
            # own stop, and the preview stays open to show the saved trace.
            prior_handler = signal.signal(signal.SIGINT, lambda _signum, _frame: None)
            try:
                result = subprocess.run([str(ROOT / "record-trial.command"), *args.recorder_args])
            finally:
                signal.signal(signal.SIGINT, prior_handler)
            if sys.stdin.isatty():
                input("Press Enter when you’re done viewing the run. ")
            return result.returncode
        except (KeyboardInterrupt, EOFError):
            return 130
        finally:
            server.shutdown()


if __name__ == "__main__":
    sys.exit(main())
