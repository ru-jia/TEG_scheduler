"use strict";

const byId = (id) => document.getElementById(id);
const charts = [byId("temperature-chart"), byId("duty-chart")];
const selector = byId("run");
const frequencyPanel = byId("frequency-panel");
const numeric = (value) => value != null && String(value).trim() && Number.isFinite(Number(value))
  ? Number(value) : null;
const labeled = (value, unit, precision = 2) => value == null ? "—" : `${value.toFixed(precision)}${unit}`;
const palette = { raw: "#508ee0", feedback: "#163f78", prediction: "#8055ad", target: "#087a49", duty: "#ae611d" };
const clock = new Intl.DateTimeFormat(undefined, { hour: "2-digit", minute: "2-digit", second: "2-digit" });
const startClock = new Intl.DateTimeFormat(undefined, {
  year: "numeric", month: "short", day: "numeric", hour: "numeric", minute: "2-digit", second: "2-digit",
});
let current = null;
let tracking = null;
let listed = [];

function trialStartTime(firstActive) {
  const elapsed = numeric(firstActive?.seconds_from_start);
  const recordedAt = Date.parse(firstActive?.logged_at || "");
  return elapsed === null || !Number.isFinite(recordedAt) ? null : recordedAt - 1000 * elapsed;
}

function runStatus(run, latest) {
  if (!run) return "Waiting for the recorder to create a new run.";
  if (run.endReason === "completed") return "Run complete. The recorded trace is shown below.";
  if (run.endReason === "ble_disconnect") return "The BLE sensor link disconnected and the recorder stopped the trial.";
  if (run.endReason) return `Recorder ended: ${run.endReason.replaceAll("_", " ")}.`;
  if (!latest) return "Run folder created. Waiting for the first SHT40 reading.";
  if (!run.fresh) return "No new CSV readings. Showing the last recorded sample.";
  if (latest.phase === "baseline" && !run.commands.length) {
    return "Fan off. Waiting for a stable one-minute starting temperature above the target.";
  }
  if (latest.phase === "after") return "Finishing the recording.";
  return "Trial running. The report updates as each CSV row arrives.";
}

function drawChart(canvas, xRange, yRange, series, xSpacing, ySpacing, xLabel = String) {
  const width = canvas.clientWidth;
  const height = canvas.clientHeight;
  if (!width || !height) return;
  const ratio = window.devicePixelRatio || 1;
  canvas.width = Math.round(width * ratio);
  canvas.height = Math.round(height * ratio);
  const ctx = canvas.getContext("2d");
  ctx.scale(ratio, ratio);
  const area = { left: 45, right: width - 14, top: 12, bottom: height - 25 };
  const [xMin, xMax] = xRange;
  const [yMin, yMax] = yRange;
  const mapX = (x) => area.left + (x - xMin) / (xMax - xMin) * (area.right - area.left);
  const mapY = (y) => area.bottom - (y - yMin) / (yMax - yMin) * (area.bottom - area.top);

  ctx.font = "12px -apple-system, system-ui, sans-serif";
  ctx.fillStyle = "#4a5d77";
  ctx.strokeStyle = "#e0e7f0";
  ctx.lineWidth = 1;
  ctx.textAlign = "right";
  ctx.textBaseline = "middle";
  for (let y = yMin; y <= yMax + 1e-9; y += ySpacing) {
    const py = mapY(y);
    ctx.beginPath();
    ctx.moveTo(area.left, py);
    ctx.lineTo(area.right, py);
    ctx.stroke();
    ctx.fillText(Number(y.toFixed(1)), area.left - 8, py);
  }
  ctx.textAlign = "center";
  ctx.textBaseline = "top";
  for (let x = Math.ceil(xMin / xSpacing) * xSpacing; x <= xMax; x += xSpacing) {
    const px = mapX(x);
    ctx.beginPath();
    ctx.moveTo(px, area.top);
    ctx.lineTo(px, area.bottom);
    ctx.stroke();
    ctx.fillText(xLabel(x), Math.min(px, width - 15), area.bottom + 6);
  }

  ctx.save();
  ctx.beginPath();
  ctx.rect(area.left, area.top - 2, area.right - area.left, area.bottom - area.top + 4);
  ctx.clip();
  for (const { points, color, step, dashed, weight, markers } of series) {
    if (!points.length) continue;
    ctx.strokeStyle = color;
    ctx.fillStyle = color;
    ctx.lineWidth = weight || 1.8;
    ctx.setLineDash(dashed ? [6, 4] : []);
    ctx.beginPath();
    let prior = null;
    for (const [x, y] of points) {
      const px = mapX(x), py = mapY(y);
      if (prior == null) ctx.moveTo(px, py);
      else {
        if (step) ctx.lineTo(px, prior);
        ctx.lineTo(px, py);
      }
      prior = py;
    }
    if (points.length > 1) ctx.stroke();
    if (markers || points.length === 1) {
      for (const [x, y] of points) {
        ctx.beginPath();
        ctx.arc(mapX(x), mapY(y), 2.5, 0, Math.PI * 2);
        ctx.fill();
      }
    }
  }
  ctx.restore();
}

function drawPlots() {
  const complete = current?.endReason === "completed";
  const valid = (current?.samples || []).filter((r) =>
    r.sht_status === "0" && numeric(r.temperature_C) !== null && (!complete || r.phase !== "after"));
  const firstActive = valid.find((r) => r.phase === "active");
  const commandRows = (current?.commands || []).filter((r) => numeric(r.seconds_from_start) !== null);
  const hasStarted = firstActive || commandRows.length > 0;
  const latest = valid.at(-1);
  const origin = trialStartTime(firstActive) ?? Date.parse(latest?.logged_at || "");
  const timeOf = (r) => numeric(r.seconds_from_start) ?? (Date.parse(r.logged_at) - origin) / 1000;
  const lastTime = (complete ? numeric(current.duration) : null) ?? (latest ? timeOf(latest) : 0);
  const xMax = hasStarted ? Math.max(60, Math.ceil(lastTime / 60) * 60) : 0;
  const xRange = [-60, xMax];
  const spacing = xMax >= 360 ? 120 : xMax >= 150 ? 60 : 30;
  const raw = valid.map((r) => [timeOf(r), Number(r.temperature_C)]).filter(([t]) => Number.isFinite(t) && t >= -60);
  const prediction = current?.prediction?.points || [];
  const target = numeric(latest?.setpoint_C);
  const feedback = commandRows.filter((r) => Number(r.samples) > 0 && numeric(r.input_mean_C) !== null)
    .map((r) => [Number(r.seconds_from_start), Number(r.input_mean_C)]);
  const duty = commandRows.filter((r) => numeric(r.command_pct) !== null)
    .map((r) => [Number(r.seconds_from_start), Number(r.command_pct)]);
  const after = valid.find((r) => r.phase === "after");
  if (hasStarted) duty.unshift([-60, 0]);
  else if (latest) duty.push([-60, 0], [0, 0]);
  if (complete) duty.push([lastTime, duty.at(-1)?.[1] ?? 0], [lastTime, 0]);
  else if (after) duty.push([timeOf(after), 0], [lastTime, 0]);
  else if (duty.length && lastTime > duty.at(-1)[0]) duty.push([lastTime, duty.at(-1)[1]]);

  const values = [...raw, ...feedback, ...prediction].map((p) => p[1]);
  if (target !== null) values.push(target);
  if (!values.length) values.push(30, 42);
  const low = Math.min(...values), high = Math.max(...values);
  const ySpacing = high - low < 4 ? 1 : high - low < 14 ? 2 : 5;
  const yRange = [Math.floor((low - .35 * ySpacing) / ySpacing) * ySpacing,
    Math.ceil((high + .35 * ySpacing) / ySpacing) * ySpacing];
  drawChart(charts[0], xRange, yRange, [
    { points: raw, color: palette.raw, weight: 1.5 },
    { points: feedback, color: palette.feedback, weight: 2.5, markers: true },
    { points: prediction, color: palette.prediction, dashed: true, weight: 2.2 },
    { points: target === null ? [] : [[-60, target], [xMax, target]], color: palette.target, dashed: true },
  ], spacing, ySpacing);
  drawChart(charts[1], xRange, [0, 100], [{ points: duty, color: palette.duty, step: true }], spacing, 25);
  byId("axis-caption").textContent = hasStarted ? "Seconds from trial start" : "Seconds relative to latest reading";
}

function drawTracking() {
  if (!frequencyPanel.open) return;
  const detail = byId("tracking-detail");
  if (!tracking) {
    detail.textContent = "Waiting for the model. Reopen the preview if it was launched before the update.";
    return;
  }
  const gainsSource = tracking.fromRun ? "Logged gains" : "Demo gains";
  detail.textContent = `${gainsSource} Kp = ${tracking.kp}, Ki = ${tracking.ki}. The plant is linearized near ${tracking.operatingTemperature} °C. The plot ends at ${tracking.nyquist.toFixed(3)} rad/s, the 30-second sample Nyquist limit.`;
  const frequency = (power) => String(10 ** power);
  for (const [id, points, tickSize] of [
    ["magnitude-chart", tracking.magnitude, 10], ["phase-chart", tracking.phase, 90],
  ]) {
    const values = points.map((point) => point[1]);
    const range = [Math.floor((Math.min(0, ...values) + 1e-9) / tickSize) * tickSize,
      Math.ceil((Math.max(0, ...values) - 1e-9) / tickSize) * tickSize];
    drawChart(byId(id), tracking.xRange, range,
      [{ points, color: palette.prediction, weight: 2.25 }], 1, tickSize, frequency);
  }
}

function renderMetrics(run) {
  const m = run?.metrics;
  const complete = run?.endReason === "completed";
  byId("metrics-status").textContent = complete ? "Completed trial"
    : run?.endReason ? "Partial trial" : m ? "Live estimates" : "Waiting for the trial";
  byId("metric-cooldown").textContent = labeled(m?.cooldown, " s", 1);
  byId("metric-cooldown-note").textContent = m?.t90 == null
    ? "First crossings in the raw readings."
    : `90% reached at ${m.t90.toFixed(1)} s from start.`;
  byId("metric-error").textContent = m?.meanError == null
    ? "—" : `${m.meanError >= 0 ? "+" : ""}${m.meanError.toFixed(2)} °C`;
  byId("metric-mae").textContent = labeled(m?.meanAbsError, " °C");
  byId("metric-undershoot").textContent = labeled(m?.undershoot, " °C");
  byId("metric-ripple").textContent = labeled(m?.ripple, " °C");

  byId("metric-settling").textContent = m?.settling != null
    ? labeled(m.settling, " s", 1) : complete ? "Did not settle" : "—";
  let note = "Requires four consecutive 30-second windows.";
  if (m?.settling != null) {
    note = complete ? "Stayed in band through completion." : "Provisional. Can change if the mean leaves the band.";
  } else if (run?.endReason && !complete) {
    note = "Trial ended before settling could be confirmed.";
  } else if (m && !complete) {
    note = `${m.inBandWindows} of ${m.settlingWindows} consecutive windows in band.`;
  }
  byId("metric-settling-note").textContent = note;
}

function render(snapshot) {
  current = snapshot.run;
  tracking = snapshot.tracking;
  if (listed.join("\n") !== snapshot.runs.join("\n")) {
    const selection = selector.value;
    listed = snapshot.runs;
    selector.replaceChildren(new Option("Follow newest run", ""), ...listed.map((name) => new Option(name, name)));
    selector.value = listed.includes(selection) ? selection : "";
  }
  const complete = current?.endReason === "completed";
  const samples = (current?.samples || []).filter((row) => !complete || row.phase !== "after");
  const latest = samples.at(-1);
  const startedAt = trialStartTime(samples.find((r) => r.phase === "active"));
  const latestActive = samples.findLast((r) => r.phase === "active");
  const command = current?.commands?.at(-1);
  const commanding = command && !current.endReason && latest?.phase !== "after";
  const elapsed = numeric(latestActive?.seconds_from_start) ?? (commanding ? 0 : null);
  const seconds = (complete ? numeric(current.duration) : null) ?? Math.floor(elapsed);
  byId("status-detail").textContent = runStatus(current, latest);
  byId("temperature").textContent = labeled(numeric(latest?.temperature_C), " °C");
  byId("target").textContent = labeled(numeric(latest?.setpoint_C), " °C");
  byId("duty").textContent = labeled(commanding ? numeric(command.command_pct) : latest ? 0 : null, "%", 1);
  const onMs = commanding ? numeric(command.on_ms) : null;
  byId("duty-detail").textContent = onMs !== null
    ? `Window ${command.window} · ${(onMs / 1000).toFixed(1)} s on of 30 s`
    : current?.endReason || latest?.phase === "after" ? "Trial ended"
    : latest?.phase === "baseline" ? "Fan off during baseline" : "30-second control windows";
  byId("elapsed").textContent = elapsed === null ? "—" : `${Math.floor(seconds / 60)}:${String(seconds % 60).padStart(2, "0")}`;
  byId("started-at").textContent = startedAt === null ? "Waiting for trial start" : `Started ${startClock.format(startedAt)}`;
  const prediction = current?.prediction;
  const signed = prediction && `${prediction.lastError >= 0 ? "+" : ""}${prediction.lastError.toFixed(2)}`;
  byId("prediction-detail").textContent = prediction
    ? `Prediction uses the logged fan GPIO command. Latest measured minus predicted: ${signed} °C. Run RMSE: ${prediction.rmse.toFixed(2)} °C (${prediction.count} samples).`
    : "Thermal prediction begins when the fan trial starts.";
  renderMetrics(current);
  byId("log-name").textContent = current ? `${current.name}/trace.csv` : "";
  const table = byId("samples");
  table.replaceChildren();
  for (const row of samples.slice(-8).reverse()) {
    const t = Date.parse(row.logged_at);
    const values = [
      Number.isFinite(t) ? clock.format(t) : "—", row.phase,
      labeled(numeric(row.temperature_C), ""), labeled(numeric(row.setpoint_C), ""),
      labeled(numeric(row.command_pct), "", 1), row.fan_on === "1" ? "On" : "Off",
    ];
    const tr = table.insertRow();
    for (const value of values) tr.insertCell().textContent = value;
  }
  if (!samples.length) {
    const cell = table.insertRow().insertCell();
    cell.colSpan = 6;
    cell.textContent = "Waiting for readings";
  }
  drawPlots();
  drawTracking();
}

let timer;
let requestId = 0;
async function refresh() {
  clearTimeout(timer);
  const id = ++requestId;
  try {
    const response = await fetch(`/api/preview?run=${encodeURIComponent(selector.value)}`, { cache: "no-store" });
    if (!response.ok) throw new Error(`HTTP ${response.status}`);
    const data = await response.json();
    if (id === requestId) render(data);
  } catch {
    if (id === requestId) byId("status-detail").textContent = "Preview disconnected. Reconnecting to the local recorder view…";
  } finally {
    if (id === requestId) timer = setTimeout(refresh, 1500);
  }
}

selector.addEventListener("change", refresh);
frequencyPanel.addEventListener("toggle", drawTracking);
new ResizeObserver(drawPlots).observe(charts[0]);
new ResizeObserver(drawTracking).observe(byId("magnitude-chart"));
refresh();
