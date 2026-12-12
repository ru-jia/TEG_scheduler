"""Live performance metrics for the fan bench."""

from statistics import mean


SETTLING_BAND_C = 0.3
SETTLING_WINDOWS = 4


def review_metrics(active, commands, initial, target, reason, duration):
    if not active:
        return None
    if reason == "completed" and duration is not None:
        active = [(t, value) for t, value in active if t < duration]
        if not active:
            return None

    t10 = t90 = None
    if initial is not None and initial > target:
        threshold10 = initial + 0.1 * (target - initial)
        threshold90 = initial + 0.9 * (target - initial)
        t10 = next((t for t, value in active if value <= threshold10), None)
        t90 = next((t for t, value in active if value <= threshold90), None)

    # A following command closes a window. At completion the declared trial
    # duration closes the last window. Missing windows break settling streaks.
    boundaries = [float(row["seconds_from_start"]) for row in commands]
    if reason == "completed" and duration is not None:
        boundaries = [start for start in boundaries if start < duration] + [duration]
    windows = []
    for start, end in zip(boundaries, boundaries[1:]):
        readings = [value for t, value in active if start <= t < end]
        windows.append((start, mean(readings) if len(readings) >= 20 else None))
    streak = 0
    for _, temperature in reversed(windows):
        if temperature is None or abs(temperature - target) > SETTLING_BAND_C + 1e-9:
            break
        streak += 1
    settled = None
    if reason in (None, "completed") and streak >= SETTLING_WINDOWS:
        settled = windows[-streak][0]

    errors = [value - target for start, value in windows if start >= 120 and value is not None]
    window_temperatures = [value for _, value in windows if value is not None]
    end = duration if reason == "completed" and duration is not None else active[-1][0]
    # Leave warm-up and the initial cooldown out of the recent ripple estimate.
    recent = [value for t, value in active if end - 180 <= t <= end] if end >= 300 else []
    return {
        "cooldown": t90 - t10 if t10 is not None and t90 is not None else None,
        "t90": t90,
        "settling": settled,
        "inBandWindows": streak,
        "settlingWindows": SETTLING_WINDOWS,
        "meanError": mean(errors) if errors else None,
        "meanAbsError": mean(abs(error) for error in errors) if errors else None,
        "undershoot": max(0.0, target - min(window_temperatures)) if window_temperatures else None,
        "ripple": max(recent) - min(recent) if len(recent) >= 140 else None,
    }
