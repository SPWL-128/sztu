"""Truth-only metrics for the arm-motion / base-still acceptance gate."""

from __future__ import annotations

import math

DEFAULT_BASE_STILL_THRESHOLDS = {
    "max_speed_mps": 0.02,
    "max_yaw_rate_radps": 0.02,
    "max_displacement_m": 0.02,
    "max_yaw_change_rad": 0.02,
    "min_samples": 5,
}


def _wrap(angle: float) -> float:
    return math.atan2(math.sin(angle), math.cos(angle))


def _number(sample: dict, key: str) -> float | None:
    value = sample.get(key)
    if value is None:
        return None
    try:
        number = float(value)
    except (TypeError, ValueError):
        return None
    return number if math.isfinite(number) else None


def _finite_difference(values: list[tuple[float, float]],
                       wrap: bool = False) -> float:
    maximum = 0.0
    for (t0, v0), (t1, v1) in zip(values, values[1:]):
        dt = t1 - t0
        if dt <= 1e-9:
            continue
        delta = _wrap(v1 - v0) if wrap else (v1 - v0)
        maximum = max(maximum, abs(delta) / dt)
    return maximum


def evaluate_base_still(samples: list[dict],
                        thresholds: dict | None = None) -> dict:
    limits = dict(DEFAULT_BASE_STILL_THRESHOLDS)
    if thresholds:
        for key, value in thresholds.items():
            if key in limits:
                limits[key] = float(value)

    if not samples:
        return {
            "result": "UNKNOWN",
            "samples": 0,
            "duration_s": 0.0,
            "max_speed_mps": None,
            "max_yaw_rate_radps": None,
            "max_displacement_m": None,
            "max_yaw_change_rad": None,
            "thresholds": limits,
            "reason": "no truth samples in arm-motion window",
        }

    times: list[float] = []
    positions: list[tuple[float, float]] = []
    yaws: list[float] = []
    speeds: list[float] = []
    yaw_rates: list[float] = []
    for index, sample in enumerate(samples):
        t = _number(sample, "t")
        x = _number(sample, "x")
        y = _number(sample, "y")
        yaw = _number(sample, "yaw")
        if t is None or x is None or y is None:
            continue
        times.append(t)
        positions.append((x, y))
        if yaw is not None:
            yaws.append(yaw)
        speed = _number(sample, "speed")
        if speed is None:
            vx = _number(sample, "vx")
            vy = _number(sample, "vy")
            speed = (math.hypot(vx, vy)
                     if vx is not None and vy is not None else None)
        if speed is not None:
            speeds.append(abs(speed))
        yaw_rate = _number(sample, "wz")
        if yaw_rate is not None:
            yaw_rates.append(abs(yaw_rate))

    count = len(positions)
    if count == 0:
        return {
            "result": "UNKNOWN",
            "samples": 0,
            "duration_s": 0.0,
            "max_speed_mps": None,
            "max_yaw_rate_radps": None,
            "max_displacement_m": None,
            "max_yaw_change_rad": None,
            "thresholds": limits,
            "reason": "truth samples missing t/x/y",
        }

    x0, y0 = positions[0]
    displacement = max(math.hypot(x - x0, y - y0) for x, y in positions)
    if speeds:
        max_speed = max(speeds)
    else:
        max_speed = _finite_difference(
            [(times[i], math.hypot(*positions[i])) for i in range(count)])

    if yaws:
        yaw0 = yaws[0]
        yaw_change = max(abs(_wrap(yaw - yaw0)) for yaw in yaws)
        max_yaw_rate = max(yaw_rates) if yaw_rates else _finite_difference(
            [(times[i], yaws[i]) for i in range(count)], wrap=True)
    else:
        yaw_change = None
        max_yaw_rate = None

    duration = (times[-1] - times[0]) if len(times) >= 2 else 0.0
    metrics = {
        "max_speed_mps": round(max_speed, 6),
        "max_yaw_rate_radps": (round(max_yaw_rate, 6)
                               if max_yaw_rate is not None else None),
        "max_displacement_m": round(displacement, 6),
        "max_yaw_change_rad": (round(yaw_change, 6)
                               if yaw_change is not None else None),
    }

    if count < int(limits["min_samples"]):
        result = "UNKNOWN"
        reason = (f"only {count} truth samples; "
                  f"need >= {int(limits['min_samples'])}")
    else:
        violations = []
        for key, value in metrics.items():
            if value is None:
                violations.append(key)
                continue
            limit_key = key
            if value > limits[limit_key]:
                violations.append(f"{key}={value:.4f} > {limits[limit_key]}")
        result = "FAIL" if violations else "PASS"
        reason = "; ".join(violations)

    return {
        "result": result,
        "samples": count,
        "duration_s": round(duration, 3),
        **metrics,
        "thresholds": limits,
        "reason": reason,
    }
