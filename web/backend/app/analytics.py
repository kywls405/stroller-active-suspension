from __future__ import annotations

import math
import statistics
from typing import Any, Iterable


AXES = ("x", "y", "z")


def _finite(values: Iterable[float | None]) -> list[float]:
    return [float(value) for value in values if value is not None and math.isfinite(value)]


def summarize(values: Iterable[float | None], *, remove_mean: bool = False) -> dict[str, float | None]:
    clean = _finite(values)
    if not clean:
        return {"mean": None, "stddev": None, "rms": None, "peak_to_peak": None}
    mean = statistics.fmean(clean)
    dynamic = [value - mean for value in clean] if remove_mean else clean
    rms = math.sqrt(statistics.fmean(value * value for value in dynamic))
    return {
        "mean": mean,
        "stddev": statistics.pstdev(clean) if len(clean) > 1 else 0.0,
        "rms": rms,
        "peak_to_peak": max(clean) - min(clean),
    }


def vibration_summary(payloads: list[dict[str, Any]]) -> dict[str, Any]:
    result: dict[str, Any] = {"chassis": {}, "seat": {}}
    magnitudes: dict[str, list[float]] = {"chassis": [], "seat": []}

    for location in ("chassis", "seat"):
        axis_series: list[list[float | None]] = [[], [], []]
        for payload in payloads:
            accel = payload.get(location, {}).get("accel_mps2", [None, None, None])
            if len(accel) != 3:
                continue
            for axis in range(3):
                axis_series[axis].append(accel[axis])
            if all(value is not None and math.isfinite(value) for value in accel):
                magnitudes[location].append(math.sqrt(sum(float(value) ** 2 for value in accel)))

        for axis, values in zip(AXES, axis_series, strict=True):
            result[location][axis] = summarize(values, remove_mean=True)
        result[location]["magnitude"] = summarize(magnitudes[location], remove_mean=True)

    chassis_rms = result["chassis"]["magnitude"]["rms"]
    seat_rms = result["seat"]["magnitude"]["rms"]
    if chassis_rms is None or seat_rms is None or abs(chassis_rms) < 1e-9:
        transmissibility = None
        reduction_percent = None
    else:
        transmissibility = seat_rms / chassis_rms
        reduction_percent = (1 - transmissibility) * 100

    result["transmissibility"] = transmissibility
    result["reduction_percent"] = reduction_percent
    result["sample_count"] = len(payloads)
    return result

