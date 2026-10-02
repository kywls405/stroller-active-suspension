from __future__ import annotations

import csv
import io
from typing import Any


MOTORS = ("fl", "fr", "rl", "rr")
AXES = ("x", "y", "z")


def _put_vector(row: dict[str, Any], prefix: str, values: list[Any] | None, labels: tuple[str, ...]) -> None:
    values = values or [None] * len(labels)
    for label, value in zip(labels, values, strict=True):
        row[f"{prefix}_{label}"] = value


def flatten_sample(sample: dict[str, Any]) -> dict[str, Any]:
    data = sample["data"]
    metrics = sample.get("metrics", {})
    row: dict[str, Any] = {
        "server_time_ms": sample["server_time_ms"],
        "arduino_time_us": data["arduino_time_us"],
        "stm32_time_us": data["stm32_time_us"],
        "sequence": data["seq"],
        "schema_version": data["schema_version"],
        "device_id": data["device_id"],
        "state": data["system"]["state"],
        "mode": data["system"]["mode"],
        "fault": data["system"]["fault"],
        "control_period_us": data["timing"]["control_period_us"],
        "stm32_tx_drop_count": data["timing"]["stm32_tx_drop_count"],
        "stm32_uart_ok": data["links"]["stm32_uart_ok"],
        "stm32_packet_age_ms": data["links"]["stm32_packet_age_ms"],
        "stm32_packet_loss": data["links"]["stm32_packet_loss"],
        "wifi_rssi_dbm": data["links"]["wifi_rssi_dbm"],
        "backend_packet_loss_total": metrics.get("packet_loss_total"),
        "backend_rate_hz": metrics.get("backend_rate_hz"),
        "arduino_time_unwrapped_us": metrics.get("arduino_time_unwrapped_us"),
        "stm32_time_unwrapped_us": metrics.get("stm32_time_unwrapped_us"),
    }
    for source in ("chassis", "seat"):
        _put_vector(row, f"{source}_accel_mps2", data[source]["accel_mps2"], AXES)
        _put_vector(row, f"{source}_gyro_rads", data[source]["gyro_rads"], AXES)
        _put_vector(row, f"{source}_rpy_deg", data[source]["rpy_deg"], AXES)
    for key in ("duty", "count", "speed_cps", "target", "error", "enabled", "limit_active"):
        _put_vector(row, f"motor_{key}", data["motors"][key], MOTORS)
    return row


def samples_to_csv(samples: list[dict[str, Any]]) -> str:
    rows = [flatten_sample(sample) for sample in samples]
    if not rows:
        return ""
    buffer = io.StringIO(newline="")
    writer = csv.DictWriter(buffer, fieldnames=list(rows[0]))
    writer.writeheader()
    writer.writerows(rows)
    return buffer.getvalue()

