from __future__ import annotations

import json
from pathlib import Path

import pytest
from pydantic import ValidationError

from app.models import ActiveSuspensionRequest, Telemetry


SAMPLE_PATH = Path(__file__).resolve().parents[2] / "shared" / "sample-telemetry.json"


def sample() -> dict:
    return json.loads(SAMPLE_PATH.read_text(encoding="utf-8"))


def test_valid_sample() -> None:
    assert Telemetry.model_validate(sample()).device_id == "stroller-01"


def test_rejects_wrong_vector_length() -> None:
    payload = sample()
    payload["motors"]["duty"] = [0.1, 0.2]
    with pytest.raises(ValidationError):
        Telemetry.model_validate(payload)


def test_preserves_fl_fr_rl_rr_motor_channel_order() -> None:
    payload = sample()
    payload["motors"]["duty"] = [0.11, 0.22, -0.33, -0.44]
    payload["motors"]["count"] = [101, 202, 303, 404]

    parsed = Telemetry.model_validate(payload)

    assert parsed.motors.duty == [0.11, 0.22, -0.33, -0.44]
    assert parsed.motors.count == [101, 202, 303, 404]


def test_rejects_non_finite_number() -> None:
    payload = sample()
    payload["seat"]["accel_mps2"][0] = float("nan")
    with pytest.raises(ValidationError):
        Telemetry.model_validate(payload)


def test_accepts_seat_only_sample_without_stm32() -> None:
    payload = sample()
    payload["stm32_time_us"] = None
    payload["system"] = {"state": None, "mode": None, "fault": None}
    payload["chassis"] = {
        "accel_mps2": [None, None, None],
        "gyro_rads": [None, None, None],
        "rpy_deg": None,
    }
    payload["motors"] = {
        "duty": [None, None, None, None],
        "count": [None, None, None, None],
        "speed_cps": [None, None, None, None],
        "target": [None, None, None, None],
        "error": [None, None, None, None],
        "enabled": [None, None, None, None],
        "limit_active": [None, None, None, None],
    }
    payload["timing"] = {"control_period_us": None, "stm32_tx_drop_count": None}
    payload["links"].update(
        stm32_uart_ok=False,
        stm32_packet_age_ms=None,
        stm32_packet_loss=None,
    )

    parsed = Telemetry.model_validate(payload)
    assert parsed.stm32_time_us is None
    assert parsed.seat.accel_mps2[2] == pytest.approx(9.76)


def test_active_suspension_request_is_strict() -> None:
    request = ActiveSuspensionRequest.model_validate({"enabled": True})
    assert request.device_id == "stroller-01"
    assert request.enabled is True
    with pytest.raises(ValidationError):
        ActiveSuspensionRequest.model_validate({"enabled": 1})
