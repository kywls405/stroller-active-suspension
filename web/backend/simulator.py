from __future__ import annotations

import argparse
import asyncio
import json
import math
import random
import time

import websockets


def make_sample(sequence: int, started_at: float, *, device_id: str) -> dict[str, object]:
    elapsed = time.perf_counter() - started_at
    phase = elapsed * math.tau * 1.25
    bump = 0.85 * math.sin(phase) + 0.22 * math.sin(phase * 2.7)
    seat_bump = 0.43 * math.sin(phase - 0.14) + 0.10 * math.sin(phase * 2.7 - 0.3)
    noise = lambda scale: random.uniform(-scale, scale)
    arduino_time_us = int(elapsed * 1_000_000) & 0xFFFFFFFF
    base_count = int(elapsed * 48)
    duty = [
        0.14 + 0.06 * math.sin(phase + offset)
        for offset in (0.0, 0.35, math.pi, math.pi + 0.35)
    ]
    counts = [base_count + 5, base_count, -base_count + 4, -base_count]
    speeds = [48 + bump * 8, 47 + bump * 7, -46 - bump * 6, -47 - bump * 7]
    targets = [base_count + 25, base_count + 25, -base_count + 20, -base_count + 20]
    return {
        "type": "stroller_telemetry",
        "schema_version": 1,
        "device_id": device_id,
        "seq": sequence & 0xFFFFFFFF,
        "arduino_time_us": arduino_time_us,
        "stm32_time_us": max(0, arduino_time_us - 1_600),
        "system": {"state": 3, "mode": 2, "fault": 0},
        "chassis": {
            "accel_mps2": [bump + noise(0.03), 0.18 * math.sin(phase * 0.6), 9.81 + bump * 0.32],
            "gyro_rads": [0.05 * math.sin(phase), 0.09 * math.cos(phase), noise(0.01)],
            "rpy_deg": None,
        },
        "seat": {
            "accel_mps2": [seat_bump + noise(0.02), 0.09 * math.sin(phase * 0.6 - 0.1), 9.81 + seat_bump * 0.25],
            "gyro_rads": [0.025 * math.sin(phase - 0.1), 0.045 * math.cos(phase - 0.1), noise(0.006)],
            "rpy_deg": [0.5 * math.sin(phase * 0.2), -0.35 * math.cos(phase * 0.2), 2.8],
        },
        "motors": {
            "duty": duty,
            "count": counts,
            "speed_cps": speeds,
            "target": targets,
            "error": [target - count for target, count in zip(targets, counts, strict=True)],
            "enabled": [True, True, True, True],
            "limit_active": [False, False, False, False],
        },
        "timing": {"control_period_us": 2000, "stm32_tx_drop_count": 0},
        "links": {
            "stm32_uart_ok": True,
            "stm32_packet_age_ms": 2.0 + random.uniform(0, 1.5),
            "stm32_packet_loss": 0,
            "wifi_rssi_dbm": -47 + random.randint(-2, 2),
        },
    }


async def run(url: str, device_id: str, token: str, rate_hz: float) -> None:
    websocket_url = f"{url.rstrip('/')}/ws/device/{device_id}?token={token}"
    sequence = 0
    started_at = time.perf_counter()
    period = 1 / rate_hz
    while True:
        try:
            async with websockets.connect(websocket_url, max_size=65_536) as socket:
                print(f"simulator connected: {websocket_url}")
                next_send = time.perf_counter()
                while True:
                    sample = make_sample(sequence, started_at, device_id=device_id)
                    await socket.send(json.dumps(sample, allow_nan=False, separators=(",", ":")))
                    sequence += 1
                    next_send += period
                    await asyncio.sleep(max(0, next_send - time.perf_counter()))
        except (OSError, websockets.ConnectionClosed) as exc:
            print(f"simulator reconnecting: {exc}")
            await asyncio.sleep(1)


def main() -> None:
    parser = argparse.ArgumentParser(description="50 Hz stroller telemetry simulator")
    parser.add_argument("--url", default="ws://localhost:8000")
    parser.add_argument("--device-id", default="stroller-01")
    parser.add_argument("--token", default="replace-with-device-token")
    parser.add_argument("--rate", type=float, default=50.0)
    args = parser.parse_args()
    asyncio.run(run(args.url, args.device_id, args.token, args.rate))


if __name__ == "__main__":
    main()
