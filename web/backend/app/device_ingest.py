from __future__ import annotations

import json
import asyncio
import secrets
import time
from collections import defaultdict, deque
from dataclasses import dataclass, field
from typing import Any

from fastapi import WebSocket, WebSocketDisconnect
from pydantic import ValidationError

from .config import Settings
from .models import Telemetry
from .storage import Storage
from .websocket_hub import WebSocketHub


UINT32 = 2**32


@dataclass
class SequenceTracker:
    last_seq: int | None = None
    last_arduino_time_us: int | None = None
    total_lost: int = 0
    reboot_count: int = 0
    wrap_count: int = 0
    out_of_order_count: int = 0

    def update(self, seq: int, arduino_time_us: int) -> dict[str, int | str]:
        if self.last_seq is None:
            event = "first"
            lost = 0
        else:
            expected = (self.last_seq + 1) % UINT32
            lost = 0
            if self.last_seq > 0xF0000000 and seq < 0x0FFFFFFF:
                event = "wrap"
                self.wrap_count += 1
                lost = (seq - expected) % UINT32
            elif seq == expected:
                event = "ok"
            elif seq < self.last_seq:
                clock_restarted = (
                    self.last_arduino_time_us is not None
                    and arduino_time_us < self.last_arduino_time_us
                    and self.last_arduino_time_us - arduino_time_us > 100_000
                )
                if clock_restarted:
                    event = "reboot"
                    self.reboot_count += 1
                else:
                    event = "out_of_order"
                    self.out_of_order_count += 1
                    return {
                        "packet_event": event,
                        "packet_lost": 0,
                        "packet_loss_total": self.total_lost,
                    }
            else:
                event = "gap"
                lost = seq - expected

            self.total_lost += max(0, lost)

        self.last_seq = seq
        self.last_arduino_time_us = arduino_time_us
        return {
            "packet_event": event,
            "packet_lost": lost,
            "packet_loss_total": self.total_lost,
        }


@dataclass
class TimestampUnwrapper:
    last_raw: int | None = None
    epoch: int = 0

    def update(self, raw: int | None, *, reboot: bool = False) -> int | None:
        if reboot:
            self.last_raw = None
            self.epoch = 0
        if raw is None:
            return None
        if self.last_raw is not None and self.last_raw > 0xF0000000 and raw < 0x0FFFFFFF:
            self.epoch += UINT32
        self.last_raw = raw
        return self.epoch + raw


@dataclass
class DeviceRuntime:
    device_id: str
    websocket_connected: bool = False
    connected_at_ms: int | None = None
    last_seen_ms: int | None = None
    latest: dict[str, Any] | None = None
    invalid_message_count: int = 0
    rate_limit_count: int = 0
    sequence: SequenceTracker = field(default_factory=SequenceTracker)
    arduino_clock: TimestampUnwrapper = field(default_factory=TimestampUnwrapper)
    stm32_clock: TimestampUnwrapper = field(default_factory=TimestampUnwrapper)
    receive_times: deque[int] = field(default_factory=lambda: deque(maxlen=200))
    device_socket: WebSocket | None = field(default=None, repr=False)
    command_lock: asyncio.Lock = field(default_factory=asyncio.Lock, repr=False)
    command_sequence: int = 0
    active_requested: bool = False
    active_override_set: bool = False
    last_command_ms: int | None = None

    def rate_hz(self, now_ms: int) -> float:
        while self.receive_times and self.receive_times[0] < now_ms - 1_000:
            self.receive_times.popleft()
        return float(len(self.receive_times))


class DeviceRegistry:
    def __init__(self, ring_buffer_size: int) -> None:
        self.devices: dict[str, DeviceRuntime] = {}
        self.buffers: dict[str, deque[dict[str, Any]]] = defaultdict(
            lambda: deque(maxlen=ring_buffer_size)
        )

    def get(self, device_id: str) -> DeviceRuntime:
        return self.devices.setdefault(device_id, DeviceRuntime(device_id=device_id))

    def control_status(self, device_id: str) -> dict[str, Any]:
        runtime = self.get(device_id)
        return {
            "event": "control_status",
            "device_id": device_id,
            "active_requested": runtime.active_requested,
            "active_override_set": runtime.active_override_set,
            "command_id": runtime.command_sequence,
            "last_command_ms": runtime.last_command_ms,
            "device_connected": runtime.websocket_connected,
        }

    async def _deliver_active_command(
        self, runtime: DeviceRuntime, enabled: bool
    ) -> dict[str, Any]:
        websocket = runtime.device_socket
        if not runtime.websocket_connected or websocket is None:
            raise ConnectionError("device WebSocket is not connected")

        runtime.command_sequence = (runtime.command_sequence + 1) % UINT32
        message = {
            "type": "active_suspension_command",
            "schema_version": 1,
            "command_id": runtime.command_sequence,
            "enabled": enabled,
            "override": runtime.active_override_set,
        }
        try:
            await websocket.send_json(message)
        except (RuntimeError, WebSocketDisconnect) as exc:
            runtime.websocket_connected = False
            runtime.device_socket = None
            runtime.active_requested = False
            raise ConnectionError("failed to deliver command to device") from exc

        runtime.active_requested = enabled
        runtime.last_command_ms = int(time.time() * 1000)
        return self.control_status(runtime.device_id)

    async def send_active_command(self, device_id: str, enabled: bool) -> dict[str, Any]:
        runtime = self.get(device_id)
        async with runtime.command_lock:
            if not runtime.websocket_connected or runtime.device_socket is None:
                raise ConnectionError("device WebSocket is not connected")
            runtime.active_override_set = True
            return await self._deliver_active_command(runtime, enabled)

    async def refresh_active_command(
        self, device_id: str, minimum_interval_ms: int = 200
    ) -> dict[str, Any]:
        runtime = self.get(device_id)
        async with runtime.command_lock:
            now_ms = int(time.time() * 1000)
            if (
                runtime.last_command_ms is not None
                and now_ms - runtime.last_command_ms < minimum_interval_ms
            ):
                return self.control_status(device_id)
            return await self._deliver_active_command(runtime, runtime.active_requested)

    def process(self, telemetry: Telemetry, server_time_ms: int) -> tuple[dict[str, Any], dict[str, Any]]:
        runtime = self.get(telemetry.device_id)
        sequence_metrics = runtime.sequence.update(telemetry.seq, telemetry.arduino_time_us)
        reboot = sequence_metrics["packet_event"] == "reboot"
        runtime.receive_times.append(server_time_ms)
        metrics: dict[str, Any] = {
            **sequence_metrics,
            "arduino_time_unwrapped_us": runtime.arduino_clock.update(
                telemetry.arduino_time_us, reboot=reboot
            ),
            "stm32_time_unwrapped_us": runtime.stm32_clock.update(
                telemetry.stm32_time_us, reboot=reboot
            ),
            "backend_rate_hz": runtime.rate_hz(server_time_ms),
        }
        payload = telemetry.model_dump(mode="json")
        envelope = {
            "event": "telemetry",
            "server_time_ms": server_time_ms,
            "data": payload,
            "metrics": metrics,
        }
        runtime.last_seen_ms = server_time_ms
        runtime.latest = envelope
        self.buffers[telemetry.device_id].append(envelope)
        return envelope, metrics

    def statuses(self, now_ms: int | None = None) -> list[dict[str, Any]]:
        now_ms = now_ms or int(time.time() * 1000)
        return [self.status(device_id, now_ms) for device_id in sorted(self.devices)]

    def status(self, device_id: str, now_ms: int | None = None) -> dict[str, Any]:
        now_ms = now_ms or int(time.time() * 1000)
        runtime = self.get(device_id)
        age_ms = None if runtime.last_seen_ms is None else max(0, now_ms - runtime.last_seen_ms)
        if not runtime.websocket_connected or age_ms is None or age_ms > 500:
            quality = "disconnected"
            connected = False
            reason = "telemetry_timeout" if runtime.websocket_connected else "device_socket_closed"
        elif age_ms > 200:
            quality = "delayed"
            connected = True
            reason = "telemetry_delayed"
        else:
            quality = "healthy"
            connected = True
            reason = "telemetry_active"
        return {
            "event": "device_status",
            "device_id": device_id,
            "connected": connected,
            "quality": quality,
            "last_seen_ms": runtime.last_seen_ms,
            "age_ms": age_ms,
            "reason": reason,
            "invalid_message_count": runtime.invalid_message_count,
            "packet_loss_total": runtime.sequence.total_lost,
            "backend_rate_hz": runtime.rate_hz(now_ms),
        }


async def handle_device_websocket(
    websocket: WebSocket,
    *,
    device_id: str,
    token: str,
    settings: Settings,
    registry: DeviceRegistry,
    hub: WebSocketHub,
    storage: Storage,
) -> None:
    if device_id != settings.device_id or not secrets.compare_digest(token, settings.device_token):
        await websocket.close(code=1008, reason="invalid device credentials")
        return

    await websocket.accept()
    runtime = registry.get(device_id)
    runtime.websocket_connected = True
    runtime.device_socket = websocket
    runtime.connected_at_ms = int(time.time() * 1000)
    # A new power-on defaults to MCU AUTO. A reconnecting gateway retains its
    # own explicit OFF/link-loss latch until the operator sends OFF -> ON.
    runtime.active_requested = False
    runtime.active_override_set = False
    runtime.last_command_ms = None
    await hub.publish(registry.status(device_id))
    control_status = await registry.refresh_active_command(device_id, minimum_interval_ms=0)
    await hub.publish(control_status)

    try:
        while True:
            raw = await websocket.receive_text()
            if len(raw.encode("utf-8")) > settings.max_message_bytes:
                runtime.invalid_message_count += 1
                await websocket.close(code=1009, reason="message too large")
                break

            now_ms = int(time.time() * 1000)
            if runtime.rate_hz(now_ms) >= settings.max_device_rate_hz:
                runtime.rate_limit_count += 1
                continue

            try:
                parsed = json.loads(raw)
                telemetry = Telemetry.model_validate(parsed)
                if telemetry.device_id != device_id:
                    raise ValueError("device_id does not match WebSocket path")
            except (json.JSONDecodeError, ValidationError, ValueError):
                runtime.invalid_message_count += 1
                continue

            envelope, metrics = registry.process(telemetry, now_ms)
            storage.enqueue(now_ms, envelope["data"], metrics)
            await hub.publish(envelope)
            await registry.refresh_active_command(device_id)
    except WebSocketDisconnect:
        pass
    finally:
        runtime.websocket_connected = False
        if runtime.device_socket is websocket:
            runtime.device_socket = None
        runtime.active_requested = False
        await hub.publish(registry.status(device_id))
        await hub.publish(registry.control_status(device_id))
