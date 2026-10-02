from __future__ import annotations

import asyncio
from typing import Any

from app.device_ingest import DeviceRegistry


class FakeDeviceWebSocket:
    def __init__(self) -> None:
        self.messages: list[dict[str, Any]] = []

    async def send_json(self, message: dict[str, Any]) -> None:
        self.messages.append(message)


def test_active_command_is_delivered_and_status_is_updated() -> None:
    async def run() -> None:
        registry = DeviceRegistry(ring_buffer_size=10)
        runtime = registry.get("stroller-01")
        socket = FakeDeviceWebSocket()
        runtime.websocket_connected = True
        runtime.device_socket = socket  # type: ignore[assignment]

        status = await registry.send_active_command("stroller-01", True)

        assert socket.messages == [
            {
                "type": "active_suspension_command",
                "schema_version": 1,
                "command_id": 1,
                "enabled": True,
                "override": True,
            }
        ]
        assert status["active_requested"] is True
        assert status["active_override_set"] is True
        assert status["command_id"] == 1
        assert status["device_connected"] is True

    asyncio.run(run())


def test_default_heartbeat_does_not_override_mcu_auto() -> None:
    async def run() -> None:
        registry = DeviceRegistry(ring_buffer_size=10)
        runtime = registry.get("stroller-01")
        socket = FakeDeviceWebSocket()
        runtime.websocket_connected = True
        runtime.device_socket = socket  # type: ignore[assignment]
        await registry.refresh_active_command("stroller-01", minimum_interval_ms=0)
        assert socket.messages[-1]["override"] is False
        await registry.send_active_command("stroller-01", False)
        assert socket.messages[-1]["override"] is True
        runtime.last_command_ms = 0
        await registry.refresh_active_command("stroller-01")
        assert socket.messages[-1]["override"] is True
        assert socket.messages[-1]["enabled"] is False

    asyncio.run(run())


def test_active_command_requires_connected_device() -> None:
    async def run() -> None:
        registry = DeviceRegistry(ring_buffer_size=10)
        try:
            await registry.send_active_command("stroller-01", True)
        except ConnectionError:
            return
        raise AssertionError("disconnected command should fail")

    asyncio.run(run())


def test_heartbeat_repeats_current_state_without_changing_it() -> None:
    async def run() -> None:
        registry = DeviceRegistry(ring_buffer_size=10)
        runtime = registry.get("stroller-01")
        socket = FakeDeviceWebSocket()
        runtime.websocket_connected = True
        runtime.device_socket = socket  # type: ignore[assignment]

        await registry.send_active_command("stroller-01", True)
        runtime.last_command_ms = 0
        status = await registry.refresh_active_command("stroller-01")

        assert len(socket.messages) == 2
        assert socket.messages[-1]["enabled"] is True
        assert socket.messages[-1]["command_id"] == 2
        assert status["active_requested"] is True

    asyncio.run(run())
