from __future__ import annotations

import asyncio
import time

from .device_ingest import DeviceRegistry
from .websocket_hub import WebSocketHub


class ConnectionMonitor:
    def __init__(self, registry: DeviceRegistry, hub: WebSocketHub) -> None:
        self.registry = registry
        self.hub = hub
        self._last_quality: dict[str, str] = {}
        self._task: asyncio.Task[None] | None = None

    def start(self) -> None:
        self._task = asyncio.create_task(self._run(), name="connection-monitor")

    async def stop(self) -> None:
        if self._task is None:
            return
        self._task.cancel()
        try:
            await self._task
        except asyncio.CancelledError:
            pass

    async def _run(self) -> None:
        while True:
            now_ms = int(time.time() * 1000)
            for device_id in list(self.registry.devices):
                status = self.registry.status(device_id, now_ms)
                quality = str(status["quality"])
                if self._last_quality.get(device_id) != quality:
                    self._last_quality[device_id] = quality
                    await self.hub.publish(status)
            await asyncio.sleep(0.1)

