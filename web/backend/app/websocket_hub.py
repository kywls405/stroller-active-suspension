from __future__ import annotations

import asyncio
import itertools
from typing import Any

from fastapi import WebSocket


class WebSocketHub:
    def __init__(self, queue_size: int = 8) -> None:
        self.queue_size = queue_size
        self._clients: dict[int, asyncio.Queue[dict[str, Any]]] = {}
        self._ids = itertools.count(1)
        self._lock = asyncio.Lock()

    async def add(self, websocket: WebSocket) -> tuple[int, asyncio.Queue[dict[str, Any]]]:
        await websocket.accept()
        client_id = next(self._ids)
        queue: asyncio.Queue[dict[str, Any]] = asyncio.Queue(maxsize=self.queue_size)
        async with self._lock:
            self._clients[client_id] = queue
        return client_id, queue

    async def remove(self, client_id: int) -> None:
        async with self._lock:
            self._clients.pop(client_id, None)

    async def publish(self, message: dict[str, Any]) -> None:
        async with self._lock:
            queues = list(self._clients.values())
        for queue in queues:
            if queue.full():
                try:
                    queue.get_nowait()
                    queue.task_done()
                except asyncio.QueueEmpty:
                    pass
            try:
                queue.put_nowait(message)
            except asyncio.QueueFull:
                pass

    @property
    def client_count(self) -> int:
        return len(self._clients)

