from __future__ import annotations

import asyncio
from dataclasses import dataclass


REQUEST_MAGIC = "RIDELAB_DISCOVER_V1"
RESPONSE_MAGIC = "RIDELAB_BACKEND_V1"
MAX_DATAGRAM_BYTES = 192
MAX_UINT32 = 0xFFFFFFFF


@dataclass(frozen=True)
class DiscoveryRequest:
    device_id: str
    nonce: int


def parse_discovery_request(data: bytes) -> DiscoveryRequest | None:
    if not data or len(data) > MAX_DATAGRAM_BYTES:
        return None
    try:
        text = data.decode("ascii")
    except UnicodeDecodeError:
        return None

    fields = text.strip().split("|")
    if len(fields) != 3 or fields[0] != REQUEST_MAGIC:
        return None
    device_id = fields[1]
    if not device_id or len(device_id) > 64:
        return None
    if not all(character.isalnum() or character in "_-" for character in device_id):
        return None
    try:
        nonce = int(fields[2], 10)
    except ValueError:
        return None
    if not 0 <= nonce <= MAX_UINT32:
        return None
    return DiscoveryRequest(device_id=device_id, nonce=nonce)


def build_discovery_response(device_id: str, nonce: int, backend_port: int) -> bytes:
    return f"{RESPONSE_MAGIC}|{device_id}|{nonce}|{backend_port}".encode("ascii")


class DiscoveryProtocol(asyncio.DatagramProtocol):
    def __init__(self, *, device_id: str, backend_port: int) -> None:
        self.device_id = device_id
        self.backend_port = backend_port
        self.transport: asyncio.DatagramTransport | None = None
        self.request_count = 0

    def connection_made(self, transport: asyncio.BaseTransport) -> None:
        self.transport = transport  # type: ignore[assignment]

    def datagram_received(self, data: bytes, address: tuple[str, int]) -> None:
        request = parse_discovery_request(data)
        if request is None or request.device_id != self.device_id:
            return
        transport = self.transport
        if transport is None:
            return
        self.request_count += 1
        transport.sendto(
            build_discovery_response(
                request.device_id,
                request.nonce,
                self.backend_port,
            ),
            address,
        )


class DiscoveryService:
    def __init__(
        self,
        *,
        bind_host: str,
        discovery_port: int,
        device_id: str,
        backend_port: int,
    ) -> None:
        self.bind_host = bind_host
        self.discovery_port = discovery_port
        self.protocol = DiscoveryProtocol(
            device_id=device_id,
            backend_port=backend_port,
        )
        self.transport: asyncio.DatagramTransport | None = None

    @property
    def running(self) -> bool:
        return self.transport is not None

    async def start(self) -> None:
        if self.transport is not None:
            return
        loop = asyncio.get_running_loop()
        transport, _ = await loop.create_datagram_endpoint(
            lambda: self.protocol,
            local_addr=(self.bind_host, self.discovery_port),
            allow_broadcast=True,
        )
        self.transport = transport

    async def stop(self) -> None:
        transport = self.transport
        self.transport = None
        if transport is None:
            return
        transport.close()
        await asyncio.sleep(0)
