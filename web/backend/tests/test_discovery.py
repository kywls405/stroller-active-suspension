from __future__ import annotations

from app.discovery import (
    DiscoveryProtocol,
    build_discovery_response,
    parse_discovery_request,
)


class FakeDatagramTransport:
    def __init__(self) -> None:
        self.sent: list[tuple[bytes, tuple[str, int]]] = []

    def sendto(self, data: bytes, address: tuple[str, int]) -> None:
        self.sent.append((data, address))


def test_parses_discovery_request() -> None:
    request = parse_discovery_request(b"RIDELAB_DISCOVER_V1|stroller-01|1234")
    assert request is not None
    assert request.device_id == "stroller-01"
    assert request.nonce == 1234


def test_rejects_invalid_discovery_requests() -> None:
    assert parse_discovery_request(b"") is None
    assert parse_discovery_request(b"wrong|stroller-01|1") is None
    assert parse_discovery_request(b"RIDELAB_DISCOVER_V1|bad id|1") is None
    assert parse_discovery_request(b"RIDELAB_DISCOVER_V1|stroller-01|-1") is None
    assert parse_discovery_request(b"RIDELAB_DISCOVER_V1|stroller-01|4294967296") is None


def test_protocol_replies_to_matching_device_with_backend_port() -> None:
    protocol = DiscoveryProtocol(device_id="stroller-01", backend_port=8000)
    transport = FakeDatagramTransport()
    protocol.connection_made(transport)  # type: ignore[arg-type]

    sender = ("10.0.0.42", 42101)
    protocol.datagram_received(
        b"RIDELAB_DISCOVER_V1|stroller-01|99",
        sender,
    )

    assert transport.sent == [
        (build_discovery_response("stroller-01", 99, 8000), sender)
    ]
    assert protocol.request_count == 1


def test_protocol_ignores_other_device() -> None:
    protocol = DiscoveryProtocol(device_id="stroller-01", backend_port=8000)
    transport = FakeDatagramTransport()
    protocol.connection_made(transport)  # type: ignore[arg-type]
    protocol.datagram_received(
        b"RIDELAB_DISCOVER_V1|other-device|99",
        ("10.0.0.42", 42101),
    )
    assert transport.sent == []
