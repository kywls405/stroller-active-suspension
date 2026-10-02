from __future__ import annotations

import os
from dataclasses import dataclass
from pathlib import Path

from dotenv import load_dotenv


WEB_ROOT = Path(__file__).resolve().parents[2]
load_dotenv(WEB_ROOT / ".env")


def env_flag(name: str, default: bool) -> bool:
    value = os.getenv(name)
    if value is None:
        return default
    return value.strip().lower() not in {"0", "false", "no", "off"}


@dataclass(frozen=True)
class Settings:
    device_id: str = os.getenv("DEVICE_ID", "stroller-01")
    device_token: str = os.getenv("DEVICE_TOKEN", "replace-with-device-token")
    database_path: Path = WEB_ROOT / os.getenv("DATABASE_PATH", "backend/data/stroller.db")
    frontend_origins: tuple[str, ...] = tuple(
        origin.strip()
        for origin in os.getenv(
            "FRONTEND_ORIGINS",
            (
                "http://localhost:3000,http://localhost:3001,"
                "http://127.0.0.1:3000,http://127.0.0.1:3001"
            ),
        ).split(",")
        if origin.strip()
    )
    host: str = os.getenv("BACKEND_HOST", "0.0.0.0")
    port: int = int(os.getenv("BACKEND_PORT", "8000"))
    discovery_enabled: bool = env_flag("DISCOVERY_ENABLED", True)
    discovery_host: str = os.getenv("DISCOVERY_HOST", "0.0.0.0")
    discovery_port: int = int(os.getenv("DISCOVERY_PORT", "8001"))
    max_message_bytes: int = int(os.getenv("MAX_MESSAGE_BYTES", "65536"))
    max_device_rate_hz: int = int(os.getenv("MAX_DEVICE_RATE_HZ", "100"))
    ring_buffer_size: int = int(os.getenv("RING_BUFFER_SIZE", "3000"))


settings = Settings()
