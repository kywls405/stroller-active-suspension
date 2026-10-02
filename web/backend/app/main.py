from __future__ import annotations

import asyncio
import time
from contextlib import asynccontextmanager
from typing import Any

from fastapi import FastAPI, HTTPException, Query, WebSocket, WebSocketDisconnect
from fastapi.middleware.cors import CORSMiddleware
from fastapi.responses import PlainTextResponse

from .analytics import vibration_summary
from .config import settings
from .connection_monitor import ConnectionMonitor
from .device_ingest import DeviceRegistry, handle_device_websocket
from .discovery import DiscoveryService
from .export import samples_to_csv
from .models import ActiveSuspensionRequest, RecordingStart, RecordingStop
from .storage import Storage
from .websocket_hub import WebSocketHub


hub = WebSocketHub(queue_size=8)
registry = DeviceRegistry(settings.ring_buffer_size)
storage = Storage(settings.database_path)
monitor = ConnectionMonitor(registry, hub)
discovery = DiscoveryService(
    bind_host=settings.discovery_host,
    discovery_port=settings.discovery_port,
    device_id=settings.device_id,
    backend_port=settings.port,
)


@asynccontextmanager
async def lifespan(_: FastAPI):
    await storage.initialize()
    registry.get(settings.device_id)
    monitor.start()
    if settings.discovery_enabled:
        await discovery.start()
    try:
        yield
    finally:
        await discovery.stop()
        await monitor.stop()
        await storage.close()


app = FastAPI(
    title="유모차 능동 서스펜션 대시보드 API",
    version="0.1.0",
    lifespan=lifespan,
)
app.add_middleware(
    CORSMiddleware,
    allow_origins=list(settings.frontend_origins),
    allow_credentials=False,
    allow_methods=["GET", "POST", "DELETE"],
    allow_headers=["Content-Type"],
)


@app.get("/api/health")
async def health() -> dict[str, Any]:
    return {
        "status": "ok",
        "server_time_ms": int(time.time() * 1000),
        "browser_clients": hub.client_count,
        "active_recording_id": storage.active_session_id,
        "recording_queue_drops": storage.dropped_recording_samples,
        "discovery_enabled": settings.discovery_enabled,
        "discovery_running": discovery.running,
        "discovery_port": settings.discovery_port,
        "discovery_requests": discovery.protocol.request_count,
    }


@app.get("/api/devices")
async def devices() -> list[dict[str, Any]]:
    return registry.statuses()


@app.get("/api/live/latest")
async def live_latest(device_id: str = settings.device_id) -> dict[str, Any]:
    latest = registry.get(device_id).latest
    if latest is None:
        raise HTTPException(status_code=404, detail="telemetry has not arrived yet")
    return latest


@app.get("/api/control/active")
async def active_control_status(device_id: str = settings.device_id) -> dict[str, Any]:
    if device_id != settings.device_id:
        raise HTTPException(status_code=404, detail="unknown device")
    return registry.control_status(device_id)


@app.post("/api/control/active")
async def set_active_control(request: ActiveSuspensionRequest) -> dict[str, Any]:
    if request.device_id != settings.device_id:
        raise HTTPException(status_code=404, detail="unknown device")
    try:
        result = await registry.send_active_command(request.device_id, request.enabled)
    except ConnectionError as exc:
        raise HTTPException(status_code=409, detail=str(exc)) from exc
    await hub.publish(result)
    return result


@app.websocket("/ws/device/{device_id}")
async def device_socket(websocket: WebSocket, device_id: str, token: str = Query(default="")) -> None:
    await handle_device_websocket(
        websocket,
        device_id=device_id,
        token=token,
        settings=settings,
        registry=registry,
        hub=hub,
        storage=storage,
    )


@app.websocket("/ws/live")
async def live_socket(websocket: WebSocket) -> None:
    client_id, queue = await hub.add(websocket)
    try:
        for status in registry.statuses():
            await websocket.send_json(status)
            await websocket.send_json(registry.control_status(status["device_id"]))
        for runtime in registry.devices.values():
            if runtime.latest is not None:
                await websocket.send_json(runtime.latest)
        while True:
            message = await queue.get()
            try:
                await websocket.send_json(message)
            finally:
                queue.task_done()
    except (WebSocketDisconnect, RuntimeError):
        pass
    finally:
        await hub.remove(client_id)


@app.post("/api/recordings/start", status_code=201)
async def start_recording(request: RecordingStart) -> dict[str, Any]:
    if request.device_id != settings.device_id:
        raise HTTPException(status_code=404, detail="unknown device")
    return await storage.start_session(
        device_id=request.device_id,
        notes=request.notes,
        configuration=request.configuration,
    )


@app.post("/api/recordings/stop")
async def stop_recording(request: RecordingStop | None = None) -> dict[str, Any]:
    result = await storage.stop_session(None if request is None else request.notes)
    if result is None:
        raise HTTPException(status_code=409, detail="no active recording")
    return result


@app.get("/api/recordings")
async def recordings() -> list[dict[str, Any]]:
    return await storage.list_sessions()


async def require_session(session_id: int) -> dict[str, Any]:
    session = await storage.get_session(session_id)
    if session is None:
        raise HTTPException(status_code=404, detail="recording not found")
    return session


@app.get("/api/recordings/{session_id}")
async def recording(session_id: int) -> dict[str, Any]:
    return await require_session(session_id)


@app.get("/api/recordings/{session_id}/samples")
async def recording_samples(
    session_id: int,
    from_ms: int | None = None,
    to_ms: int | None = None,
    limit: int = Query(default=2_000, ge=10, le=20_000),
) -> dict[str, Any]:
    await require_session(session_id)
    samples = await storage.get_samples(
        session_id, from_ms=from_ms, to_ms=to_ms, limit=limit
    )
    return {"session_id": session_id, "samples": samples, "count": len(samples)}


@app.get("/api/recordings/{session_id}/analysis")
async def recording_analysis(
    session_id: int,
    from_ms: int | None = None,
    to_ms: int | None = None,
) -> dict[str, Any]:
    await require_session(session_id)
    samples = await storage.get_samples(
        session_id, from_ms=from_ms, to_ms=to_ms, limit=20_000
    )
    return vibration_summary([sample["data"] for sample in samples])


@app.get("/api/recordings/{session_id}/export.csv")
async def recording_export(session_id: int) -> PlainTextResponse:
    await require_session(session_id)
    samples = await storage.get_samples(session_id, limit=1_000_000)
    csv_text = samples_to_csv(samples)
    headers = {"Content-Disposition": f'attachment; filename="recording-{session_id}.csv"'}
    return PlainTextResponse("\ufeff" + csv_text, media_type="text/csv; charset=utf-8", headers=headers)


@app.delete("/api/recordings/{session_id}")
async def delete_recording(session_id: int, confirm: bool = Query(default=False)) -> dict[str, bool]:
    if not confirm:
        raise HTTPException(status_code=400, detail="confirm=true is required")
    try:
        deleted = await storage.delete_session(session_id)
    except RuntimeError as exc:
        raise HTTPException(status_code=409, detail=str(exc)) from exc
    if not deleted:
        raise HTTPException(status_code=404, detail="recording not found")
    return {"deleted": True}


if __name__ == "__main__":
    import uvicorn

    uvicorn.run("app.main:app", host=settings.host, port=settings.port, reload=True)
