from __future__ import annotations

import asyncio
import json
import sqlite3
import threading
import time
from pathlib import Path
from typing import Any


class Storage:
    def __init__(self, path: Path) -> None:
        self.path = path
        self.path.parent.mkdir(parents=True, exist_ok=True)
        self._lock = threading.Lock()
        self._connection = sqlite3.connect(path, check_same_thread=False)
        self._connection.row_factory = sqlite3.Row
        self._active_session_id: int | None = None
        self._queue: asyncio.Queue[tuple[int, int, dict[str, Any], dict[str, Any]]] = asyncio.Queue(maxsize=5_000)
        self._writer_task: asyncio.Task[None] | None = None
        self.dropped_recording_samples = 0

    async def initialize(self) -> None:
        await asyncio.to_thread(self._initialize_sync)
        self._writer_task = asyncio.create_task(self._writer_loop(), name="recording-writer")

    def _initialize_sync(self) -> None:
        with self._lock:
            self._connection.executescript(
                """
                PRAGMA journal_mode=WAL;
                PRAGMA synchronous=NORMAL;
                CREATE TABLE IF NOT EXISTS recording_sessions (
                    id INTEGER PRIMARY KEY AUTOINCREMENT,
                    device_id TEXT NOT NULL,
                    started_at_ms INTEGER NOT NULL,
                    ended_at_ms INTEGER,
                    sample_count INTEGER NOT NULL DEFAULT 0,
                    schema_version INTEGER NOT NULL,
                    notes TEXT NOT NULL DEFAULT '',
                    configuration_json TEXT NOT NULL DEFAULT '{}',
                    connection_loss_count INTEGER NOT NULL DEFAULT 0,
                    fault_occurred INTEGER NOT NULL DEFAULT 0
                );
                CREATE TABLE IF NOT EXISTS telemetry_samples (
                    id INTEGER PRIMARY KEY AUTOINCREMENT,
                    session_id INTEGER NOT NULL,
                    server_time_ms INTEGER NOT NULL,
                    arduino_time_us INTEGER NOT NULL,
                    stm32_time_us INTEGER,
                    sequence INTEGER NOT NULL,
                    payload_json TEXT NOT NULL,
                    metrics_json TEXT NOT NULL DEFAULT '{}',
                    FOREIGN KEY(session_id) REFERENCES recording_sessions(id) ON DELETE CASCADE
                );
                CREATE INDEX IF NOT EXISTS idx_samples_session_time
                ON telemetry_samples(session_id, server_time_ms);
                """
            )
            self._connection.commit()
            self._migrate_nullable_stm32_time_sync()

    def _migrate_nullable_stm32_time_sync(self) -> None:
        columns = self._connection.execute("PRAGMA table_info(telemetry_samples)").fetchall()
        stm32_column = next((column for column in columns if column[1] == "stm32_time_us"), None)
        if stm32_column is None or int(stm32_column[3]) == 0:
            return

        self._connection.executescript(
            """
            PRAGMA foreign_keys=OFF;
            BEGIN IMMEDIATE;
            DROP INDEX IF EXISTS idx_samples_session_time;
            ALTER TABLE telemetry_samples RENAME TO telemetry_samples_legacy;
            CREATE TABLE telemetry_samples (
                id INTEGER PRIMARY KEY AUTOINCREMENT,
                session_id INTEGER NOT NULL,
                server_time_ms INTEGER NOT NULL,
                arduino_time_us INTEGER NOT NULL,
                stm32_time_us INTEGER,
                sequence INTEGER NOT NULL,
                payload_json TEXT NOT NULL,
                metrics_json TEXT NOT NULL DEFAULT '{}',
                FOREIGN KEY(session_id) REFERENCES recording_sessions(id) ON DELETE CASCADE
            );
            INSERT INTO telemetry_samples
                (id, session_id, server_time_ms, arduino_time_us, stm32_time_us,
                 sequence, payload_json, metrics_json)
            SELECT id, session_id, server_time_ms, arduino_time_us, stm32_time_us,
                   sequence, payload_json, metrics_json
            FROM telemetry_samples_legacy;
            DROP TABLE telemetry_samples_legacy;
            CREATE INDEX idx_samples_session_time
            ON telemetry_samples(session_id, server_time_ms);
            COMMIT;
            PRAGMA foreign_keys=ON;
            """
        )

    async def close(self) -> None:
        await self.flush()
        if self._writer_task:
            self._writer_task.cancel()
            try:
                await self._writer_task
            except asyncio.CancelledError:
                pass
        await asyncio.to_thread(self._close_sync)

    def _close_sync(self) -> None:
        with self._lock:
            self._connection.close()

    async def start_session(
        self,
        *,
        device_id: str,
        notes: str,
        configuration: dict[str, Any],
        schema_version: int = 1,
    ) -> dict[str, Any]:
        if self._active_session_id is not None:
            existing = await self.get_session(self._active_session_id)
            if existing is None:
                raise RuntimeError("active session is missing")
            return existing
        session_id = await asyncio.to_thread(
            self._start_session_sync,
            device_id,
            notes,
            configuration,
            schema_version,
        )
        self._active_session_id = session_id
        session = await self.get_session(session_id)
        assert session is not None
        return session

    def _start_session_sync(
        self,
        device_id: str,
        notes: str,
        configuration: dict[str, Any],
        schema_version: int,
    ) -> int:
        now_ms = int(time.time() * 1000)
        with self._lock:
            cursor = self._connection.execute(
                """
                INSERT INTO recording_sessions
                    (device_id, started_at_ms, schema_version, notes, configuration_json)
                VALUES (?, ?, ?, ?, ?)
                """,
                (device_id, now_ms, schema_version, notes, json.dumps(configuration, ensure_ascii=False)),
            )
            self._connection.commit()
            return int(cursor.lastrowid)

    async def stop_session(self, notes: str | None = None) -> dict[str, Any] | None:
        session_id = self._active_session_id
        if session_id is None:
            return None
        await self.flush()
        await asyncio.to_thread(self._stop_session_sync, session_id, notes)
        self._active_session_id = None
        return await self.get_session(session_id)

    def _stop_session_sync(self, session_id: int, notes: str | None) -> None:
        now_ms = int(time.time() * 1000)
        with self._lock:
            if notes is None:
                self._connection.execute(
                    "UPDATE recording_sessions SET ended_at_ms = ? WHERE id = ?",
                    (now_ms, session_id),
                )
            else:
                self._connection.execute(
                    "UPDATE recording_sessions SET ended_at_ms = ?, notes = ? WHERE id = ?",
                    (now_ms, notes, session_id),
                )
            self._connection.commit()

    def enqueue(self, server_time_ms: int, payload: dict[str, Any], metrics: dict[str, Any]) -> bool:
        session_id = self._active_session_id
        if session_id is None:
            return False
        try:
            self._queue.put_nowait((session_id, server_time_ms, payload, metrics))
            return True
        except asyncio.QueueFull:
            self.dropped_recording_samples += 1
            return False

    async def flush(self) -> None:
        await self._queue.join()

    async def _writer_loop(self) -> None:
        while True:
            item = await self._queue.get()
            batch = [item]
            deadline = asyncio.get_running_loop().time() + 1.0
            while len(batch) < 100:
                remaining = deadline - asyncio.get_running_loop().time()
                if remaining <= 0:
                    break
                try:
                    batch.append(await asyncio.wait_for(self._queue.get(), timeout=remaining))
                except asyncio.TimeoutError:
                    break
            try:
                await asyncio.to_thread(self._write_batch_sync, batch)
            finally:
                for _ in batch:
                    self._queue.task_done()

    def _write_batch_sync(self, batch: list[tuple[int, int, dict[str, Any], dict[str, Any]]]) -> None:
        rows = []
        session_updates: dict[int, dict[str, int]] = {}
        for session_id, server_time_ms, payload, metrics in batch:
            rows.append(
                (
                    session_id,
                    server_time_ms,
                    payload["arduino_time_us"],
                    payload["stm32_time_us"],
                    payload["seq"],
                    json.dumps(payload, ensure_ascii=False, separators=(",", ":")),
                    json.dumps(metrics, ensure_ascii=False, separators=(",", ":")),
                )
            )
            update = session_updates.setdefault(session_id, {"count": 0, "fault": 0, "loss": 0})
            update["count"] += 1
            fault = payload["system"]["fault"]
            update["fault"] = max(update["fault"], int(fault is not None and fault != 0))
            update["loss"] = max(update["loss"], int(metrics.get("packet_loss_total", 0)))

        with self._lock:
            self._connection.executemany(
                """
                INSERT INTO telemetry_samples
                    (session_id, server_time_ms, arduino_time_us, stm32_time_us, sequence, payload_json, metrics_json)
                VALUES (?, ?, ?, ?, ?, ?, ?)
                """,
                rows,
            )
            for session_id, update in session_updates.items():
                self._connection.execute(
                    """
                    UPDATE recording_sessions
                    SET sample_count = sample_count + ?,
                        fault_occurred = MAX(fault_occurred, ?),
                        connection_loss_count = MAX(connection_loss_count, ?)
                    WHERE id = ?
                    """,
                    (update["count"], update["fault"], update["loss"], session_id),
                )
            self._connection.commit()

    async def list_sessions(self) -> list[dict[str, Any]]:
        return await asyncio.to_thread(self._list_sessions_sync)

    def _list_sessions_sync(self) -> list[dict[str, Any]]:
        with self._lock:
            rows = self._connection.execute(
                "SELECT * FROM recording_sessions ORDER BY started_at_ms DESC"
            ).fetchall()
        return [self._session_row(row) for row in rows]

    async def get_session(self, session_id: int) -> dict[str, Any] | None:
        return await asyncio.to_thread(self._get_session_sync, session_id)

    def _get_session_sync(self, session_id: int) -> dict[str, Any] | None:
        with self._lock:
            row = self._connection.execute(
                "SELECT * FROM recording_sessions WHERE id = ?", (session_id,)
            ).fetchone()
        return None if row is None else self._session_row(row)

    def _session_row(self, row: sqlite3.Row) -> dict[str, Any]:
        data = dict(row)
        data["configuration"] = json.loads(data.pop("configuration_json"))
        data["fault_occurred"] = bool(data["fault_occurred"])
        data["active"] = data["id"] == self._active_session_id
        data["duration_ms"] = (
            (data["ended_at_ms"] or int(time.time() * 1000)) - data["started_at_ms"]
        )
        return data

    async def get_samples(
        self,
        session_id: int,
        *,
        from_ms: int | None = None,
        to_ms: int | None = None,
        limit: int = 2_000,
    ) -> list[dict[str, Any]]:
        return await asyncio.to_thread(self._get_samples_sync, session_id, from_ms, to_ms, limit)

    def _get_samples_sync(
        self,
        session_id: int,
        from_ms: int | None,
        to_ms: int | None,
        limit: int,
    ) -> list[dict[str, Any]]:
        clauses = ["session_id = ?"]
        params: list[Any] = [session_id]
        if from_ms is not None:
            clauses.append("server_time_ms >= ?")
            params.append(from_ms)
        if to_ms is not None:
            clauses.append("server_time_ms <= ?")
            params.append(to_ms)
        with self._lock:
            rows = self._connection.execute(
                f"SELECT server_time_ms, payload_json, metrics_json FROM telemetry_samples WHERE {' AND '.join(clauses)} ORDER BY server_time_ms",
                params,
            ).fetchall()
        if len(rows) > limit:
            stride = max(1, len(rows) // limit)
            rows = rows[::stride][:limit]
        return [
            {
                "server_time_ms": row["server_time_ms"],
                "data": json.loads(row["payload_json"]),
                "metrics": json.loads(row["metrics_json"]),
            }
            for row in rows
        ]

    async def delete_session(self, session_id: int) -> bool:
        if session_id == self._active_session_id:
            raise RuntimeError("cannot delete an active recording")
        return await asyncio.to_thread(self._delete_session_sync, session_id)

    def _delete_session_sync(self, session_id: int) -> bool:
        with self._lock:
            self._connection.execute("DELETE FROM telemetry_samples WHERE session_id = ?", (session_id,))
            cursor = self._connection.execute("DELETE FROM recording_sessions WHERE id = ?", (session_id,))
            self._connection.commit()
            return cursor.rowcount > 0

    @property
    def active_session_id(self) -> int | None:
        return self._active_session_id
