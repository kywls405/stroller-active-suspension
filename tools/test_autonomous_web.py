"""Dependency-free tests of the actual backend command classes/bootstrap.

Compiles selected source AST with a fake socket; no HTTP server, hardware,
network, installed FastAPI/Pydantic, or running service is touched.
"""
import ast
import asyncio
import json
from pathlib import Path
import sys
import types
import unittest

ROOT = Path(__file__).resolve().parents[1]


class SocketClosed(Exception):
    pass


def load_command_source():
    path = ROOT / "web/backend/app/device_ingest.py"
    tree = ast.parse(path.read_text(encoding="utf-8"), filename=str(path))
    names = {"SequenceTracker", "TimestampUnwrapper", "DeviceRuntime", "DeviceRegistry", "handle_device_websocket"}
    kept = []
    for node in tree.body:
        if isinstance(node, ast.Import) or (
            isinstance(node, ast.ImportFrom) and node.module in {"__future__", "collections", "dataclasses", "typing"}
        ) or (isinstance(node, (ast.ClassDef, ast.AsyncFunctionDef)) and node.name in names):
            kept.append(node)
    module = types.ModuleType("capstone_command_source")
    module.UINT32 = 2**32
    module.WebSocketDisconnect = SocketClosed
    sys.modules[module.__name__] = module  # dataclasses resolves the defining module.
    exec(compile(ast.Module(body=kept, type_ignores=[]), str(path), "exec"), module.__dict__)
    return module


class CommandTest(unittest.TestCase):
    def test_existing_backend_command_regressions(self):
        source = load_command_source()
        path = ROOT / "web/backend/tests/test_control_command.py"
        tree = ast.parse(path.read_text(encoding="utf-8"), filename=str(path))
        tree.body = [n for n in tree.body if not (
            isinstance(n, ast.ImportFrom) and n.module == "app.device_ingest")]
        namespace = {"DeviceRegistry": source.DeviceRegistry}
        exec(compile(tree, str(path), "exec"), namespace)
        tests = [(name, fn) for name, fn in namespace.items() if name.startswith("test_")]
        self.assertEqual(len(tests), 4)
        for name, fn in tests:
            with self.subTest(name=name):
                fn()

    def test_connection_bootstrap_never_emits_explicit_off(self):
        source = load_command_source()

        class FakeSocket:
            messages = []
            async def accept(self):
                pass
            async def send_json(self, message):
                self.messages.append(message)
            async def receive_text(self):
                raise SocketClosed()

        class FakeHub:
            async def publish(self, message):
                pass

        async def run():
            registry = source.DeviceRegistry(10)
            runtime = registry.get("stroller-01")
            runtime.active_override_set = runtime.active_requested = True
            socket = FakeSocket()
            await source.handle_device_websocket(
                socket, device_id="stroller-01", token="mock",
                settings=types.SimpleNamespace(device_id="stroller-01", device_token="mock"),
                registry=registry, hub=FakeHub(), storage=None)
            self.assertEqual(len(socket.messages), 1)
            self.assertIs(socket.messages[0]["override"], False)
            self.assertIs(socket.messages[0]["enabled"], False)

        asyncio.run(run())

    def test_command_fits_gateway_control_frame(self):
        for enabled in (True, False):
            for override in (True, False):
                message = dict(type="active_suspension_command", schema_version=1,
                               command_id=0xFFFFFFFF, enabled=enabled, override=override)
                self.assertLessEqual(len(json.dumps(message, separators=(",", ":")).encode()), 125)


if __name__ == "__main__":
    unittest.main()
