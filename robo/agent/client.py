"""A minimal MCP client over stdio: starts a server process and calls its tools (docs/agent.md).

Used by the tests (a scripted agent) and by `robo.agent.chat` (a local or hosted model behind an
OpenAI-compatible endpoint). Calls may run concurrently: responses are matched to requests by id.
"""
from __future__ import annotations

import itertools
import json
import subprocess
import threading
from pathlib import Path
from typing import Any

from robo.agent.mcp import PROTOCOL_VERSIONS


class McpError(Exception):
    pass


class Client:
    def __init__(self, cmd: list[str], *, env: dict[str, str] | None = None, cwd: str | Path | None = None,
                 stderr: Any = None, name: str = "robo-agent-client") -> None:
        self.proc = subprocess.Popen(cmd, env=env, cwd=cwd, stdin=subprocess.PIPE, stdout=subprocess.PIPE,
                                     stderr=stderr, text=True, encoding="utf-8", bufsize=1)
        self._ids = itertools.count(1)
        self._pending: dict[int, dict[str, Any]] = {}
        self._cond = threading.Condition()
        self._write_lock = threading.Lock()
        self._closed = False
        self.unmatched: list[Any] = []
        self._reader = threading.Thread(target=self._read, name="mcp-client-read", daemon=True)
        self._reader.start()
        self.server: dict[str, Any] = self.request("initialize", {
            "protocolVersion": PROTOCOL_VERSIONS[0], "capabilities": {},
            "clientInfo": {"name": name, "version": "1"}}, timeout=60)
        self.notify("notifications/initialized")

    def _read(self) -> None:
        assert self.proc.stdout is not None
        for line in self.proc.stdout:
            try:
                msg = json.loads(line)
            except ValueError:
                self.unmatched.append(line)
                continue
            with self._cond:
                if isinstance(msg, dict) and msg.get("id") in self._pending:
                    self._pending[msg["id"]] = msg
                else:
                    self.unmatched.append(msg)
                self._cond.notify_all()
        with self._cond:
            self._closed = True
            self._cond.notify_all()

    def _write(self, msg: dict[str, Any]) -> None:
        assert self.proc.stdin is not None
        with self._write_lock:
            self.proc.stdin.write(json.dumps(msg) + "\n")
            self.proc.stdin.flush()

    def send_request(self, method: str, params: dict[str, Any] | None = None) -> int:
        rid = next(self._ids)
        with self._cond:
            self._pending[rid] = {}
        msg: dict[str, Any] = {"jsonrpc": "2.0", "id": rid, "method": method}
        if params is not None:
            msg["params"] = params
        self._write(msg)
        return rid

    def wait(self, rid: int, timeout: float = 60.0) -> dict[str, Any]:
        with self._cond:
            if not self._cond.wait_for(lambda: self._pending.get(rid) or self._closed, timeout):
                raise TimeoutError(f"no response to request {rid} within {timeout} s")
            msg = self._pending.pop(rid, None)
        if not msg:
            raise McpError(f"the server closed before answering request {rid}")
        if "error" in msg:
            raise McpError(f"{msg['error'].get('code')}: {msg['error'].get('message')}")
        return msg["result"]

    def request(self, method: str, params: dict[str, Any] | None = None, timeout: float = 60.0) -> dict[str, Any]:
        return self.wait(self.send_request(method, params), timeout)

    def notify(self, method: str, params: dict[str, Any] | None = None) -> None:
        msg: dict[str, Any] = {"jsonrpc": "2.0", "method": method}
        if params is not None:
            msg["params"] = params
        self._write(msg)

    def tools(self) -> list[dict[str, Any]]:
        return self.request("tools/list")["tools"]

    def call(self, name: str, arguments: dict[str, Any] | None = None, timeout: float = 60.0) -> dict[str, Any]:
        """The tools/call result: {"content": [...], "isError": bool, "structuredContent": {...}}."""
        return self.request("tools/call", {"name": name, "arguments": arguments or {}}, timeout)

    def start_call(self, name: str, arguments: dict[str, Any] | None = None) -> int:
        """Send a tools/call without waiting; collect it with wait(id)."""
        return self.send_request("tools/call", {"name": name, "arguments": arguments or {}})

    def close(self, timeout: float = 10.0) -> int:
        """Close the server's input (its signal to finish) and wait for it to exit."""
        try:
            assert self.proc.stdin is not None
            self.proc.stdin.close()
        except OSError:
            pass
        try:
            return self.proc.wait(timeout)
        except subprocess.TimeoutExpired:
            self.proc.kill()
            return self.proc.wait()


def result_text(result: dict[str, Any]) -> str:
    return "\n".join(c.get("text", "") for c in result.get("content", []) if c.get("type") == "text")
