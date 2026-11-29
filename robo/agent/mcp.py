"""A Model Context Protocol server over stdio, tools only, on the standard library (docs/agent.md).

The transport is MCP's stdio transport: one JSON-RPC 2.0 message per line on stdin and stdout, UTF-8,
no embedded newlines; anything else the process prints goes to stderr. The server answers `initialize`
(negotiating the protocol version), `ping`, `tools/list` and `tools/call`, accepts the client's
notifications (`notifications/initialized`, `notifications/cancelled`) and ignores responses, since it
sends no requests of its own. Each `tools/call` runs on a thread of its own, so a `stop` is answered
while a `drive` is still running. A cancelled call gets no response (the specification's SHOULD NOT),
and its handler sees `Call.cancelled` set.
"""
from __future__ import annotations

import base64
import json
import sys
import threading
import traceback
from dataclasses import dataclass, field
from typing import IO, Any, Callable

# Newest first. A client asking for one of these gets it; any other gets the newest.
PROTOCOL_VERSIONS = ("2025-11-25", "2025-06-18", "2025-03-26", "2024-11-05")

PARSE_ERROR = -32700
INVALID_REQUEST = -32600
METHOD_NOT_FOUND = -32601
INVALID_PARAMS = -32602
INTERNAL_ERROR = -32603


class ToolError(Exception):
    """Raised by a tool handler: the call returns isError with this text (not a protocol error)."""


@dataclass
class Result:
    content: list[dict[str, Any]]
    is_error: bool = False
    structured: dict[str, Any] | None = None

    def to_json(self) -> dict[str, Any]:
        out: dict[str, Any] = {"content": self.content, "isError": self.is_error}
        if self.structured is not None:
            out["structuredContent"] = self.structured
        return out


def text(s: str) -> dict[str, Any]:
    return {"type": "text", "text": s}


def image(data: bytes, mime_type: str) -> dict[str, Any]:
    return {"type": "image", "data": base64.b64encode(data).decode("ascii"), "mimeType": mime_type}


@dataclass
class Call:
    """What a handler gets besides its arguments."""
    request_id: Any
    cancelled: threading.Event = field(default_factory=threading.Event)


@dataclass
class Tool:
    name: str
    title: str
    description: str
    input_schema: dict[str, Any]
    handler: Callable[[dict[str, Any], Call], Result]
    read_only: bool = True       # annotations: readOnlyHint
    destructive: bool = False    # annotations: destructiveHint (meaningful only when not read_only)

    def to_json(self) -> dict[str, Any]:
        return {"name": self.name, "title": self.title, "description": self.description,
                "inputSchema": self.input_schema,
                "annotations": {"title": self.title, "readOnlyHint": self.read_only,
                                "destructiveHint": self.destructive, "idempotentHint": False,
                                "openWorldHint": True}}


def validate(schema: dict[str, Any], args: Any) -> str:
    """The first way `args` breaks the subset of JSON Schema the tools use ("" when it does not):
    an object with typed properties (string, number, integer, boolean), required, enum, minimum,
    maximum, additionalProperties false."""
    if not isinstance(args, dict):
        return "arguments must be an object"
    props = schema.get("properties", {})
    for name in schema.get("required", []):
        if name not in args:
            return f"missing required argument '{name}'"
    for name, value in args.items():
        spec = props.get(name)
        if spec is None:
            if schema.get("additionalProperties") is False:
                return f"unknown argument '{name}'"
            continue
        kind = spec.get("type")
        ok = {
            "string": lambda v: isinstance(v, str),
            "number": lambda v: isinstance(v, (int, float)) and not isinstance(v, bool),
            "integer": lambda v: isinstance(v, int) and not isinstance(v, bool),
            "boolean": lambda v: isinstance(v, bool),
        }.get(kind, lambda v: True)
        if not ok(value):
            return f"'{name}' must be a {kind}"
        if "enum" in spec and value not in spec["enum"]:
            return f"'{name}' must be one of {spec['enum']}"
        if "minimum" in spec and value < spec["minimum"]:
            return f"'{name}' must be at least {spec['minimum']}"
        if "maximum" in spec and value > spec["maximum"]:
            return f"'{name}' must be at most {spec['maximum']}"
    return ""


class Server:
    def __init__(self, name: str, version: str, tools: list[Tool], *, instructions: str = "",
                 on_initialize: Callable[[dict[str, Any]], None] | None = None,
                 log: IO[str] | None = None) -> None:
        self.name, self.version, self.instructions = name, version, instructions
        self.tools = {t.name: t for t in tools}
        self.on_initialize = on_initialize
        self._log = log or sys.stderr
        self._out: IO[str] | None = None
        self._write_lock = threading.Lock()
        self._calls: dict[Any, Call] = {}
        self._calls_lock = threading.Lock()
        self._threads: list[threading.Thread] = []
        self.protocol_version = ""
        self.client_info: dict[str, Any] = {}

    # -- transport ---------------------------------------------------------------------------------
    def serve(self, rfile: IO[str] | None = None, wfile: IO[str] | None = None) -> None:
        """Read messages until end of input; returns once every running tool call has answered."""
        rfile = rfile or sys.stdin
        self._out = wfile or sys.stdout
        for line in rfile:
            line = line.strip()
            if not line:
                continue
            try:
                msg = json.loads(line)
            except ValueError as err:
                self._send(_error(None, PARSE_ERROR, f"parse error: {err}"))
                continue
            if isinstance(msg, list):          # a batch (2025-03-26)
                if not msg:
                    self._send(_error(None, INVALID_REQUEST, "empty batch"))
                    continue
                replies = [r for r in (self.handle(m, inline=True) for m in msg) if r is not None]
                if replies:
                    self._send(replies)
            else:
                reply = self.handle(msg)
                if reply is not None:
                    self._send(reply)
        for t in list(self._threads):
            t.join()

    def _send(self, msg: Any) -> None:
        data = json.dumps(msg, separators=(",", ":"), ensure_ascii=False)
        with self._write_lock:
            assert self._out is not None
            self._out.write(data + "\n")
            self._out.flush()

    def log(self, text_: str) -> None:
        print(f"robo.agent: {text_}", file=self._log, flush=True)

    # -- dispatch ----------------------------------------------------------------------------------
    def handle(self, msg: Any, inline: bool = False) -> dict[str, Any] | None:
        """One message in; the response to send now, or None (a notification, a response, or a
        tools/call that answers from its own thread). inline: a tools/call runs here and its response
        is returned (a batch's responses go back together)."""
        if not isinstance(msg, dict) or msg.get("jsonrpc") != "2.0":
            return _error(msg.get("id") if isinstance(msg, dict) else None, INVALID_REQUEST, "not JSON-RPC 2.0")
        method = msg.get("method")
        if method is None:
            return None                      # a response to a request we never send
        if not isinstance(method, str):
            return _error(msg.get("id"), INVALID_REQUEST, "method must be a string")
        params = msg.get("params") or {}
        if "id" not in msg:
            self._notification(method, params)
            return None
        rid = msg["id"]
        if not isinstance(params, dict):
            return _error(rid, INVALID_PARAMS, "params must be an object")
        try:
            if method == "initialize":
                return _ok(rid, self._initialize(params))
            if method == "ping":
                return _ok(rid, {})
            if method == "tools/list":
                return _ok(rid, {"tools": [t.to_json() for t in self.tools.values()]})
            if method == "tools/call":
                return self._start_call(rid, params, inline)
            return _error(rid, METHOD_NOT_FOUND, f"method not found: {method}")
        except Exception as err:             # a bug here must not kill the transport
            self.log("".join(traceback.format_exception(err)))
            return _error(rid, INTERNAL_ERROR, f"internal error: {err!r}")

    def _notification(self, method: str, params: Any) -> None:
        if method == "notifications/cancelled" and isinstance(params, dict):
            with self._calls_lock:
                call = self._calls.get(params.get("requestId"))
            if call is not None:
                call.cancelled.set()

    def _initialize(self, params: dict[str, Any]) -> dict[str, Any]:
        asked = params.get("protocolVersion")
        self.protocol_version = asked if asked in PROTOCOL_VERSIONS else PROTOCOL_VERSIONS[0]
        self.client_info = params.get("clientInfo") or {}
        if self.on_initialize is not None:
            self.on_initialize(self.client_info)
        out: dict[str, Any] = {"protocolVersion": self.protocol_version,
                               "capabilities": {"tools": {"listChanged": False}},
                               "serverInfo": {"name": self.name, "version": self.version}}
        if self.instructions:
            out["instructions"] = self.instructions
        return out

    def _start_call(self, rid: Any, params: dict[str, Any], inline: bool = False) -> dict[str, Any] | None:
        name = params.get("name")
        tool = self.tools.get(name) if isinstance(name, str) else None
        if tool is None:
            return _error(rid, INVALID_PARAMS, f"unknown tool: {name!r}")
        args = params.get("arguments")
        args = {} if args is None else args
        problem = validate(tool.input_schema, args)
        if problem:
            return _ok(rid, Result([text(f"{tool.name}: {problem}")], is_error=True).to_json())
        call = Call(rid)
        with self._calls_lock:
            self._calls[rid] = call
        if inline:
            return self._run_call(tool, args, call, send=False)
        t = threading.Thread(target=self._run_call, args=(tool, args, call), name=f"tool-{tool.name}", daemon=True)
        self._threads = [x for x in self._threads if x.is_alive()] + [t]
        t.start()
        return None

    def _run_call(self, tool: Tool, args: dict[str, Any], call: Call, send: bool = True) -> dict[str, Any] | None:
        try:
            result = tool.handler(args, call)
        except ToolError as err:
            result = Result([text(str(err))], is_error=True)
        except Exception as err:
            self.log("".join(traceback.format_exception(err)))
            result = Result([text(f"{tool.name} failed: {err!r}")], is_error=True)
        finally:
            with self._calls_lock:
                self._calls.pop(call.request_id, None)
        if call.cancelled.is_set():
            return None
        reply = _ok(call.request_id, result.to_json())
        if send:
            self._send(reply)
            return None
        return reply


def _ok(rid: Any, result: dict[str, Any]) -> dict[str, Any]:
    return {"jsonrpc": "2.0", "id": rid, "result": result}


def _error(rid: Any, code: int, message: str) -> dict[str, Any]:
    return {"jsonrpc": "2.0", "id": rid, "error": {"code": code, "message": message}}
