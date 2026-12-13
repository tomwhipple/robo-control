"""A stand-in for Ollama's /api/chat, /api/generate and /api/ps for the director's tests: it answers each request with
what a function of the request body says, after a delay, or fails, and records what it was asked."""
from __future__ import annotations

import json
import threading
import time
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from typing import Callable


QUESTION_ANSWER = "stub: the rover stands about a metre from the crate, facing it; the pictures show no person."


def pick_last(body: dict) -> str:
    """The default answer: the last offered id (the schema's enum), with a reason; to a question (no schema,
    robo/director/questions.py), a sentence."""
    if "format" not in body:
        return QUESTION_ANSWER
    ids = body["format"]["properties"]["candidate"]["enum"]
    return json.dumps({"candidate": ids[-1], "reason": "stub: the last one offered"})


class StubOllama:
    """`reply(body) -> content string`. `delay_s` is slept before answering; `fail` requests answer 500 first."""

    def __init__(self, reply: Callable[[dict], str] = pick_last, delay_s: float = 0.0) -> None:
        self.reply = reply
        self.delay_s = delay_s
        self.fail = 0
        self.chats: list[dict] = []
        self.shows: list[dict] = []
        self.remote_host = ""                 # set: /api/show says the model is forwarded to this host (a cloud model)
        self.remote_model = ""                # set: /api/show names the model it is forwarded as
        self.unloads: list[dict] = []
        self.in_flight = 0
        self.max_in_flight = 0
        stub = self

        class H(BaseHTTPRequestHandler):
            def log_message(self, *a):
                pass

            def _send(self, code: int, body: dict) -> None:
                data = json.dumps(body).encode()
                self.send_response(code)
                self.send_header("Content-Type", "application/json")
                self.send_header("Content-Length", str(len(data)))
                self.end_headers()
                try:
                    self.wfile.write(data)
                except OSError:
                    pass                      # the client gave up (a timeout is what is being tested)

            def do_GET(self):
                self._send(200, {"models": []} if self.path == "/api/ps" else {"error": "no"})

            def do_POST(self):
                body = json.loads(self.rfile.read(int(self.headers["Content-Length"])))
                if self.path == "/api/show":          # robo.egress asks before a picture is sent
                    stub.shows.append(body)
                    return self._send(200, {"details": {}, **({"remote_host": stub.remote_host} if stub.remote_host else {}),
                                            **({"remote_model": stub.remote_model} if stub.remote_model else {})})
                if self.path == "/api/generate":
                    stub.unloads.append(body)
                    return self._send(200, {"done": True})
                stub.in_flight += 1
                stub.max_in_flight = max(stub.max_in_flight, stub.in_flight)
                try:
                    stub.chats.append(body)
                    time.sleep(stub.delay_s)
                    if stub.fail > 0:
                        stub.fail -= 1
                        return self._send(500, {"error": "model runner has unexpectedly stopped"})
                    self._send(200, {"model": body["model"], "done_reason": "stop",
                                     "message": {"role": "assistant", "content": stub.reply(body)},
                                     "total_duration": int(stub.delay_s * 1e9), "load_duration": 0,
                                     "prompt_eval_count": 600, "eval_count": 40})
                finally:
                    stub.in_flight -= 1

        self.server = ThreadingHTTPServer(("127.0.0.1", 0), H)
        self.server.daemon_threads = True
        self.server.block_on_close = False        # a handler still sleeping (a slow model) must not hold the test up
        self.url = f"http://127.0.0.1:{self.server.server_address[1]}"
        threading.Thread(target=self.server.serve_forever, daemon=True).start()

    def close(self) -> None:
        self.server.shutdown()
        self.server.server_close()
