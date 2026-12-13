"""The director's one outside call: the model over Ollama's `/api/chat`, with the standard library only.

Only a local Ollama is ever asked (the Mac's, or the lab server's own): a cloud model or an endpoint on ollama.com is
refused before a request is made, by the labeller's own check. A request has a deadline: the connection gets
`connect_timeout_s` (a switched-off Mac must not eat the robot's wait), the whole request the time the caller says.
Nothing here is retried; the director decides what a failure means.
"""
from __future__ import annotations

import base64
import http.client
import json
import os
import time
import urllib.parse
from dataclasses import dataclass

from robo.labeller.ollama import (ModelError, PicturesRefused, Refused, check_allowed, egress_status,   # noqa: F401  (re-exported)
                                  guard_pictures, normalise_host)

DEFAULT_HOST = "http://100.122.143.78:11434"      # the Mac's Ollama over Tailscale (Ollama 0.40.21)
DEFAULT_MODEL = "qwen4:35b-a3b-nvfp4"
DEFAULT_NUM_CTX = 8192
DEFAULT_NUM_PREDICT = 160                         # a one-sentence answer is about 40 tokens; this bounds a runaway
CONNECT_TIMEOUT_S = 2.0


@dataclass
class Answer:
    content: str
    thinking: str
    done_reason: str
    seconds: float           # as Ollama measured it (total_duration)
    wall_s: float            # as the caller waited for it
    out_tokens: int
    prompt_tokens: int
    load_s: float


class Ollama:
    """One Ollama endpoint and the model asked of it."""

    def __init__(self, host: str = DEFAULT_HOST, model: str = DEFAULT_MODEL, *, num_ctx: int | None = DEFAULT_NUM_CTX,
                 keep_alive: str = "10m", seed: int = 42, num_predict: int = DEFAULT_NUM_PREDICT,
                 think: bool | str = False, connect_timeout_s: float = CONNECT_TIMEOUT_S) -> None:
        check_allowed(host, model)
        self.host = normalise_host(host)
        self.model = model
        self.num_ctx = num_ctx
        self.keep_alive = keep_alive
        self.seed = seed
        self.num_predict = num_predict
        self.think = think
        self.connect_timeout_s = connect_timeout_s

    def request_body(self, system: str, prompt: str, schema: dict, png: bytes | None) -> dict:
        opts = {"temperature": 0, "seed": self.seed, "num_predict": self.num_predict}
        if self.num_ctx:
            opts["num_ctx"] = self.num_ctx
        user: dict = {"role": "user", "content": prompt}
        if png:
            user["images"] = [base64.b64encode(png).decode()]
        return {"model": self.model, "stream": False, "think": self.think, "format": schema, "options": opts,
                "keep_alive": self.keep_alive, "messages": [{"role": "system", "content": system}, user]}

    def _post(self, path: str, body: dict, timeout_s: float) -> dict:
        """One POST that is over within `timeout_s` (connecting: `connect_timeout_s` of it); ModelError otherwise."""
        guard_pictures(self.host, self.model, body)     # a map picture is a picture: local endpoint and model only
        u = urllib.parse.urlsplit(self.host)
        t0 = time.monotonic()
        conn = http.client.HTTPConnection(u.hostname, u.port or 80, timeout=min(self.connect_timeout_s, timeout_s))
        try:
            conn.connect()
            conn.sock.settimeout(max(0.05, timeout_s - (time.monotonic() - t0)))
            conn.request("POST", u.path.rstrip("/") + path, json.dumps(body).encode(),
                         {"Content-Type": "application/json"})
            r = conn.getresponse()
            data = r.read()
            if r.status != 200:
                try:
                    detail = json.loads(data).get("error", "")
                except Exception:
                    detail = ""
                raise ModelError(f"{self.host}{path}: HTTP {r.status} {detail}".strip())
            return json.loads(data)
        except ModelError:
            raise
        except (OSError, http.client.HTTPException, ValueError) as e:
            raise ModelError(f"{self.host}{path}: {type(e).__name__}: {e}") from e
        finally:
            conn.close()

    def ask(self, system: str, prompt: str, schema: dict, png: bytes | None, timeout_s: float) -> Answer:
        """One request, one reply, over within `timeout_s`."""
        return self._chat(self.request_body(system, prompt, schema, png), timeout_s)

    def question_body(self, system: str, prompt: str, images: list[bytes], num_predict: int) -> dict:
        """A question about pictures (questions.py): free text back (no schema), the pictures in order, the same context
        window and keep-alive as a decision (a different `num_ctx` would make Ollama load the model again)."""
        body = self.request_body(system, prompt, {}, None)
        del body["format"]
        body["options"]["num_predict"] = num_predict
        if images:
            body["messages"][1]["images"] = [base64.b64encode(i).decode() for i in images]
        return body

    def question(self, system: str, prompt: str, images: list[bytes], timeout_s: float, num_predict: int) -> Answer:
        """One question, one reply in words, over within `timeout_s`. The pictures pass the egress checks first (_post)."""
        return self._chat(self.question_body(system, prompt, images, num_predict), timeout_s)

    def _chat(self, body: dict, timeout_s: float) -> Answer:
        t0 = time.monotonic()
        r = self._post("/api/chat", body, timeout_s)
        wall = time.monotonic() - t0
        msg = r.get("message") if isinstance(r, dict) else None
        if not isinstance(msg, dict) or not isinstance(msg.get("content"), str):
            raise ModelError(f"{self.host}: no message in the reply ({str(r)[:120]})")
        return Answer(content=msg["content"], thinking=str(msg.get("thinking") or ""),
                      done_reason=str(r.get("done_reason") or ""), seconds=float(r.get("total_duration", 0)) / 1e9,
                      wall_s=wall, out_tokens=int(r.get("eval_count") or 0),
                      prompt_tokens=int(r.get("prompt_eval_count") or 0), load_s=float(r.get("load_duration", 0)) / 1e9)

    def unload(self, timeout_s: float = 10.0) -> None:
        """Free the model's memory now (keep_alive 0). Best effort; only this model."""
        try:
            self._post("/api/generate", {"model": self.model, "keep_alive": 0}, timeout_s)
        except ModelError:
            pass

    def loaded(self, timeout_s: float = 10.0) -> list[dict]:
        """`/api/ps`: the models Ollama holds now."""
        u = urllib.parse.urlsplit(self.host)
        conn = http.client.HTTPConnection(u.hostname, u.port or 80, timeout=timeout_s)
        try:
            conn.request("GET", "/api/ps")
            return json.loads(conn.getresponse().read()).get("models", [])
        except (OSError, http.client.HTTPException, ValueError) as e:
            raise ModelError(f"{self.host}/api/ps: {e}") from e
        finally:
            conn.close()


def env_settings(env=os.environ) -> dict:
    """The settings the environment gives (OLLAMA_HOST is not read: the labeller's endpoint is mira's, this one is the
    Mac's by default; ROBO_DIRECTOR_HOST, ROBO_DIRECTOR_MODEL, ROBO_DIRECTOR_NUM_CTX)."""
    return {"host": env.get("ROBO_DIRECTOR_HOST") or DEFAULT_HOST, "model": env.get("ROBO_DIRECTOR_MODEL") or DEFAULT_MODEL,
            "num_ctx": int(env.get("ROBO_DIRECTOR_NUM_CTX") or DEFAULT_NUM_CTX)}
