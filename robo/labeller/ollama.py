"""The labeller's two outside calls, with the standard library only: the keyframe's JPEG over HTTP, and the vision
model over Ollama's `/api/chat`.

Nothing goes further than the endpoint the settings name, and a cloud model is refused before a request is made:
a model name ending in `:cloud` or `-cloud`, or an endpoint on ollama.com, raises `Refused`.

A request that carries a picture is also checked by `robo.egress` before it is sent (docs/privacy.md): the endpoint must
be on the local network or approved by the operator, and Ollama must serve the model itself (`/api/show` says no
`remote_host`); otherwise `PicturesRefused` is raised and nothing is sent.
"""
from __future__ import annotations

import base64
import json
import os
import struct
import urllib.error
import urllib.parse
import urllib.request
from dataclasses import dataclass

from robo import egress
from robo.labeller import reply

DEFAULT_HOST = "http://127.0.0.1:11434"
DEFAULT_MODEL = "qwen3.5:ctx96k"
# The smallest context that left every one of the benchmark frames' answers unchanged (8192, 16384 and the baked 98304
# gave identical replies on all 15) and holds 6.7 GB on the GPU against 8.5 GB at 98304 (docs/labeller.md, "The GPU").
DEFAULT_NUM_CTX = 8192
MAX_IMAGE_BYTES = 8 * 1024 * 1024
SAME_OBJECT_PROMPT = ("Two photos of crops from a small rover's camera, taken from different places. Are they the same "
                      "single physical object (the same box, the same chair), not just the same kind of object? "
                      'Reply with JSON {"same": true} or {"same": false} and nothing else.')


class Refused(ValueError):
    """A setting the labeller will not run with (a cloud model or endpoint)."""


class ModelError(RuntimeError):
    """The endpoint or the model failed: unreachable, timed out, an error status, a reply that is not Ollama's."""


class PicturesRefused(egress.ImageEgressRefused, ModelError):
    """A picture was not sent: the endpoint is not local and not approved, or the model is a cloud model's forwarder."""


def guard_pictures(host: str, model: str, body: dict) -> None:
    """Before a request goes out: when its messages carry pictures, the egress checks (robo.egress) must pass."""
    if not any(m.get("images") for m in body.get("messages", []) if isinstance(m, dict)):
        return
    try:
        egress.require_pictures_ok(host, model, "pictures")
    except egress.ImageEgressRefused as e:
        raise PicturesRefused(str(e)) from e
    except egress.VerdictUnavailable as e:
        raise ModelError(f"{e}; no picture is sent before the model is known to be local") from e


def egress_status(host: str, model: str, timeout_s: float = 3.0) -> tuple[str, str]:
    """(verdict, one log line) for a service's start-up: verdict is "local", "refused" or "unknown"."""
    base = f"pictures go to {host}, model {model}"
    try:
        egress.require_pictures_ok(host, model, "pictures", timeout_s)
    except egress.ImageEgressRefused as e:
        return "refused", f"{base}: local: NO, {e}"
    except egress.VerdictUnavailable as e:
        return "unknown", f"{base}: local: not known yet ({e}); no picture is sent before it is"
    return "local", f"{base}: local: yes"


class ImageError(RuntimeError):
    """The keyframe's JPEG could not be fetched, or is not a JPEG."""


def normalise_host(host: str) -> str:
    """`OLLAMA_HOST` style values ("127.0.0.1:11434", "mira", "http://mira:11434") as a base URL."""
    host = host.strip().rstrip("/")
    if "://" not in host:
        host = "http://" + host
    p = urllib.parse.urlsplit(host)
    if p.scheme == "http" and p.port is None:
        host = f"http://{p.netloc}:11434{p.path}"      # Ollama's own default port
    return host


def check_allowed(host: str, model: str) -> None:
    m = model.strip().lower()
    if not m:
        raise Refused("no model named")
    if m.endswith(":cloud") or m.endswith("-cloud"):
        raise Refused(f"{model}: a cloud model; the labeller sends nothing off the lab")
    name = (urllib.parse.urlsplit(normalise_host(host)).hostname or "").lower()
    if name == "ollama.com" or name.endswith(".ollama.com"):
        raise Refused(f"{host}: Ollama's cloud; the labeller sends nothing off the lab")


def jpeg_size(data: bytes) -> tuple[int, int]:
    """(width, height) of a JPEG from its start-of-frame marker; ImageError when it is not one."""
    if data[:2] != b"\xff\xd8":
        raise ImageError("not a JPEG")
    i, n = 2, len(data)
    while i + 4 <= n:
        if data[i] != 0xFF:
            i += 1
            continue
        marker = data[i + 1]
        if marker == 0xFF:
            i += 1
            continue
        if marker in (0xD8, 0x01) or 0xD0 <= marker <= 0xD7:
            i += 2
            continue
        (length,) = struct.unpack(">H", data[i + 2:i + 4])
        if 0xC0 <= marker <= 0xCF and marker not in (0xC4, 0xC8, 0xCC):
            if i + 9 > n:
                break
            h, w = struct.unpack(">HH", data[i + 5:i + 9])
            return w, h
        i += 2 + length
    raise ImageError("no frame header in the JPEG")


def fetch_image(url: str, timeout_s: float = 10.0, max_bytes: int = MAX_IMAGE_BYTES) -> bytes:
    """The keyframe's JPEG. http and https only."""
    scheme = urllib.parse.urlsplit(url).scheme
    if scheme not in ("http", "https"):
        raise ImageError(f"image_url {url!r}: only http and https are fetched")
    try:
        with urllib.request.urlopen(url, timeout=timeout_s) as r:
            data = r.read(max_bytes + 1)
    except (urllib.error.URLError, OSError, ValueError) as e:
        raise ImageError(f"{url}: {e}") from e
    if len(data) > max_bytes:
        raise ImageError(f"{url}: more than {max_bytes} bytes")
    jpeg_size(data)
    return data


@dataclass
class Answer:
    content: str
    done_reason: str
    seconds: float
    out_tokens: int
    prompt_tokens: int
    load_s: float


class Ollama:
    """One Ollama endpoint and the model asked of it."""

    def __init__(self, host: str = DEFAULT_HOST, model: str = DEFAULT_MODEL, *, num_ctx: int | None = DEFAULT_NUM_CTX,
                 keep_alive: str = "2m", seed: int = 42, num_predict: int = reply.NUM_PREDICT,
                 timeout_s: float = 180.0) -> None:
        check_allowed(host, model)
        self.host = normalise_host(host)
        self.model = model
        self.num_ctx = num_ctx
        self.keep_alive = keep_alive
        self.seed = seed
        self.num_predict = num_predict
        self.timeout_s = timeout_s

    def request_body(self, jpeg: bytes, width: int, height: int) -> dict:
        opts = {"temperature": 0, "seed": self.seed, "num_predict": self.num_predict}
        if self.num_ctx:
            opts["num_ctx"] = self.num_ctx
        return {"model": self.model, "stream": False, "think": False, "format": reply.SCHEMA, "options": opts,
                "keep_alive": self.keep_alive,
                "messages": [{"role": "user", "content": reply.prompt_text(width, height),
                              "images": [base64.b64encode(jpeg).decode()]}]}

    def _post(self, path: str, body: dict, timeout_s: float) -> dict:
        guard_pictures(self.host, self.model, body)
        req = urllib.request.Request(self.host + path, data=json.dumps(body).encode(),
                                     headers={"Content-Type": "application/json"})
        try:
            with urllib.request.urlopen(req, timeout=timeout_s) as r:
                return json.loads(r.read())
        except urllib.error.HTTPError as e:
            try:
                detail = json.loads(e.read()).get("error", "")
            except Exception:
                detail = ""
            raise ModelError(f"{self.host}{path}: HTTP {e.code} {detail}".strip()) from e
        except (urllib.error.URLError, OSError, ValueError) as e:
            raise ModelError(f"{self.host}{path}: {e}") from e

    def ask(self, jpeg: bytes, width: int, height: int) -> Answer:
        """Ask the model for the objects in a frame (one request, one reply)."""
        r = self._post("/api/chat", self.request_body(jpeg, width, height), self.timeout_s)
        msg = r.get("message") if isinstance(r, dict) else None
        if not isinstance(msg, dict) or not isinstance(msg.get("content"), str):
            raise ModelError(f"{self.host}: no message in the reply ({str(r)[:120]})")
        return Answer(content=msg["content"], done_reason=str(r.get("done_reason") or ""),
                      seconds=float(r.get("total_duration", 0)) / 1e9, out_tokens=int(r.get("eval_count") or 0),
                      prompt_tokens=int(r.get("prompt_eval_count") or 0), load_s=float(r.get("load_duration", 0)) / 1e9)

    def same_object(self, jpeg_a: bytes, jpeg_b: bytes, timeout_s: float = 60.0) -> bool | None:
        """One yes/no question with two crops: are they the same physical object? None when the reply is not an answer."""
        body = {"model": self.model, "stream": False, "think": False, "keep_alive": self.keep_alive,
                "format": {"type": "object", "properties": {"same": {"type": "boolean"}}, "required": ["same"]},
                "options": {"temperature": 0, "seed": self.seed, "num_predict": 40,
                            **({"num_ctx": self.num_ctx} if self.num_ctx else {})},
                "messages": [{"role": "user", "content": SAME_OBJECT_PROMPT,
                              "images": [base64.b64encode(jpeg_a).decode(), base64.b64encode(jpeg_b).decode()]}]}
        r = self._post("/api/chat", body, timeout_s)
        try:
            same = json.loads(r["message"]["content"])["same"]
        except (KeyError, TypeError, ValueError):
            return None
        return same if isinstance(same, bool) else None

    def unload(self, timeout_s: float = 10.0) -> None:
        """Free the model's GPU memory now (keep_alive 0). Best effort; only this model."""
        try:
            self._post("/api/generate", {"model": self.model, "keep_alive": 0}, timeout_s)
        except ModelError:
            pass

    def loaded(self, timeout_s: float = 10.0) -> list[dict]:
        """`/api/ps`: the models Ollama holds now."""
        try:
            with urllib.request.urlopen(self.host + "/api/ps", timeout=timeout_s) as r:
                return json.loads(r.read()).get("models", [])
        except (urllib.error.URLError, OSError, ValueError) as e:
            raise ModelError(f"{self.host}/api/ps: {e}") from e


def env_settings(env=os.environ) -> dict:
    """The settings the environment gives (OLLAMA_HOST, ROBO_LABELLER_MODEL, ROBO_LABELLER_NUM_CTX)."""
    return {"host": env.get("OLLAMA_HOST") or DEFAULT_HOST, "model": env.get("ROBO_LABELLER_MODEL") or DEFAULT_MODEL,
            "num_ctx": int(env.get("ROBO_LABELLER_NUM_CTX") or DEFAULT_NUM_CTX)}
