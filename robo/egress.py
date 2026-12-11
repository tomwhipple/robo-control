"""Camera pictures stay on the local network (docs/privacy.md, robo-control#162).

The owner, 2026-12-11: "make sure that no images are leaving my local network without my approval", for the video
images of the floor sessions; "analyzing images on a local model (hosted on Mira/Mac) is OK."

Every place that sends picture bytes to a model calls `require_image_endpoint` (the host is on the local network, or the
operator approved it) and, for an Ollama endpoint, `require_local_model` (the model is served by that Ollama itself, not
forwarded to a cloud: a local endpoint is not enough, an Ollama can hold `:cloud` models whose requests go to ollama.com).

The operator approves in `~/.config/robo-control/image-egress-approved` (or the file `$ROBO_IMAGE_EGRESS_APPROVED_FILE`
names), one line each, `#` starts a comment:

    host <name-or-ip>       pictures may be sent to this host
    mcp-client-images       the agent's MCP server may hand camera pictures to its client

This module only ever reads that file. Standard library only.
"""
from __future__ import annotations

import ipaddress
import json
import os
import threading
import urllib.error
import urllib.parse
import urllib.request

APPROVED_ENV = "ROBO_IMAGE_EGRESS_APPROVED_FILE"
DEFAULT_APPROVED = "~/.config/robo-control/image-egress-approved"

LOCAL_NETWORKS = tuple(ipaddress.ip_network(n) for n in (
    "127.0.0.0/8", "10.0.0.0/8", "172.16.0.0/12", "192.168.0.0/16", "169.254.0.0/16", "100.64.0.0/10",
    "::1/128", "fc00::/7", "fe80::/10"))
LOCAL_SUFFIXES = (".local", ".lan", ".ts.net")


class ImageEgressRefused(RuntimeError):
    """A picture would leave the local network (or reach a model that is not local); nothing was sent."""


class VerdictUnavailable(RuntimeError):
    """The endpoint did not answer `/api/show`, so whether the model is local is not known; nothing was sent."""


def approved_file() -> str:
    return os.path.expanduser(os.environ.get(APPROVED_ENV) or DEFAULT_APPROVED)


def approvals(path: str | None = None) -> list[tuple[str, str]]:
    """The operator's lines as (word, argument) pairs; a missing or unreadable file approves nothing."""
    try:
        with open(path or approved_file(), encoding="utf-8") as f:
            lines = f.read().splitlines()
    except OSError:
        return []
    out = []
    for line in lines:
        line = line.split("#", 1)[0].strip()
        if line:
            word, _, rest = line.partition(" ")
            out.append((word.lower(), rest.strip().lower()))
    return out


def approved_host(host: str, path: str | None = None) -> bool:
    return any(w == "host" and a == _bare(host) for w, a in approvals(path))


def mcp_client_images_approved(path: str | None = None) -> bool:
    return any(w == "mcp-client-images" and not a for w, a in approvals(path))


LOCAL_CLIENT_ENV = "ROBO_AGENT_CLIENT_MODEL_IS_LOCAL"


def mcp_pictures_allowed(path: str | None = None) -> bool:
    """May the agent's MCP server hand camera pictures to its client? Only when the operator's file has the line
    `mcp-client-images`, or when `robo.agent.chat` started the server for a model it has just verified to be local
    (it sets `ROBO_AGENT_CLIENT_MODEL_IS_LOCAL=1` for the server it starts, after `require_pictures_ok`)."""
    return os.environ.get(LOCAL_CLIENT_ENV) == "1" or mcp_client_images_approved(path)


def _bare(host: str) -> str:
    return (host or "").strip().strip("[]").rstrip(".").lower()


def local_host(host: str, path: str | None = None) -> bool:
    """True for loopback, private, link-local and Tailscale addresses, `localhost`, names ending `.local`, `.lan` or
    `.ts.net`, and hosts the operator approved. No name is resolved: a name is local by how it is spelled."""
    host = _bare(host)
    if not host:
        return False
    try:
        ip = ipaddress.ip_address(host)
    except ValueError:
        if host == "localhost" or host.endswith(LOCAL_SUFFIXES):
            return True
        return approved_host(host, path)
    if isinstance(ip, ipaddress.IPv6Address) and ip.ipv4_mapped is not None:
        ip = ip.ipv4_mapped
    return any(ip in n for n in LOCAL_NETWORKS) or approved_host(host, path)


def host_of(url: str) -> str:
    url = (url or "").strip()
    if "://" not in url:
        url = "//" + url
    try:
        return urllib.parse.urlsplit(url).hostname or ""
    except ValueError:
        return ""


def require_image_endpoint(url: str, what: str = "pictures") -> None:
    """Raise ImageEgressRefused unless `url`'s host is on the local network or approved by the operator."""
    host = host_of(url)
    if local_host(host):
        return
    raise ImageEgressRefused(
        f"{what} not sent: {url!r} is not on the local network (camera images stay local, docs/privacy.md). If the operator "
        f"approves this host, the line `host {host or '<name-or-ip>'}` goes in {approved_file()}")


_verdicts: dict[tuple[str, str], str] = {}      # (host url, model) -> "" (local) or why it is not
_verdict_lock = threading.Lock()


def forget_verdicts() -> None:
    with _verdict_lock:
        _verdicts.clear()


def require_local_model(host_url: str, model: str, timeout_s: float = 5.0) -> None:
    """Raise ImageEgressRefused when `model` on the Ollama at `host_url` is forwarded to a cloud (`remote_host` or
    `remote_model` in `/api/show`, or `cloud` in its name); VerdictUnavailable when Ollama does not answer. The verdict is
    kept for the process; nothing is cached when it could not be had."""
    key = (host_url.rstrip("/"), model)
    with _verdict_lock:
        known = _verdicts.get(key)
    if known is None:
        known = _ask_show(key[0], model, timeout_s)
        with _verdict_lock:
            _verdicts[key] = known
    if known:
        raise ImageEgressRefused(f"pictures not sent: {known} (camera images stay local, docs/privacy.md)")


def _ask_show(host_url: str, model: str, timeout_s: float) -> str:
    if "cloud" in model.lower():
        return f"model {model!r} is a cloud model"
    req = urllib.request.Request(host_url + "/api/show", data=json.dumps({"model": model}).encode(),
                                 headers={"Content-Type": "application/json"})
    try:
        with urllib.request.urlopen(req, timeout=timeout_s) as r:
            info = json.loads(r.read())
    except (urllib.error.URLError, OSError, ValueError) as e:
        raise VerdictUnavailable(f"{host_url}/api/show: {e}") from e
    if not isinstance(info, dict):
        raise VerdictUnavailable(f"{host_url}/api/show: not an Ollama answer")
    remote = info.get("remote_host") or info.get("remote_model")
    if remote:
        return f"model {model!r} on {host_url} is forwarded to {info.get('remote_host') or 'a remote service'} (a cloud model)"
    return ""


def require_pictures_ok(host_url: str, model: str, what: str = "pictures", timeout_s: float = 5.0) -> None:
    """Both checks, in order, for an Ollama endpoint that is about to be sent a picture."""
    require_image_endpoint(host_url, what)
    require_local_model(host_url, model, timeout_s)
