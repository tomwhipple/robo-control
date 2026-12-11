"""Endpoints: the operator's robot host as a Zenoh endpoint, and where an adapter can be reached.

No dependencies, so the launcher can use it without opening a bus (docs/interfaces.md section 1).
"""
from __future__ import annotations

import ipaddress
import re
import socket

# An adapter listens on this TCP port, on every interface, unless ROBO_ZENOH_LISTEN says otherwise.
ROBO_DEFAULT_PORT = 7447

_HOST_LABEL = re.compile(r"(?!-)[A-Za-z0-9-]{1,63}(?<!-)")
PROTOCOLS = ("tcp", "udp", "tls", "quic")


def _valid_hostname(host: str) -> bool:
    if len(host) > 253:
        return False
    labels = host.rstrip(".").split(".")
    return all(_HOST_LABEL.fullmatch(label) for label in labels)


def robot_endpoint(text: str) -> str | None:
    """The Zenoh endpoint for an operator's robot host, or None for "find it on the local network".

    Accepts a hostname (`rover.local`), an IPv4 address, a bracketed IPv6 address, each optionally with
    `:port` (default ROBO_DEFAULT_PORT), or a full endpoint `tcp/host:port`. Raises ValueError with a
    message for the operator.
    """
    text = text.strip()
    if not text:
        return None
    if any(c.isspace() for c in text):
        raise ValueError("no spaces: a hostname, an IP address, host:port or tcp/host:port")
    proto = "tcp"
    if "/" in text:
        proto, _, text = text.partition("/")
        if proto not in PROTOCOLS:
            raise ValueError(f"unknown protocol '{proto}/': use {', '.join(p + '/' for p in PROTOCOLS)}")
    port = ROBO_DEFAULT_PORT
    if text.startswith("["):
        host, sep, rest = text[1:].partition("]")
        if not sep:
            raise ValueError("an IPv6 address needs its closing ]")
        try:
            ipaddress.IPv6Address(host)
        except ValueError:
            raise ValueError(f"'{host}' is not an IPv6 address") from None
        host = f"[{host}]"
        if rest:
            if not rest.startswith(":"):
                raise ValueError("after ] only :port may follow")
            port = _port(rest[1:])
    else:
        if text.count(":") > 1:
            raise ValueError("put an IPv6 address in brackets: [fd00::2] or [fd00::2]:7447")
        host, sep, p = text.partition(":")
        if sep:
            port = _port(p)
        if not host:
            raise ValueError("a host is needed before the port")
        if re.fullmatch(r"[0-9.]+", host):
            try:
                ipaddress.IPv4Address(host)
            except ValueError:
                raise ValueError(f"'{host}' is not an IPv4 address") from None
        elif not _valid_hostname(host):
            raise ValueError(f"'{host}' is not a hostname: letters, digits, '-' and '.' only")
    return f"{proto}/{host}:{port}"


def _port(text: str) -> int:
    if not text.isdigit() or not 0 < int(text) < 65536:
        raise ValueError(f"'{text}' is not a port (1-65535)")
    return int(text)


def _listen_host_port(endpoint: str) -> tuple[str, str, str] | None:
    """(protocol, host, port) of an endpoint, the host without IPv6 brackets."""
    m = re.fullmatch(r"(\w+)/(\[[^\]]*\]|[^:/?#]*):(\d+)(?:[?#].*)?", endpoint)
    if not m:
        return None
    return m.group(1), m.group(2).strip("[]"), m.group(3)


def reachable_url(url: str, connect: list[str]) -> str:
    """A camera URL the adapter announced as seen from a window that reached the adapter at `connect`.

    A simulator on another machine (the lab server's) announces its camera streams on loopback, which is its own
    machine's; for a window that connected to the adapter's tcp endpoint at another host the same port is on that
    host. A URL whose host is not loopback, and a window on the adapter's own machine, keep the URL."""
    m = re.fullmatch(r"(https?://)(\[[^\]]*\]|[^:/?#]*)(.*)", url)
    if not m or m.group(2).strip("[]") not in ("127.0.0.1", "localhost", "::1"):
        return url
    for endpoint in connect:
        parts = _listen_host_port(endpoint)
        if parts and parts[0] == "tcp":
            host = parts[1]
            try:
                if ipaddress.ip_address(host).is_loopback or ipaddress.ip_address(host).is_unspecified:
                    continue
            except ValueError:
                if host == "localhost":
                    continue
            return f"{m.group(1)}{f'[{host}]' if ':' in host else host}{m.group(3)}"
    return url


def local_ipv4_addresses() -> list[str]:
    """This machine's primary non-loopback IPv4 address (the standard library cannot list interfaces)."""
    try:
        with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as s:
            s.connect(("192.0.2.1", 9))   # TEST-NET-1: nothing is sent, the route picks the source address
            addr = s.getsockname()[0]
    except OSError:
        return []
    return [] if ipaddress.IPv4Address(addr).is_loopback else [addr]


def advertised_endpoints(listen: list[str], addresses: list[str] | None = None) -> list[str]:
    """Where peers can reach endpoints listened on: an any-address becomes one endpoint per address
    (default: local_ipv4_addresses(); loopback when there are none); concrete endpoints are kept."""
    out: list[str] = []
    for ep in listen:
        parts = _listen_host_port(ep)
        if parts and parts[1] in ("::", "0.0.0.0", ""):
            proto, _, port = parts
            if addresses is None:
                addresses = local_ipv4_addresses()
            out.extend(f"{proto}/{a}:{port}" for a in (addresses or ["127.0.0.1"]))
        else:
            out.append(ep)
    return list(dict.fromkeys(out))
