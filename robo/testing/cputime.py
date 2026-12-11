"""pytest plugin: what each test costs in CPU, which does not change when the machine is busy (wall time does).

    ROBO_TEST_CPU_LOG=<file> python -m pytest -p robo.testing.cputime ...      (works under xdist)

Appends one line per test to the file: nodeid, wall s, CPU s of this process and of the children it waited for
during the test, and the process's thread count at the end. `python -m robo.testing.cputime <file> [n]` sums them
per module and lists the n costliest. A tool for sizing the gate (robo-control#155, docs/gate-cost.md); nothing
runs it by default.
"""
from __future__ import annotations

import os
import sys
import time
from collections import defaultdict

import pytest

_PATH = os.environ.get("ROBO_TEST_CPU_LOG", "")


def _cpu() -> float:
    t = os.times()
    return t.user + t.system + t.children_user + t.children_system


def _threads() -> int:
    try:
        with open("/proc/self/status") as f:
            for line in f:
                if line.startswith("Threads:"):
                    return int(line.split()[1])
    except OSError:
        pass
    return 0


@pytest.hookimpl(wrapper=True)
def pytest_runtest_protocol(item, nextitem):
    if not _PATH:
        return (yield)
    w0, c0 = time.monotonic(), _cpu()
    result = yield
    line = f"{item.nodeid}\t{time.monotonic() - w0:.2f}\t{_cpu() - c0:.2f}\t{_threads()}\n"
    fd = os.open(_PATH, os.O_WRONLY | os.O_APPEND | os.O_CREAT, 0o644)
    try:
        os.write(fd, line.encode())
    finally:
        os.close(fd)
    return result


def summarise(path: str, n: int = 25) -> str:
    rows = []
    with open(path) as f:
        for line in f:
            node, wall, cpu, threads = line.rstrip("\n").split("\t")
            rows.append((node, float(wall), float(cpu), int(threads)))
    per_mod: dict[str, list[float]] = defaultdict(lambda: [0.0, 0.0, 0.0])
    for node, wall, cpu, _ in rows:
        m = per_mod[node.split("::")[0]]
        m[0] += wall
        m[1] += cpu
        m[2] += 1
    out = [f"{len(rows)} tests: wall {sum(r[1] for r in rows):.0f} s, cpu {sum(r[2] for r in rows):.0f} s, "
           f"most threads in a worker {max(r[3] for r in rows)}", "", "per module (wall s, cpu s, tests):"]
    for mod, (wall, cpu, count) in sorted(per_mod.items(), key=lambda kv: -kv[1][1])[:n]:
        out.append(f"  {wall:8.1f} {cpu:8.1f} {int(count):4d}  {mod}")
    out += ["", "costliest tests (cpu s, wall s):"]
    for node, wall, cpu, _ in sorted(rows, key=lambda r: -r[2])[:n]:
        out.append(f"  {cpu:7.1f} {wall:7.1f}  {node}")
    return "\n".join(out)


if __name__ == "__main__":
    print(summarise(sys.argv[1], int(sys.argv[2]) if len(sys.argv) > 2 else 25))
