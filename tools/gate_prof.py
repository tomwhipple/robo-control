#!/usr/bin/env python3
"""Sample the CPU and memory a gate's process tree uses, once a second, until the tree is gone.

    python3 -I tools/gate_prof.py <worktree> <out.csv> [<max-seconds>]

The root is the `make` process whose working directory is <worktree> (what `robo-gate -C <worktree> <target>`
runs); every descendant counts. The CSV has one row a second: elapsed s, processes, cores busy (CPU seconds of
the tree since the last row), resident GB, and the machine's load average (1 min). Reading /proc only; it
starts nothing and stops by itself: when the tree has been gone for 3 samples, or after <max-seconds>
(default 1800). robo-control#155 uses it to size gates against the machine's cores.
"""
import os
import sys
import time

TICK = os.sysconf("SC_CLK_TCK")
PAGE = os.sysconf("SC_PAGE_SIZE")


def table() -> dict[int, tuple[int, float, int, str]]:
    """pid -> (ppid, cpu seconds, resident bytes, cwd) for every process we can read."""
    out = {}
    for name in os.listdir("/proc"):
        if not name.isdigit():
            continue
        try:
            with open(f"/proc/{name}/stat") as f:
                raw = f.read()
            rest = raw[raw.rindex(")") + 2:].split()
            ppid, ut, st, rss = int(rest[1]), int(rest[11]), int(rest[12]), int(rest[21])
            try:
                cwd = os.readlink(f"/proc/{name}/cwd")
            except OSError:
                cwd = ""
            out[int(name)] = (ppid, (ut + st) / TICK, rss * PAGE, cwd)
        except (OSError, ValueError, IndexError):
            continue
    return out


def tree(procs: dict[int, tuple[int, float, int, str]], root: int) -> set[int]:
    kids: dict[int, list[int]] = {}
    for pid, (ppid, *_rest) in procs.items():
        kids.setdefault(ppid, []).append(pid)
    seen, todo = set(), [root]
    while todo:
        p = todo.pop()
        if p in seen:
            continue
        seen.add(p)
        todo.extend(kids.get(p, []))
    return seen


def find_root(procs, worktree: str) -> int | None:
    for pid, (_ppid, _cpu, _rss, cwd) in sorted(procs.items()):
        if cwd != worktree:
            continue
        try:
            with open(f"/proc/{pid}/cmdline", "rb") as f:
                argv = f.read().split(b"\0")
        except OSError:
            continue
        if os.path.basename(argv[0]) in (b"make", b"gmake"):
            return pid
    return None


def main(argv: list[str]) -> int:
    if len(argv) < 3:
        print(__doc__, file=sys.stderr)
        return 2
    worktree, out_path = os.path.realpath(argv[1]), argv[2]
    limit = float(argv[3]) if len(argv) > 3 else 1800.0
    t0 = time.monotonic()
    root = None
    gone = 0
    last_cpu: dict[int, float] = {}
    with open(out_path, "w") as out:
        out.write("elapsed_s,procs,cores_busy,rss_gb,loadavg1\n")
        while time.monotonic() - t0 < limit:
            procs = table()
            if root is None:
                root = find_root(procs, worktree)
                if root is None:
                    if time.monotonic() - t0 > limit:
                        return 1
                    time.sleep(1)
                    continue
                t0 = time.monotonic()
            members = tree(procs, root) & set(procs)
            if root not in procs:
                gone += 1
                if gone >= 3:
                    break
            cpu = {p: procs[p][1] for p in members}
            # a process that exited between rows takes its seconds with it: only the living are counted
            busy = sum(max(0.0, c - last_cpu.get(p, c)) for p, c in cpu.items())
            last_cpu = {**last_cpu, **cpu}
            rss = sum(procs[p][2] for p in members) / 1e9
            with open("/proc/loadavg") as f:
                load = f.read().split()[0]
            out.write(f"{time.monotonic() - t0:.0f},{len(members)},{busy:.1f},{rss:.2f},{load}\n")
            out.flush()
            time.sleep(1.0)
    return 0


if __name__ == "__main__":
    sys.exit(main(sys.argv))
