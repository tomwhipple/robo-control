#!/usr/bin/env python3
"""A synthetic load of a known size: N busy processes for T seconds, then it ends by itself.

    python3 -I tools/gate_load.py <cores> <seconds> [<nice>]

Stands in for other gates running beside yours (robo-control#155): a gate alone uses about as many cores as
its measured peak (tools/gate_prof.py), so "two other gates" is twice that. Each process spins on arithmetic
and checks the clock, so it takes a whole core from anything that wants one and gives it back when the time is
up. Bounded: at most 24 cores and 900 s. SIGTERM or Ctrl-C stops all of them.
"""
import multiprocessing
import os
import signal
import sys
import time

MAX_CORES = 24
MAX_SECONDS = 900


def spin(deadline: float) -> None:
    x = 1
    while time.monotonic() < deadline:
        for _ in range(20000):
            x = (x * 1103515245 + 12345) & 0x7FFFFFFF


def main(argv: list[str]) -> int:
    if len(argv) < 3:
        print(__doc__, file=sys.stderr)
        return 2
    cores, seconds = int(argv[1]), float(argv[2])
    if not 0 < cores <= MAX_CORES or not 0 < seconds <= MAX_SECONDS:
        print(f"gate_load: cores 1..{MAX_CORES}, seconds 1..{MAX_SECONDS}", file=sys.stderr)
        return 2
    if len(argv) > 3:
        os.nice(int(argv[3]))
    deadline = time.monotonic() + seconds
    procs = [multiprocessing.Process(target=spin, args=(deadline,), daemon=True) for _ in range(cores)]
    for p in procs:
        p.start()

    def stop(_signum, _frame):
        for p in procs:
            p.terminate()
        sys.exit(130)

    signal.signal(signal.SIGTERM, stop)
    signal.signal(signal.SIGINT, stop)
    for p in procs:
        p.join()
    return 0


if __name__ == "__main__":
    sys.exit(main(sys.argv))
