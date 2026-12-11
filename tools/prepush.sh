#!/bin/sh
# The pre-push gates: `make prepush`.
#
#   tools/prepush.sh "<serial targets>" <gate> [<gate> ...]
#
# Builds what every gate reads, one target after another and alone (the serial targets); then runs
# the gates, which share nothing, at the same time. Each gate is `make <gate>`; its output goes to
# its own log, build/prepush-logs/<stamp>-<pid>/<gate>.log, and a one-line PASS or FAIL per gate
# says how long it took. A failing gate prints `FAIL: <gate>` with the tail of its log and its path.
# Every gate runs whatever another did. PREPUSH_SERIAL=1 runs the gates one at a time, in order.
# Every gate also has a hard time limit (tools/run_limited.py kills its whole process group): a pytest
# worker that dies of a segfault leaves the pytest parent waiting for ever (robo-control#103), and that
# must be a failure with a log, not a wait. The limits are several times a gate's usual time (host: about
# 1 min, pytest 1 min alone and up to 4 times that beside other gates, wander-test 2 min, playback-test 1 min):
# pytest 900 s and, because a slow run is not a hung one, 180 s without a line of output (PREPUSH_PYTEST_IDLE;
# measured under load, pytest's log was never silent for more than 5 s and the slowest test took 30 s: robo-control#155);
# wander-test 600 s, playback-test 300 s, host and any other gate 900 s. PREPUSH_LIMIT=<s>
# sets one limit for all of them; PREPUSH_GRACE (default 10 s) is the wait between SIGTERM and SIGKILL.
# Exit status 1 if anything failed.
set -u
cd "$(dirname "$0")/.."
MAKE_CMD=${MAKE:-make}
first=$1; shift
dir=build/prepush-logs/$(date +%Y%m%d-%H%M%S)-$$
mkdir -p "$dir"
rc=0

now() { date +%s; }

limit_for() {   # limit_for <gate>: its time limit in seconds
  [ -n "${PREPUSH_LIMIT:-}" ] && { echo "$PREPUSH_LIMIT"; return; }
  case $1 in playback-test) echo 300 ;; wander-test | parity-test) echo 600 ;; *) echo 900 ;; esac
}

idle_for() {    # idle_for <gate>: seconds its log may stay silent (0: no such limit); pytest prints as tests end
  case $1 in pytest) echo "${PREPUSH_PYTEST_IDLE:-180}" ;; *) echo 0 ;; esac
}

run_gate() {   # run_gate <gate>: leaves <gate>.log, <gate>.secs and (last) <gate>.rc
  [ -e "$dir/stopping" ] && { echo 130 > "$dir/$1.rc"; echo 0 > "$dir/$1.secs"; return; }
  t0=$(now)
  # run_limited is started in the background so that its pid is known (<gate>.pid): an interrupted gate
  # signals run_limited itself, which stops the command's group and every process it started in a session
  # of its own (a simulator stack of a test), instead of leaving them behind (robo-control#155).
  RUN_LIMITED_IDLE=$(idle_for "$1") RUN_LIMITED_WATCH="$dir/$1.log" \
    ${PREPUSH_PYTHON:-python3} tools/run_limited.py "$(limit_for "$1")" "${PREPUSH_GRACE:-10}" $MAKE_CMD "$1" > "$dir/$1.log" 2>&1 &
  echo $! > "$dir/$1.pid"
  wait $!
  r=$?
  echo $(( $(now) - t0 )) > "$dir/$1.secs"
  echo $r > "$dir/$1.rc.tmp"
  mv "$dir/$1.rc.tmp" "$dir/$1.rc"
}

report() {
  if [ "$(cat "$dir/$1.rc")" = 0 ]; then
    printf 'PASS  %-14s %4ss\n' "$1" "$(cat "$dir/$1.secs")"
  else
    printf 'FAIL: %s (%ss) -- its log: %s/%s.log\n' "$1" "$(cat "$dir/$1.secs")" "$dir" "$1"
    if [ "$(cat "$dir/$1.rc")" = 124 ]; then
      printf '    TIMED OUT after its %ss limit and was killed (a hung or dead test worker?); see the log for the last output\n' "$(limit_for "$1")"
    fi
    tail -n 25 "$dir/$1.log" | sed 's/^/    | /'
    rc=1
  fi
}

for t in $first; do
  printf '== %s ==\n' "$t"
  if ! $MAKE_CMD "$t"; then
    echo "FAIL: $t did not build; no gate ran"
    exit 1
  fi
done

# The path rule (tools/gate_plan.py, robo-control#155): a push of documents alone skips the simulator gates; the
# steps above always ran. Anything unrecognised, an unreadable diff or PREPUSH_ALL=1 runs every gate. It says which
# rule applied and what it skipped.
if [ "${PREPUSH_ALL:-0}" != 0 ]; then
  echo "gate plan: PREPUSH_ALL=1: every gate"
elif planned=$(${PREPUSH_PYTHON:-python3} tools/gate_plan.py --base "${PREPUSH_BASE:-origin/main}" "$@" 2> "$dir/plan.txt") && [ -n "$planned" ]; then
  sed 's/^/gate plan: /' "$dir/plan.txt"
  set -- $planned
else
  echo "gate plan: could not be made: every gate"
fi
printf '== gates: %s%s ==\n' "$*""$([ "${PREPUSH_SERIAL:-0}" != 0 ] && echo ' (one at a time)')"
# An interrupted gate stops each run_limited (its pid file), which stops what its command started; then the
# gates' subshells, and waits for them, so nothing outlives the gate.
stop_gates() {
  : > "$dir/stopping"
  for f in "$dir"/*.pid; do [ -f "$f" ] && kill -TERM "$(cat "$f")" 2>/dev/null; done
  wait 2>/dev/null
  exit 130
}
trap stop_gates INT TERM
t_all=$(now)
if [ "${PREPUSH_SERIAL:-0}" != 0 ]; then
  for g in "$@"; do run_gate "$g"; report "$g"; done
else
  for g in "$@"; do run_gate "$g" & done
  wait
  for g in "$@"; do report "$g"; done
fi
printf 'gates: %ss; logs in %s\n' $(( $(now) - t_all )) "$dir"
if [ "$rc" = 0 ]; then echo "prepush: all passed"; else echo "prepush FAILED"; fi
exit $rc
