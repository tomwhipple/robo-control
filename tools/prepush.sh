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
# 2 min, pytest 85 s, wander-test 2 min, playback-test 1 min, all side by side on a loaded machine):
# pytest 300 s, wander-test 600 s, playback-test 300 s, host and any other gate 900 s. PREPUSH_LIMIT=<s>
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
  case $1 in pytest | playback-test) echo 300 ;; wander-test | parity-test) echo 600 ;; *) echo 900 ;; esac
}

run_gate() {   # run_gate <gate>: leaves <gate>.log, <gate>.secs and (last) <gate>.rc
  t0=$(now)
  ${PREPUSH_PYTHON:-python3} tools/run_limited.py "$(limit_for "$1")" "${PREPUSH_GRACE:-10}" $MAKE_CMD "$1" > "$dir/$1.log" 2>&1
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

printf '== gates: %s%s ==\n' "$*" "$([ "${PREPUSH_SERIAL:-0}" != 0 ] && echo ' (one at a time)')"
trap 'kill $(jobs -p) 2>/dev/null; exit 130' INT TERM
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
