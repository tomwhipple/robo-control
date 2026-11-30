#!/bin/sh
# The common-rules section at the top of AGENTS.md is the same, word for word, in biped-robot,
# robo-control and rover-bot (robo-control#33), and so is this script. It checks that AGENTS.md's
# section (from its BEGIN marker line to its END marker line) hashes to COMMON_SHA256 below.
#
#   tools/check_common_rules.sh [<checkout or AGENTS.md> ...]   (default: this repo's AGENTS.md)
#   tools/check_common_rules.sh . ../robot ../rover-cam          the three checkouts side by side
#
# To change the common rules: edit the section, run this script for the new hash, set it below, and
# make the same two changes in the other two repos. `make common-rules` runs it; `make prepush` too.
# POSIX sh and no GNU-only options: it runs on macOS as well.
set -u
COMMON_SHA256=70d3b3a9ed96c5a7f15e41161dff7d81dbd3f4bb5d852a6ab6a0a4e2fbbb22fa

cd "$(dirname "$0")/.."
[ $# -gt 0 ] || set -- AGENTS.md
if command -v sha256sum >/dev/null 2>&1; then sha() { sha256sum | cut -d' ' -f1; }
else sha() { shasum -a 256 | cut -d' ' -f1; }; fi

rc=0
for p in "$@"; do
  [ ! -d "$p" ] || p=$p/AGENTS.md
  if [ ! -f "$p" ]; then
    echo "common-rules: $p: no such file"; rc=1; continue
  fi
  begins=$(grep -c '^<!-- BEGIN common-rules' "$p")
  ends=$(grep -c '^<!-- END common-rules' "$p")
  if [ "$begins" != 1 ] || [ "$ends" != 1 ]; then
    echo "common-rules: $p needs exactly one BEGIN and one END common-rules marker (has $begins and $ends)"
    rc=1; continue
  fi
  got=$(sed -n '/^<!-- BEGIN common-rules/,/^<!-- END common-rules/p' "$p" | sha)
  if [ "$got" = "$COMMON_SHA256" ]; then
    echo "common-rules: $p: the shared section is unchanged"
  else
    echo "common-rules: $p: the shared section differs from the one all three robot repos pin"
    echo "  (sha256 $got, pinned $COMMON_SHA256 in tools/check_common_rules.sh)."
    echo "  Restore it from robo-control's AGENTS.md, or change it in all three repos with the new hash."
    rc=1
  fi
done
exit $rc
