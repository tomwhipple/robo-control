#!/bin/sh
# The Mac reference run (qwen4:35b-a3b-nvfp4 has the vision capability). Log: build/run_mac.log
W=/home/claw/code/robo-control/.claude/worktrees/floor-opinion
PY=/home/claw/code/robo-control/.venv/bin/python
$PY $W/tools/floor_opinion_ask.py --model qwen4:35b-a3b-nvfp4 --host http://100.122.143.78:11434 --tag mac_qwen4 --stage both
echo ALLDONE
