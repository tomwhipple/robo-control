#!/bin/sh
# The runs on mira's GPU, one model after the other (one request at a time, 2 s pause). Log: build/run_mira.log
W=/home/claw/code/robo-control/.claude/worktrees/floor-opinion
PY=/home/claw/code/robo-control/.venv/bin/python
for m in qwen3.5:ctx96k qwen3-vl:8b-instruct bonsai-2:latest; do
  tag=$(echo "$m" | tr ':' '_')
  $PY $W/tools/floor_opinion_ask.py --model "$m" --tag "$tag" --stage both
done
echo ALLDONE
