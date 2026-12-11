#!/bin/sh
# Further models on mira's GPU, after run_mira.sh has finished (waits for its ALLDONE line). Log: build/run_mira2.log
W=/home/claw/code/robo-control/.claude/worktrees/floor-opinion
PY=/home/claw/code/robo-control/.venv/bin/python
until grep -q ALLDONE $W/build/run_mira.log; do sleep 10; done
for m in qwen2.5vl:latest qwen3-vl:4b-instruct; do
  tag=$(echo "$m" | tr ':' '_')
  $PY $W/tools/floor_opinion_ask.py --model "$m" --tag "$tag" --stage both
done
echo ALLDONE
