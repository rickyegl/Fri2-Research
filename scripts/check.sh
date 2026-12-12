#!/usr/bin/env bash
set -euo pipefail
bash -n train/colab.sh
bash -n train/v2.sh
python -m compileall -q homebot challenge train
python -m unittest discover -v
tmp=$(mktemp -d)
trap 'rm -rf "$tmp"' EXIT
python -m train.smoke "$tmp/synthetic.csv"
python -m train.rank "$tmp/synthetic.csv" --out "$tmp/weights"
python -m homebot.replay --ranker "$tmp/weights/rank.npz"
python -m challenge.run --log "$tmp/course.json"
python -m challenge.run --miss cup --log "$tmp/missed.json"
python -m challenge.metrics "$tmp/course.json" "$tmp/missed.json"
