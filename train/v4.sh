#!/usr/bin/env bash
# Six native paired tests. No model weights or keys are uploaded.
set -euo pipefail
cd "$(git rev-parse --show-toplevel)"
seed=${1:-995000}
[[ "$seed" =~ ^[1-9][0-9]{0,8}$ ]] || exit 2
paths=(sim train/{__init__,colab_runtime}.py train/grip/{__init__,env,agent,fit,evaluate}.py train/v3/{__init__,planner,plate}.py train/v4 warpbench/{__init__,native}.py warpbench/trace.c)
git diff --quiet HEAD -- train/v4.sh "${paths[@]}" || { echo 'Commit simulation edits first.' >&2; exit 1; }
tmp=$(mktemp -d)
trap 'rm -rf "$tmp"' EXIT
sha=$(git rev-parse HEAD)
session="fri2-v4-$(date +%s)-$$"
git archive --format=zip --output="$tmp/code.zip" "$sha" -- "${paths[@]}"
printf '%s %s\n' "$sha" "$seed" >"$tmp/job"
colab new -s "$session"
trap 'colab stop -s "$session" || echo "Check colab sessions for $session" >&2; rm -rf "$tmp"' EXIT
colab upload -s "$session" "$tmp/code.zip" /content/v4.zip
colab upload -s "$session" "$tmp/job" /content/v4-job
status=0
colab exec -s "$session" -f train/v4/remote.py || status=$?
mkdir -p artifacts
file="artifacts/$session.zip"
colab download -s "$session" /content/v4-results.zip "$file"
echo "Downloaded $file"
python3 -m train.v4.verify "$file" "$sha" "$seed"
exit "$status"
