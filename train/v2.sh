#!/usr/bin/env bash
# Explicitly start one new CPU session for v2. Never attach to another job.
set -euo pipefail
cd "$(git rev-parse --show-toplevel)"
input=${1:?Pass a private v2 checkpoint.npz, v1 policy.json, or the word analytical}
updates=${2:-716}
stage=${3:-evaluate}
[[ "$updates" =~ ^[1-9][0-9]{0,4}$ && "$updates" -lt 20000 ]] || exit 2
[[ "$stage" == train || "$stage" == evaluate ]] || exit 2
paths=(train/colab_runtime.py sim train/__init__.py train/v2 train/grip/__init__.py train/grip/{env,agent,fit,evaluate}.py warpbench/{__init__,native}.py warpbench/trace.c)
git diff --quiet HEAD -- train/v2.sh "${paths[@]}" || { echo 'Commit local code edits first.' >&2; exit 1; }
case "$input" in
  analytical) mode=analytical ;;
  *.npz) mode=resume ;;
  *.json) mode=base ;;
  *) exit 2 ;;
esac
if [[ "$mode" != analytical ]]; then
  python3 -m train.v2.verify input "$input"
fi
tmp=$(mktemp -d)
trap 'rm -rf "$tmp"' EXIT
sha=$(git rev-parse HEAD)
session="fri2-v2-$(date +%s)-$$"
git archive --format=zip --output="$tmp/code.zip" "$sha" -- "${paths[@]}"
printf '%s %s %s %s\n' "$sha" "$updates" "$mode" "$stage" >"$tmp/job"
colab new -s "$session"
trap 'colab stop -s "$session" || echo "Check colab sessions for $session" >&2; rm -rf "$tmp"' EXIT
colab upload -s "$session" "$tmp/code.zip" /content/v2.zip
colab upload -s "$session" "$tmp/job" /content/v2-job
if [[ "$mode" != analytical ]]; then
  colab upload -s "$session" "$input" /content/v2-input
fi
status=0
colab exec -s "$session" -f train/v2/remote.py || {
  status=$?
  echo "Colab disconnected or failed. Trying the most recent checkpoint archive." >&2
}
mkdir -p artifacts
file="artifacts/$session.zip"
colab download -s "$session" /content/v2-results.zip "$file"
echo "Downloaded $file"
python3 -m train.v2.verify results "$file" "$sha" "$updates" "$stage"
exit "$status"
