#!/usr/bin/env bash
# Train a bounded residual controller in a fresh Colab CPU session.
set -euo pipefail
cd "$(git rev-parse --show-toplevel)"
updates=${1:-10}
[[ "$updates" =~ ^[1-9][0-9]{0,3}$ ]] || exit 2
git diff --quiet HEAD -- train/colab_runtime.py sim train/grip train/grip.sh warpbench/native.py warpbench/trace.c || {
  echo 'Use a committed training snapshot.' >&2
  exit 1
}
tmp=$(mktemp -d)
trap 'rm -rf "$tmp"' EXIT
sha=$(git rev-parse HEAD)
session="fri2-grip-$(date +%s)-$$"
git archive --format=zip --output="$tmp/code.zip" "$sha" -- train/colab_runtime.py sim train/__init__.py train/grip \
  warpbench/__init__.py warpbench/native.py warpbench/trace.c
printf '%s %s\n' "$sha" "$updates" > "$tmp/job"
colab new -s "$session"
trap 'colab stop -s "$session" || echo "Check colab sessions for $session" >&2; rm -rf "$tmp"' EXIT
colab upload -s "$session" "$tmp/code.zip" /content/grip.zip
colab upload -s "$session" "$tmp/job" /content/grip-job
status=0
colab exec -s "$session" -f train/grip/remote.py || {
  status=$?
  echo "Colab disconnected or failed. Trying the most recent checkpoint archive." >&2
}
mkdir -p artifacts
file="artifacts/$session.zip"
colab download -s "$session" /content/grip-results.zip "$file"
echo "Downloaded $file"
python3 -m train.grip.verify "$file" "$sha" "$updates"
exit "$status"
