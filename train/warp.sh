#!/usr/bin/env bash
# One isolated L4 session. Download diagnostic evidence even when parity fails.
set -euo pipefail
cd "$(git rev-parse --show-toplevel)"
git diff --quiet HEAD -- train/colab_runtime.py sim warpbench train/warp.sh train/warp_remote.py || {
  echo 'Commit the simulation and runner edits before benchmarking.' >&2
  exit 1
}
sha=$(git rev-parse HEAD)
session="fri2-warp-$(date +%s)-$$"
tmp=$(mktemp -d)
trap 'rm -rf "$tmp"' EXIT
git archive --format=zip --output="$tmp/code.zip" "$sha" -- train/colab_runtime.py sim warpbench
printf '%s\n' "$sha" >"$tmp/revision"
colab new -s "$session" --gpu L4
trap 'colab stop -s "$session" || echo "Check colab sessions for $session" >&2; rm -rf "$tmp"' EXIT
colab upload -s "$session" "$tmp/code.zip" /content/warp.zip
colab upload -s "$session" "$tmp/revision" /content/revision
status=0
# A dropped connection must not discard completed results: download the latest archive anyway.
colab exec -s "$session" -f train/warp_remote.py || {
  status=$?
  echo "Remote run failed or disconnected (status $status). Downloading the latest archive." >&2
}
mkdir -p artifacts
zip="artifacts/$session.zip"
colab download -s "$session" /content/warp-results.zip "$zip"
echo "Downloaded $zip"
python3 -m warpbench.verify "$zip" "$sha"
exit "$status"
