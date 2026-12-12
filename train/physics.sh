#!/usr/bin/env bash
# Dedicated native MuJoCo reference run on Colab. No credentials or scenes in the upload.
set -euo pipefail
cd "$(git rev-parse --show-toplevel)"
seed=${1:-617034}
count=${2:-1000}
workers=${3:-2}
[[ "$seed" =~ ^[0-9]+$ && "$count" =~ ^[0-9]+$ && "$workers" =~ ^[0-9]+$ ]] || exit 2
(( count > 0 && count % 2 == 0 && workers > 0 )) || exit 2
git diff --quiet HEAD -- train/colab_runtime.py sim train/physics.sh train/physics_remote.py || {
    echo "Commit or set aside local simulation edits first." >&2
    exit 1
}
sha=$(git rev-parse HEAD)
session="fri2-physics-$(date +%s)-$$"
tmp=$(mktemp -d)
trap 'rm -rf "$tmp"' EXIT
git archive --format=zip --output="$tmp/code.zip" "$sha" -- train/colab_runtime.py sim
printf '%s %s %s %s\n' "$sha" "$seed" "$count" "$workers" > "$tmp/args.txt"
# Native MuJoCo is CPU based. Select an L4 VM only when explicitly requested.
device=()
if [[ "${FRI2_L4:-0}" == 1 ]]; then device=(--gpu L4); fi
colab new -s "$session" "${device[@]}"
trap 'colab stop -s "$session" || echo "Check colab sessions for $session" >&2; rm -rf "$tmp"' EXIT
colab upload -s "$session" "$tmp/code.zip" /content/fri2.zip
colab upload -s "$session" "$tmp/args.txt" /content/fri2-args.txt
colab exec -s "$session" -f train/physics_remote.py
mkdir -p artifacts
colab download -s "$session" /content/fri2-results.zip "artifacts/$session.zip"
python3 - "artifacts/$session.zip" "$sha" "$seed" "$count" <<'PY'
import hashlib,json,sys,zipfile
path,sha,seed,count=sys.argv[1:]
with zipfile.ZipFile(path) as z:
    a=json.loads(z.read('summary.json'))
    rows=z.read('trials.jsonl')
    if not (a['source']==sha and a['seed']==int(seed) and
            a['overall']['attempts']==len(rows.splitlines())==int(count) and
            hashlib.sha256(rows).hexdigest()==a['trials_sha256']):
        raise SystemExit('Downloaded benchmark did not match the request')
    print(path, a['overall'])
PY
