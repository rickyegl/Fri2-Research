#!/usr/bin/env bash
# Colab CLI driver for a dedicated L4 VM. Keep native physics, use CUDA for proposals.
set -euo pipefail
cd "$(git rev-parse --show-toplevel)"
tmp=$(mktemp -d)
trap 'rm -rf "$tmp"' EXIT
session="fri2-selector-$(date +%s)-$$"
sha=$(git rev-parse HEAD)
paths=(sim/assets 'sim/*.py' 'train/*.py' train/gazebo/ggx_setup.sh
       train/gazebo/requirements.txt sim/requirements.txt warpbench/{__init__,native}.py warpbench/trace.c)
git diff --quiet HEAD -- "${paths[@]}" || { echo 'Use the tested commit in a clean checkout.' >&2; exit 1; }
git archive --format=zip --output="$tmp/job.zip" HEAD -- "${paths[@]}"
printf '%s\n' "$sha" > "$tmp/revision"
colab new -s "$session" --gpu L4
trap 'colab stop -s "$session" || true; rm -rf "$tmp"' EXIT
colab upload -s "$session" "$tmp/job.zip" /content/selector.zip
colab upload -s "$session" "$tmp/revision" /content/selector-revision
colab exec -s "$session" -f train/gazebo/selector_remote.py || echo 'Checking saved job status'
mkdir -p artifacts
file="artifacts/$session.zip"
colab download -s "$session" /content/selector-results.zip "$file"
python - "$file" "$sha" <<'PY'
import sys,zipfile,json
with zipfile.ZipFile(sys.argv[1]) as z:
    info=json.loads(z.read('status.json'))
    if not info['complete'] or info['revision']!=sys.argv[2]:
        raise SystemExit(f'Incomplete run in {sys.argv[1]}: {info}')
    for mode in ('mixed','analytic'):
        report=json.loads(z.read(mode+'/summary.json'))
        if report['seed']!=984957 or report['overall']['requests']!=64:
            raise SystemExit('Wrong evaluation split')
        print(mode,report['overall'])
print(sys.argv[1])
PY
