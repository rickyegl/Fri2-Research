#!/usr/bin/env bash
# Run from the checkout root. Explicit allowlist, never upload the entire working tree.
set -euo pipefail
mode=${1:-smoke}
case "$mode" in
  smoke) ;;
  rank) test -f datasets/trials.csv ;;
  segment) test -f datasets/seg/names.txt ;;
  *) echo "Usage: bash train/colab.sh smoke|rank|segment" >&2; exit 2 ;;
esac
session="home-$mode-$(date +%s)"
tmp=$(mktemp -d)
trap 'rm -rf "$tmp"' EXIT
python3 - "$mode" "$tmp/input.zip" <<'PY'
from pathlib import Path
from zipfile import ZipFile,ZIP_DEFLATED
import sys
paths=[Path(x) for x in ('homebot/__init__.py','homebot/grasp.py','train/__init__.py',
                         'train/rank.py','train/smoke.py','train/segment.py')]
if sys.argv[1]=='rank': paths.append(Path('datasets/trials.csv'))
if sys.argv[1]=='segment':
    paths.append(Path('datasets/seg/names.txt'))
    for kind in ('images','labels'):
        for split in ('train','val','test'):
            paths.extend(p for p in Path('datasets/seg',kind,split).glob('*')
                         if p.suffix.lower() in ('.jpg','.jpeg','.png','.txt'))
with ZipFile(sys.argv[2],'w',ZIP_DEFLATED) as z:
    for p in paths:
        if p.resolve()!=Path.cwd()/p or not p.is_file(): raise ValueError(p)
        z.write(p)
    z.writestr('mode.txt',sys.argv[1])
PY
colab new -s "$session" --gpu L4
trap 'colab stop -s "$session" || true; rm -rf "$tmp"' EXIT
colab upload -s "$session" "$tmp/input.zip" /content/input.zip
colab exec -s "$session" -f train/remote.py
mkdir -p artifacts
colab download -s "$session" /content/output.zip "artifacts/$session.zip"
echo "Saved artifacts/$session.zip"
