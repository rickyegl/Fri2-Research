"""Standard-library utilities shipped inside the Colab job archive."""
import importlib.util
import json
from pathlib import Path
import shutil
import sys
import zipfile


def environment(name):
    """Return a command for the parent heartbeat loop, including on stripped Colab Python."""
    if importlib.util.find_spec('ensurepip') is not None:
        return [sys.executable,'-m','venv',name]
    if shutil.which('uv'):
        return ['uv','venv','--seed','--python',sys.executable,name]
    # No ensurepip, no uv. Use the host pip's --python feature to seed the target.
    code = """import sys,subprocess
from pathlib import Path
target = sys.argv[1]
subprocess.check_call([sys.executable,'-m','venv','--without-pip',target])
subprocess.check_call([sys.executable,'-m','pip','--python',str(Path(target)/'bin/python'),
                       'install','pip'])
"""
    return [sys.executable,'-c',code,name]


def recovery(out,archive,status):
    """Publish only atomic trainer checkpoints. An interrupted run never passes verification."""
    out,archive = Path(out),Path(archive)
    partial = archive.with_suffix('.part')
    files = [p for ext in ('npz','json') if (p:=out/'training'/('checkpoint.'+ext)).is_file()]
    with zipfile.ZipFile(partial,'w',zipfile.ZIP_DEFLATED) as z:
        z.writestr('status.json',json.dumps(dict(status,complete=False,error='interrupted run')))
        for p in files:
            z.write(p,str(p.relative_to(out)))
        for p in out.glob('*.log'):
            z.writestr(p.name,p.read_bytes()[-16384:])
    partial.replace(archive)


def publish(out,archive):
    archive = Path(archive)
    path = shutil.make_archive(str(archive.with_suffix('.next')),'zip',out)
    Path(path).replace(archive)
