"""Colab CLI entry point. Download checkpoints and errors even when a stage fails."""
import json
import os
from pathlib import Path
import runpy
import subprocess
import tempfile
import time
import zipfile


def main():
    home = Path('/content')
    sha, updates = (home/'grip-job').read_text().split()
    env = dict(os.environ, FRI2_SOURCE=sha, OPENBLAS_NUM_THREADS='1',
               OMP_NUM_THREADS='1', PYTHONUNBUFFERED='1')
    with tempfile.TemporaryDirectory(dir=home) as tmp:
        root = Path(tmp)
        with zipfile.ZipFile(home/'grip.zip') as z:
            z.extractall(root)
        runtime = runpy.run_path(str(root/'train/colab_runtime.py'))
        out = root/'outputs'
        out.mkdir()
        py = str(root/'venv/bin/python')
        status = dict(source=sha, updates=int(updates), complete=False)

        archive = home/'grip-results.zip'

        def run(name, cmd):
            print('Starting',name,flush=True)
            runtime['recovery'](out,archive,status)
            next_save = time.monotonic()+60
            with (out/(name+'.log')).open('w') as log:
                with subprocess.Popen(cmd,cwd=root,env=env,stdout=log,stderr=subprocess.STDOUT) as proc:
                    start = time.monotonic()
                    while proc.poll() is None:
                        try:
                            proc.wait(timeout=10)
                        except subprocess.TimeoutExpired:
                            if name=='train' and time.monotonic()>=next_save:
                                runtime['recovery'](out,archive,status)
                                next_save = time.monotonic()+60
                            print(name,int(time.monotonic()-start),'seconds',flush=True)
            print((out/(name+'.log')).read_text(errors='replace')[-1000:],flush=True)
            if proc.returncode:
                raise RuntimeError(name+' failed, check the archived log')

        try:
            run('env',runtime['environment']('venv'))
            run('install',[py,'-m','pip','install','-q','-r','sim/requirements.txt'])
            run('train',[py,'-m','train.grip.fit','--out','outputs/training','--updates',updates])
            run('evaluate',[py,'-m','train.grip.evaluate','--out','outputs/evaluation',
                            '--validation-worlds','1800','--seed','617038',
                            '--checkpoint','outputs/training/checkpoint.json'])
            status['complete'] = True
        except Exception as e:
            status['error'] = str(e)
        finally:
            (out/'status.json').write_text(json.dumps(status))
            runtime['publish'](out,archive)


main()
