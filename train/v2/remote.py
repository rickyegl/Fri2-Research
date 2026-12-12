"""Single fresh Colab session, native physics, heartbeat and diagnostic download."""
import hashlib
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
    sha,updates,mode,stage = (home/'v2-job').read_text().split()
    env = dict(os.environ, FRI2_SOURCE=sha, OPENBLAS_NUM_THREADS='1',
               OMP_NUM_THREADS='1', PYTHONUNBUFFERED='1')
    with tempfile.TemporaryDirectory(dir=home) as tmp:
        root = Path(tmp)
        with zipfile.ZipFile(home/'v2.zip') as z:
            z.extractall(root)
        runtime = runpy.run_path(str(root/'train/colab_runtime.py'))
        out = root/'outputs'
        out.mkdir()
        py = str(root/'venv/bin/python')
        status = dict(source=sha,updates=int(updates),mode=mode,stage=stage,complete=False)

        archive = home/'v2-results.zip'

        def run(name, args):
            print('Starting',name,flush=True)
            runtime['recovery'](out,archive,status)
            next_save = time.monotonic()+60
            log = out/(name+'.log')
            with log.open('w') as f:
                with subprocess.Popen(args,cwd=root,env=env,stdout=f,stderr=subprocess.STDOUT) as proc:
                    start = time.monotonic()
                    while proc.poll() is None:
                        try:
                            proc.wait(timeout=10)
                        except subprocess.TimeoutExpired:
                            if name=='train' and time.monotonic()>=next_save:
                                runtime['recovery'](out,archive,status)
                                next_save = time.monotonic()+60
                            lines = log.read_text(errors='replace').splitlines()
                            print(name,int(time.monotonic()-start),'seconds',
                                  lines[-1][-160:] if lines else '',flush=True)
            print(log.read_text(errors='replace')[-900:],flush=True)
            if proc.returncode:
                raise RuntimeError(name+' failed, inspect the logs')

        try:
            run('env',runtime['environment']('venv'))
            run('install',[py,'-m','pip','install','-q','-r','sim/requirements.txt'])
            run('tests',[py,'-m','unittest','-v','train.v2.checks'])
            extra = [] if mode=='analytical' else ['--'+mode,str(home/'v2-input')]
            run('train',[py,'-m','train.v2.fit','--out','outputs/training','--updates',updates]+extra)
            # A repeat at the same update copies the checkpoint without another optimizer step.
            if not (out/'training/progress.json').exists():
                run('recover',[py,'-c',
                     "from train.v2.fit import restore,write,Path; "
                     "m=restore(Path('outputs/training/checkpoint.npz'))[-1]; "
                     "write(Path('outputs/training/progress.json'),"
                     "dict(config=m['config'],updates=m['history']))"])
            if stage=='evaluate':
                run('evaluate',[py,'-m','train.v2.evaluate','--checkpoint',
                                'outputs/training/checkpoint.npz','--seed','960002',
                                '--out','outputs/evaluation'])
            status['complete'] = True
        except Exception as error:
            status['error'] = str(error)
        finally:
            status['sha256'] = {str(p.relative_to(out)):hashlib.sha256(p.read_bytes()).hexdigest()
                                for p in out.rglob('*') if p.is_file()}
            (out/'status.json').write_text(json.dumps(status,indent=2))
            runtime['publish'](out,archive)


main()
