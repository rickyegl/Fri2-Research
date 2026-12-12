"""Public native benchmark, executed on Colab in a dedicated CPU session."""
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
    sha,seed = (home/'v4-job').read_text().split()
    env = dict(os.environ,FRI2_SOURCE=sha,OPENBLAS_NUM_THREADS='1',OMP_NUM_THREADS='1',PYTHONUNBUFFERED='1')
    with tempfile.TemporaryDirectory(dir=home) as tmp:
        root = Path(tmp)
        with zipfile.ZipFile(home/'v4.zip') as z:
            z.extractall(root)
        runtime = runpy.run_path(str(root/'train/colab_runtime.py'))
        out = root/'report'
        out.mkdir()
        py = str(root/'env/bin/python')

        def snapshot(complete,error=''):
            (out/'status.json').write_text(json.dumps(dict(complete=complete,error=error)))
            runtime['publish'](out,home/'v4-results.zip')

        def run(stage,args):
            print('Starting',stage,flush=True)
            snapshot(False,'interrupted during '+stage)
            log = out/(stage+'.log')
            with log.open('w') as f:
                with subprocess.Popen(args,cwd=root,env=env,stdout=f,stderr=subprocess.STDOUT) as proc:
                    start = time.monotonic()
                    previous = 0
                    while proc.poll() is None:
                        try:
                            proc.wait(timeout=10)
                        except subprocess.TimeoutExpired:
                            print(stage,int(time.monotonic()-start),'seconds',flush=True)
                            completed = len(list(out.rglob('*.jsonl')))
                            if completed>previous:
                                snapshot(False,'incomplete evaluation')
                                previous = completed
            print(log.read_text(errors='replace')[-900:],flush=True)
            if proc.returncode:
                raise RuntimeError(stage+' failed')

        try:
            run('bootstrap',runtime['environment']('env'))
            run('install',[py,'-m','pip','install','-q','-r','sim/requirements.txt'])
            run('tests',[py,'-m','unittest','-v','train.v4.checks'])
            run('evaluate',[py,'-m','train.v4.evaluate','--seed',seed,'--out','report/results'])
            for f in (out/'results').iterdir():
                f.replace(out/f.name)
            (out/'results').rmdir()
        except Exception as error:
            snapshot(False,str(error))
        else:
            snapshot(True)


main()
