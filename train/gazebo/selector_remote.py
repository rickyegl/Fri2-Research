"""Run inside a disposable Colab L4 session. Heartbeat and atomic snapshots."""
import json
import os
from pathlib import Path
import runpy
import subprocess
import sys
import tempfile
import time
import zipfile


def main():
    home = Path('/content')
    revision = (home/'selector-revision').read_text().strip()
    with tempfile.TemporaryDirectory(dir=home) as tmp:
        root = Path(tmp)
        with zipfile.ZipFile(home/'selector.zip') as z:
            z.extractall(root)
        publish = runpy.run_path(str(root/'train/colab_runtime.py'))['publish']
        report = root/'report'
        report.mkdir()
        env = dict(os.environ,OPENBLAS_NUM_THREADS='1',OMP_NUM_THREADS='1',
                   MKL_NUM_THREADS='1',PYTHONUNBUFFERED='1',
                   PYTHONPATH=str(root/'local/GraspGenX')+os.pathsep+str(root))

        def snapshot(stage, complete=False):
            (report/'status.json').write_text(json.dumps(dict(
                revision=revision,stage=stage,complete=complete)))
            publish(report,home/'selector-results.zip')

        def run(stage,*args):
            snapshot(stage)
            log = report/(stage+'.log')
            with log.open('w') as f:
                start = time.monotonic()
                with subprocess.Popen(args,cwd=root,env=env,stdout=f,
                                      stderr=subprocess.STDOUT) as proc:
                    while proc.poll() is None:
                        try:
                            proc.wait(timeout=10)
                        except subprocess.TimeoutExpired:
                            print(stage,round(time.monotonic()-start),'seconds',flush=True)
                            snapshot(stage)
            print(log.read_text(errors='replace')[-1200:],flush=True)
            if proc.returncode:
                snapshot(stage+' failed')
                raise RuntimeError(stage)

        py = sys.executable
        run('environment',py,'-c',"import torch; print(torch.__version__,torch.cuda.get_device_name()); assert 'L4' in torch.cuda.get_device_name()")
        run('setup','bash','train/gazebo/ggx_setup.sh')
        run('assets',py,'-m','train.gazebo.assets','--workers','3')
        run('checks',py,'-m','unittest','train.gazebo.selector_checks')
        split = ['--seed','984957','--cases','32']
        run('proposals',py,'-m','train.gazebo.ggx_proposals','--device','cuda',
            '--weights','local/weights','--source-hand','--out','local/predictions',
            '--only','ycb_037_scissors','ycb_042_adjustable_wrench',*split)
        for mode,flags in [('mixed',[]),('analytic',['--analytical'])]:
            run(mode,py,'-m','train.gazebo.selector_bench','--workers','4',
                '--cache','local/predictions','--out','report/'+mode,*split,*flags)
        snapshot('done',True)


if __name__ == '__main__':
    main()
