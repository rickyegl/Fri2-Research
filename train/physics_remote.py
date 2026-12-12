"""Executed on a fresh Colab VM by physics.sh. Heartbeats cover installs and long simulations."""
import os, subprocess, zipfile, tempfile, time
from pathlib import Path
import runpy

def main():
    os.chdir('/content')
    sha,seed,count,workers=Path('fri2-args.txt').read_text().split()
    with tempfile.TemporaryDirectory(dir='/content') as tmp:
        with zipfile.ZipFile('fri2.zip') as z:
            z.extractall(tmp)
        runtime = runpy.run_path(str(Path(tmp)/'train/colab_runtime.py'))
        python=str(Path(tmp)/'env/bin/python')
        env=dict(os.environ,FRI2_SOURCE=sha,OMP_NUM_THREADS='1',OPENBLAS_NUM_THREADS='1')
        def run(cmd):
            print('Running',cmd[1:4],flush=True)
            with subprocess.Popen(cmd,cwd=tmp,env=env,stdout=subprocess.PIPE,stderr=subprocess.STDOUT,
                                  text=True) as proc:
                start=time.monotonic()
                while True:
                    try:
                        output,_=proc.communicate(timeout=10)
                        print(output[-4000:],flush=True)
                        if proc.returncode:raise subprocess.CalledProcessError(proc.returncode,cmd)
                        break
                    except subprocess.TimeoutExpired:
                        print('Fri2 job active for',int(time.monotonic()-start),'seconds',flush=True)
        run(runtime['environment']('env'))
        run([python,'-m','pip','install','-q','-r','sim/requirements.txt'])
        run([python,'-m','sim.benchmark','--seed',seed,'--attempts',count,'--workers',workers,'--out','results'])
        runtime['publish'](Path(tmp)/'results',Path('/content/fri2-results.zip'))

main()
