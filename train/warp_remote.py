"""Run inside an isolated Colab session. Archive partial diagnostics on subprocess failure."""
import importlib.util
import json
import os
from pathlib import Path
import shutil
import subprocess
import sys
import tempfile
import threading
import time
import zipfile


def main():
    home = Path('/content')
    env = dict(os.environ, FRI2_SOURCE=(home/'revision').read_text().strip(),
               FRI2_TEST_DEVICE='cuda:0', OPENBLAS_NUM_THREADS='1', OMP_NUM_THREADS='1', PYTHONUNBUFFERED='1')
    with tempfile.TemporaryDirectory(dir=home) as tmp:
        root = Path(tmp)
        with zipfile.ZipFile(home/'warp.zip') as archive:
            archive.extractall(root)
        out = root/'report'
        out.mkdir()
        py = str(root/'venv/bin/python')
        failures = []

        current = ['setup']

        def snapshot(status):
            # Keep a current archive on disk so a dropped connection still leaves evidence.
            (out/'failures.json').write_text(json.dumps(status))
            shutil.make_archive(str(home/'warp-results'), 'zip', out)

        def monitor(stop):
            # Diagnostic only: GPU utilization, VRAM and host memory once per second.
            with (out/'resources.csv').open('w') as f:
                f.write('elapsed_s,step,gpu_util_pct,vram_used_mib,host_available_mib\n')
                start = time.monotonic()
                while not stop.wait(1):
                    try:
                        gpu = subprocess.run(['nvidia-smi','--query-gpu=utilization.gpu,memory.used',
                                              '--format=csv,noheader,nounits'], capture_output=True,
                                             text=True, timeout=5).stdout.strip().replace(' ', '')
                        mem = next(int(l.split()[1])//1024 for l in open('/proc/meminfo')
                                   if l.startswith('MemAvailable'))
                        f.write(f'{time.monotonic()-start:.0f},{current[0]},{gpu},{mem}\n')
                        f.flush()
                    except Exception:
                        pass

        stop = threading.Event()
        threading.Thread(target=monitor, args=(stop,), daemon=True).start()

        def run(label, cmd):
            current[0] = label
            snapshot(failures + ['interrupted during '+label])
            print('Starting', label, flush=True)
            with (out/(label+'.log')).open('w') as log:
                with subprocess.Popen(cmd, env=env, cwd=root, stdout=log, stderr=subprocess.STDOUT) as p:
                    start = time.monotonic()
                    while p.poll() is None:
                        try:
                            p.wait(timeout=10)
                        except subprocess.TimeoutExpired:
                            print(label, int(time.monotonic()-start), 'seconds', flush=True)
            print((out/(label+'.log')).read_text(errors='replace')[-950:], flush=True)
            if p.returncode:
                failures.append(label)
            snapshot(failures)
            return not p.returncode

        try:
            if not run('hardware',['nvidia-smi']): return
            # Colab's system Python can ship without ensurepip, which breaks `python -m venv`.
            # Fall back to uv (preinstalled on Colab) to create the same isolated venv with pip.
            if importlib.util.find_spec('ensurepip'):
                venv = [sys.executable,'-m','venv','venv']
            else:
                venv = ['uv','venv','--seed','--python',sys.executable,'venv']
            if not run('venv',venv): return
            if not run('install',[py,'-m','pip','install','-q','-r','warpbench/requirements.txt']): return
            if not run('grip_tests',
                       [py,'-m','unittest','-v','warpbench.checks.TestWarp']): return
            if not run('paired',[py,'-m','warpbench.run','--out','report/paired']): return
            if not run('compare',[py,'-m','warpbench.compare','report/paired']): return
            # Processes release all device allocations between sizes. The sweep is diagnostic.
            for size in [256,512,1024,2048,4096,8192,16384]:
                if not run('sweep-'+str(size),[py,'-m','warpbench.sweep','--worlds',str(size),
                           '--out','report/sweep-'+str(size)+'.json']):
                    break
        except Exception as error:
            failures.append(str(error))
        finally:
            stop.set()
            time.sleep(1.5)
            snapshot(failures)


main()
