"""Run inside a fresh Colab runtime using train/colab.sh."""
import os,subprocess,sys,shutil,zipfile
from pathlib import Path
os.chdir('/content')
with zipfile.ZipFile('input.zip') as z: z.extractall('job')
os.chdir('job')
def call(*args): subprocess.run([sys.executable,'-m',*args],check=True)
mode=Path('mode.txt').read_text()
subprocess.run(['nvidia-smi','-L'],check=True)
if mode=='segment':
    call('pip','install','-q','ultralytics>=8.3,<9','onnx>=1.14,<2')
    call('train.segment','datasets/seg')
else:
    import importlib.util
    if importlib.util.find_spec('cupy') is None:
        import torch
        cuda=torch.version.cuda.split('.')[0]
        call('pip','install','-q','cupy-cuda'+cuda+'x')
    if mode=='smoke': call('train.smoke','fixture.csv')
    call('train.rank','fixture.csv' if mode=='smoke' else 'datasets/trials.csv','--gpu')
    if mode=='smoke': Path('artifacts/SMOKE_ONLY').touch()
Path('artifacts/environment.txt').write_bytes(subprocess.check_output([sys.executable,'-m','pip','freeze']))
shutil.make_archive('/content/output','zip','artifacts')
