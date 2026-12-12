"""Deterministic fabricated data to check the training infrastructure only."""
import csv,sys
import numpy as np
from homebot.grasp import FEATURES
def fixture(path):
    rng=np.random.default_rng(364)
    with open(path,'w',newline='') as f:
        w=csv.writer(f)
        w.writerow(['layout','split',*FEATURES,'ok'])
        for group in range(30):
            split='train' if group<20 else 'val' if group<25 else 'test'
            for _ in range(64):
                x=rng.random(len(FEATURES))
                y=int(x[2]+x[3]-x[5]+rng.normal(0,.08)<.5)
                w.writerow([group,split,*x,y])
if __name__=='__main__': fixture(sys.argv[1])
