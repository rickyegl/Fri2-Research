"""Train an outcome ranker on an explicit train/validation/test split, grouped by layout."""
import argparse
import csv
import json
from pathlib import Path
import numpy as np
from homebot.grasp import FEATURES, Ranker

def load(path):
    groups={}
    splits={s:[] for s in ('train','val','test')}
    with open(path,newline='') as f:
        for row in csv.DictReader(f):
            group,split=row['layout'].strip(),row['split']
            if not group or groups.setdefault(group,split)!=split:
                raise ValueError('missing layout or layout crosses splits')
            x=[float(row[k]) for k in FEATURES]
            if row['ok'] not in ('0','1') or not np.isfinite(x).all():
                raise ValueError('invalid trial')
            splits[split].append(x+[int(row['ok'])])
    result=[]
    for s,rows in splits.items():
        if len({r[-1] for r in rows})!=2:
            raise ValueError('need successes and failures in '+s)
        a=np.asarray(rows,dtype=np.float32)
        result.append((a[:,:-1],a[:,-1:]))
    return result

def train(path,out,epochs=80,gpu=False):
    # One implementation for the CPU test and CUDA via CuPy.
    if gpu:
        import cupy as xp
    else:
        xp=np
    (x,y),(vx,vy),(tx,ty)=load(path)
    out=Path(out)
    out.mkdir(parents=True,exist_ok=True)
    rng=np.random.default_rng(72)
    mean,std=x.mean(0),np.maximum(x.std(0),1e-5)
    inp,truth=[xp.asarray(a) for a in ((x-mean)/std,y)]
    valid,targets=[xp.asarray(a) for a in ((vx-mean)/std,vy)]
    def init(r,c):
        return xp.asarray(rng.normal(0,(2/c)**.5,(r,c)).astype('f'))
    params=[init(32,len(FEATURES)),xp.zeros(32,'f'),init(1,32),xp.zeros(1,'f')]
    m,v=[[xp.zeros_like(a) for a in params] for _ in range(2)]
    best=float('inf')
    step=0
    def forward(a):
        w,b,u,c=params
        h=xp.maximum(a@w.T+b,0)
        return h,1/(1+xp.exp(-xp.clip(h@u.T+c,-40,40)))
    for epoch in range(epochs):
        order=rng.permutation(len(x))
        for start in range(0,len(x),512):
            ix=xp.asarray(order[start:start+512])
            a=inp[ix]
            h,p=forward(a)
            # Binary cross entropy, ReLU and Adam.
            delta=(p-truth[ix])/len(ix)
            dh=(delta@params[2])*(h>0)
            grads=(dh.T@a,dh.sum(0),delta.T@h,delta.sum(0))
            step+=1
            for i,g in enumerate(grads):
                m[i]=.9*m[i]+.1*g
                v[i]=.999*v[i]+.001*g*g
                params[i]-=.003*(m[i]/(1-.9**step))/(xp.sqrt(v[i]/(1-.999**step))+1e-8)
        score=float(xp.mean((forward(valid)[1]-targets)**2))
        if score<best:
            best=score
            weights=[xp.asnumpy(p) if gpu else p.copy() for p in params]
            np.savez(out/'rank.npz',features=FEATURES,mean=mean,std=std,
                     w1=weights[0],b1=weights[1],w2=weights[2],b2=weights[3])
    model=Ranker(out/'rank.npz')
    pred=np.array([model(a) for a in tx])
    report=dict(rows=[len(x),len(vx),len(tx)],val_brier=best,
                test_brier=float(np.mean((pred-ty[:,0])**2)),
                constant_brier=float(np.mean((y.mean()-ty)**2)))
    (out/'rank.json').write_text(json.dumps(report,indent=2))
    return report

if __name__=='__main__':
    p=argparse.ArgumentParser()
    p.add_argument('csv')
    p.add_argument('--gpu',action='store_true')
    p.add_argument('--out',default='artifacts')
    a=p.parse_args()
    print(train(a.csv,a.out,gpu=a.gpu))
