"""Check the saved per-attempt ledger against the source, randomized inputs and aggregate."""
import argparse
import hashlib
import json
from pathlib import Path
from sim.benchmark import summarize
from sim.scene import sample, SIDES
from sim.trial import SCORE

def audit(root,attempts):
    root=Path(root)
    raw=(root/'trials.jsonl').read_bytes()
    info=json.loads((root/'summary.json').read_text())
    if hashlib.sha256(raw).hexdigest()!=info['trials_sha256']:
        raise ValueError('corrupted trial ledger')
    rows=[json.loads(s) for s in raw.splitlines()]
    for i,row in enumerate(rows):
        obj=sample(info['seed'],i//2,SIDES[i%2])
        if not all(row[k]==v for k,v in json.loads(json.dumps(obj.record())).items()):
            raise ValueError(f'row {i} does not match randomization')
        if row['success']!=(row['outcome']=='success'):
            raise ValueError(f'contradictory outcome at {i}')
        if row['success'] and (row['collision'] or row['premature_release']
             or not row['sustained_lift'] or row['min_carry_rise_m']<SCORE['lift_m']
             or row['bilateral_fraction']<SCORE['min_bilateral']
             or row['final_error_m']>SCORE['target_m'] or row['stable_s']<SCORE['rest_s']
             or row['joint_violation_rad']>.01):
            raise ValueError(f'invalid success at {i}')
    expected=summarize(rows,info['seed'],attempts,info['mode']=='open_control')
    for key,value in expected.items():
        if key!='source' and info[key]!=value:
            raise ValueError('mismatch in '+key)
    return info['overall']

if __name__=='__main__':
    p=argparse.ArgumentParser()
    p.add_argument('folder')
    p.add_argument('--attempts',type=int,default=1000)
    args=p.parse_args()
    print(audit(args.folder,args.attempts))
