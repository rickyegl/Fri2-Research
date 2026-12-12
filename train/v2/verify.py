"""Standard-library checks for the private Colab handoff."""
from hashlib import sha256
import io
import json
from pathlib import Path
import sys
import zipfile


def require(ok, why):
    if not ok:
        raise ValueError(why)


def checkpoint(source):
    with zipfile.ZipFile(source) as z:
        keys = {'metadata.npy','base.npy','opt_pi_step.npy','opt_vf_step.npy'}
        keys.update(f'{opt}{head}{part}{i}.npy' for i in range(3) for part in 'wb'
                    for head in ['pi','vf'] for opt in ['','opt_m','opt_v'])
        require(set(z.namelist())==keys and len(z.namelist())==len(keys),'wrong checkpoint format')
        require(z.testzip() is None,'corrupted arrays')


def input_file(path):
    p = Path(path)
    require(p.is_file() and not p.is_symlink() and p.stat().st_size<=16000000,'invalid model path')
    if p.suffix=='.npz':
        checkpoint(p)
    else:
        policy = json.loads(p.read_text())
        require(policy.get('schema')==1 and len(policy.get('table',[]))==60,'wrong v1 policy')


def results(path,sha,updates,stage):
    with zipfile.ZipFile(path) as z:
        def read(name):
            return json.loads(z.read(name+'.json'))
        s = read('status')
        require(s['complete'],s.get('error','incomplete job'))
        require((s['source'],s['updates'],s['stage'])==(sha,int(updates),stage),'wrong job')
        for name,expected in s['sha256'].items():
            require(sha256(z.read(name)).hexdigest()==expected,'checksum failure '+name)
        checkpoint(io.BytesIO(z.read('training/checkpoint.npz')))
        progress = read('training/progress')['updates']
        require(len(progress)==int(updates) and progress[-1]['world_steps']==int(updates)*60*2330,
                'incomplete training')
        print('World steps',progress[-1]['world_steps'])
        if stage=='train':
            return
        c = read('evaluation/comparison')
        require(c['policy_sha256']==sha256(z.read('evaluation/policy.npz')).hexdigest(),'wrong actor')
        records = {}
        for name in ['base','closed','feedback_only','open_control']:
            summary = read('evaluation/'+name)
            raw = z.read('evaluation/'+name+'.jsonl')
            rows = [json.loads(line) for line in raw.splitlines()]
            require(summary['source']==sha and sha256(raw).hexdigest()==summary['trials_sha256']
                    and len(rows)==1000 and sum(r['success'] for r in rows)==summary['overall']['successes'],
                    'wrong ledger '+name)
            for i,r in enumerate(rows):
                require((r['seed'],r['scene'],r['arm'])==(960002,i//2,'LR'[i%2]),'wrong trial')
                if r['success']:
                    require(r['sustained_lift'] and not r['premature_release'] and not r['collision']
                            and r['stable_s']>=.25 and r['min_carry_rise_m']>=.09
                            and r['bilateral_fraction']>=.9 and r['final_error_m']<=.035,'invalid success')
            records[name] = rows
        for case in zip(*records.values()):
            require(all(r[k]==case[0][k] for r in case for k in
                        ('name','xy','size','mu','kg','goal','yaw','error','yaw_error')),'unmatched case')
        pairs = list(zip(records['base'],records['closed']))
        print('Base, v2, feedback only',c['reference'],c['policy'],c['feedback_only'])
        require(c['improvement_without_regression'] and not any(r['success'] for r in records['open_control'])
                and any(b['success'] and not a['success'] for a,b in pairs)
                and not any((a['success'] and not b['success']) or
                            (a['sustained_lift'] and not b['sustained_lift']) or
                            (b['collision'] and not a['collision']) or
                            (b['premature_release'] and not a['premature_release']) or
                            (b['early_touch'] and not a['early_touch']) or b['joint_violation_rad']>.01
                            for a,b in pairs),'No qualified gain. Preserve the ZIP and use the prior policy.')


if __name__=='__main__':
    if sys.argv[1]=='input':
        input_file(sys.argv[2])
    else:
        results(*sys.argv[2:])
