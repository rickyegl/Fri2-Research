"""Verify downloaded training artifacts and fail closed on adverse paired outcomes."""
from hashlib import sha256
import json
import sys
import zipfile


def require(ok, message):
    if not ok:
        raise ValueError(message)


def verify(path, sha, updates, test_seed=617038, validation_attempts=3600):
    with zipfile.ZipFile(path) as z:
        def data(name):
            return json.loads(z.read(name+'.json'))
        status = data('status')
        require(status.get('complete'),status.get('error','incomplete run'))
        require(status['source']==sha and status['updates']==updates,'wrong job')
        ck = data('training/checkpoint')
        policy = data('evaluation/policy')
        report = data('evaluation/comparison')
        require(ck['source']==sha and len(ck['history'])==updates and
                ck['config']['fingerprint']==policy['fingerprint'],'unexpected checkpoint')
        require(sha256(z.read('training/checkpoint.json')).hexdigest()==policy['checkpoint_sha256']
                and sha256(z.read('evaluation/policy.json')).hexdigest()==report['policy_sha256'],
                'policy checksum mismatch')
        groups = {}
        for label in ('validation_original','validation_ppo','validation_guarded',
                      'original','policy_result','open_control'):
            validation = label.startswith('validation')
            seed = 820000 if validation else test_seed
            count = validation_attempts if validation else 1000
            info = data('evaluation/'+label)
            raw = z.read('evaluation/'+label+'.jsonl')
            rows = [json.loads(line) for line in raw.splitlines()]
            require(info['trials_sha256']==sha256(raw).hexdigest() and info['source']==sha
                    and info['seed']==seed and len(rows)==info['overall']['attempts']==count
                    and sum(r['success'] for r in rows)==info['overall']['successes'],label)
            for i,r in enumerate(rows):
                require((r['seed'],r['scene'],r['arm'])==(seed,i//2,'LR'[i%2]),'wrong ordering')
                if r['success']:
                    require(r['sustained_lift'] and r['stable_s']>=.25 and not r['collision']
                            and not r['premature_release'] and r['final_error_m']<=.035 and
                            r['bilateral_fraction']>=.9 and r['min_carry_rise_m']>=.09,'invalid success')
            groups[label] = rows
        old,new = groups['original'],groups['policy_result']
        for x,y,c in zip(old,new,groups['open_control']):
            require(all(x[k]==y[k]==c[k] for k in
                        ('name','kg','mu','size','xy','yaw','goal','error','yaw_error')),'changed inputs')
            idx = 2*policy['objects'].index(y['name'])+policy['arms'].index(y['arm'])
            require(y['action']==c['action']==policy['actions'][policy['table'][idx]] and
                    x['action']=='original','actions do not match policy')
        gains = sum(y['success'] and not x['success'] for x,y in zip(old,new))
        losses = sum(x['success'] and not y['success'] for x,y in zip(old,new))
        require(gains==report['gained'] and losses==report['lost'],'incorrect comparison')
        safe = not any(x['sustained_lift'] and not y['sustained_lift'] or
                       y['collision'] and not x['collision'] or
                       y['premature_release'] and not x['premature_release'] or
                       y['early_touch'] and not x['early_touch'] or
                       y['joint_violation_rad']>.01 or y['outcome']=='unstable_simulation'
                       for x,y in zip(old,new))
        print('Matched evaluation',report['reference'],report['policy'],'gains',gains,'losses',losses)
        return bool(safe and not losses and report['no_regression'] and
                    not any(r['success'] for r in groups['open_control']))


if __name__=='__main__':
    if not verify(sys.argv[1],sys.argv[2],int(sys.argv[3])):
        raise SystemExit('Regression detected. Preserve the archive and keep the original controller.')
