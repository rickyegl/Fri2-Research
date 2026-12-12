"""Validate the L4 archive offline with Python's standard library."""
from hashlib import sha256
import json
import math
import sys
import zipfile


def verify(filename, sha):
    with zipfile.ZipFile(filename) as z:
        def data(name):
            return json.loads(z.read(name+'.json'))
        failures = data('failures')
        if failures:
            print('Incomplete run. Inspect archived logs', failures)
        for name, mode in [('baseline','baseline'),('open','open_control')]:
            path = 'paired/'+name+'/'
            if path+'summary.json' not in z.namelist():
                raise SystemExit('Incomplete evaluation. See downloaded diagnostics.')
            info = data(path+'summary')
            ledger = z.read(path+'trials.jsonl')
            if (info['source'] != sha or info['seed'] != 617034 or info['mode'] != mode
                    or info['device'] != 'cuda:0' or 'L4' not in info['device_name']
                    or info['engine'] != 'MuJoCo Warp' or info['world_steps'] != 1165000
                    or info['overall']['attempts'] != 1000 or len(ledger.splitlines()) != 1000
                    or sha256(ledger).hexdigest() != info['trials_sha256']):
                raise SystemExit('Incorrect run or ledger for '+mode)
            print(mode, info['overall'], 'end-to-end SPS', info['end_to_end_sps'])
        if 'paired/comparison.json' not in z.namelist():
            raise SystemExit('Missing comparison. See downloaded diagnostics.')
        result = data('paired/comparison')
        print('Parity blockers', result['blockers'], '10x achieved', result['tenfold'])
        for size in [256,512,1024,2048,4096,8192,16384]:
            label = 'sweep-'+str(size)
            if label+'.json' not in z.namelist():
                failures.append(label)
                continue
            r = data(label)
            times = sorted(r['measured_seconds'])
            if not (r['source']==sha and r['device']=='cuda:0' and 'L4' in r['gpu']
                    and r['worlds']==size and r['steps_per_world']==2330 and len(times)==3
                    and all(0<t<math.inf for t in times)
                    and math.isclose(r['median_replay_sps'],size*2330/times[1])):
                raise SystemExit('Invalid speed run '+label)
            print('Replica sweep',size,round(r['median_replay_sps']),'steps/s')
        if failures or not result['no_regression']:
            raise SystemExit('Do not promote this backend. Keep the archive for diagnosis.')


if __name__ == '__main__':
    verify(*sys.argv[1:])
