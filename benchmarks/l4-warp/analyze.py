"""Build sanitized L4 Warp benchmark outputs from an extracted results archive."""
import csv, json, statistics as st, sys
from collections import Counter, defaultdict
from pathlib import Path
R, REF, OUT = Path(sys.argv[1]), Path(sys.argv[2]), Path(sys.argv[3])
OUT.mkdir(parents=True, exist_ok=True)
def jl(p): return [json.loads(l) for l in Path(p).read_text().splitlines()]
key = lambda r: (r['scene'], r['arm'])
ref = {key(r): r for r in jl(REF/'617034_local.jsonl')}
refo = {key(r): r for r in jl(REF/'617034_open.jsonl')}
cpu = {key(r): r for r in jl(REF/'acceleration-617034_warp-baseline.jsonl')}
gpu = {key(r): r for r in jl(R/'paired/baseline/trials.jsonl')}
gpuo = {key(r): r for r in jl(R/'paired/open/trials.jsonl')}
assert len(ref) == len(gpu) == len(cpu) == len(refo) == len(gpuo) == 1000
S = json.loads((R/'paired/baseline/summary.json').read_text())
SO = json.loads((R/'paired/open/summary.json').read_text())
C = json.loads((R/'paired/comparison.json').read_text())
K = ['success','sustained_lift','premature_release','early_touch']
def flag(r, k): return bool(r[k]) if k != 'collision' else bool(r['collision'])
attempts = []
for k in sorted(ref):
    a, b, c = ref[k], gpu[k], cpu[k]
    row = dict(scene=k[0], arm=k[1], object=a['name'], kind=a['kind'],
               reference_outcome=a['outcome'], l4_outcome=b['outcome'], cpu_warp_outcome=c['outcome'])
    for f in ('success','sustained_lift','collision','premature_release','early_touch'):
        row['reference_'+f], row['l4_'+f] = flag(a,f), flag(b,f)
    for f in ('final_error_m','min_carry_rise_m','bilateral_fraction','stable_s','peak_rise_m','min_gap_m'):
        row['delta_'+f] = None if a[f] is None or b[f] is None else round(b[f]-a[f], 6)
    row['changed'] = any(row['reference_'+f] != row['l4_'+f] for f in ('success','sustained_lift','collision','premature_release','early_touch')) or a['outcome'] != b['outcome']
    attempts.append(row)
def ids(pred): return [[r['scene'], r['arm'], r['object']] for r in attempts if pred(r)]
lost_s = ids(lambda r: r['reference_success'] and not r['l4_success'])
gain_s = ids(lambda r: not r['reference_success'] and r['l4_success'])
cpu_lost = {(k[0],k[1]) for k in ref if ref[k]['success'] and not cpu[k]['success']}
cpu_gain = {(k[0],k[1]) for k in ref if not ref[k]['success'] and cpu[k]['success']}
l4_lost = {(s,a) for s,a,_ in lost_s}; l4_gain = {(s,a) for s,a,_ in gain_s}
gain_from = Counter(ref[(s,a)]['outcome'] for s,a in l4_gain)
lost_to = Counter(gpu[(s,a)]['outcome'] for s,a in l4_lost)
num = {}
for f in ('final_error_m','min_carry_rise_m','bilateral_fraction','stable_s','peak_rise_m'):
    both = [abs(r['delta_'+f]) for r in attempts if r['delta_'+f] is not None and r['reference_success'] and r['l4_success']]
    num[f] = dict(n=len(both), median_abs=st.median(both), p95_abs=sorted(both)[int(.95*len(both))-1], max_abs=max(both))
objs = defaultdict(lambda: Counter())
for r in attempts:
    o = objs[r['object']]; o['attempts'] += 1
    for p in ('reference','l4'):
        o[p+'_placements'] += r[p+'_success']; o[p+'_lifts'] += r[p+'_sustained_lift']; o[p+'_collisions'] += r[p+'_collision']
    o['cpu_warp_placements'] += cpu[(r['scene'],r['arm'])]['success']
    o['lost_placements'] += r['reference_success'] and not r['l4_success']
    o['gained_placements'] += r['l4_success'] and not r['reference_success']
    o['outcome_agreement'] += r['reference_outcome'] == r['l4_outcome']
per_object = {k: dict(v, outcome_accuracy=round(v['outcome_agreement']/v['attempts'],3)) for k,v in sorted(objs.items())}
open_place = sum(r['success'] for r in gpuo.values())
unstable = sum(r['outcome']=='unstable_simulation' for r in list(gpu.values())+list(gpuo.values()))
# Resources
res = defaultdict(lambda: dict(util=[], vram=[], host=[]))
with open(R/'resources.csv') as f:
    for row in csv.DictReader(f):
        try:
            res[row['step']]['util'].append(float(row['gpu_util_pct'])); res[row['step']]['vram'].append(float(row['vram_used_mib'])); res[row['step']]['host'].append(float(row['host_available_mib']))
        except ValueError: pass
resources = {s: dict(samples=len(v['util']), median_gpu_util_pct=st.median(v['util']), max_gpu_util_pct=max(v['util']),
                     peak_vram_mib=max(v['vram']), min_host_available_mib=min(v['host'])) for s,v in res.items() if v['util']}
sweeps = []
for n in (256,512,1024,2048,4096,8192,16384):
    p = R/f'sweep-{n}.json'
    if not p.exists(): sweeps.append(dict(worlds=n, status='missing')); continue
    d = json.loads(p.read_text()); steps = n*d['steps_per_world']
    rr = resources.get(f'sweep-{n}', {})
    sweeps.append(dict(worlds=n, status='ok', median_rollout_s=st.median(d['measured_seconds']), rollouts_s=d['measured_seconds'],
        steady_state_sps=d['median_replay_sps'], warmup_rollout_s=d['warmup_seconds'],
        setup_and_compile_s=d['setup_with_warmup_seconds']-d['warmup_seconds'],
        first_rollout_end_to_end_sps=steps/d['setup_with_warmup_seconds'],
        replica_results=d['results'][0], all_repeats_identical=all(x==d['results'][0] for x in d['results']),
        peak_vram_mib=rr.get('peak_vram_mib'), median_gpu_util_pct=rr.get('median_gpu_util_pct'),
        min_host_available_mib=rr.get('min_host_available_mib')))
best = max((s for s in sweeps if s['status']=='ok'), key=lambda s: s['steady_state_sps'])
grasp = dict(
    reference=C['reference'], reference_both_success=C['reference_both_success'],
    l4_baseline=S['overall'], l4_both_success=S['both_success'], l4_open_control=SO['overall'],
    l4_open_control_placements=open_place, reference_open_control=json.loads((REF/'617034_local.json').read_text()).get('open_overall'),
    lost_placements=lost_s, gained_placements=gain_s,
    gained_placements_reference_outcome=dict(gain_from), lost_placements_l4_outcome=dict(lost_to),
    lost_sustained_lifts=C['changes']['baseline_sustained_lift_lost'], gained_sustained_lifts=C['changes']['baseline_sustained_lift_added'],
    new_collisions_baseline=C['changes']['baseline_collision_added'], removed_collisions_baseline_count=len(C['changes']['baseline_collision_lost']),
    new_collisions_open_control=C['changes']['open_control_collision_added'], removed_collisions_open_control=C['changes']['open_control_collision_lost'],
    premature_releases_added=C['changes']['baseline_premature_release_added'], early_touches_added=C['changes']['baseline_early_touch_added'],
    open_control_sustained_lift_added=C['changes']['open_control_sustained_lift_added'],
    unstable_simulation_outcomes=unstable, blockers=C['blockers'], contact_parity_pass=C['contact_parity_pass'],
    numerical_differences_on_attempts_successful_in_both=num,
    cpu_warp_diagnostic=dict(lost_placements=len(cpu_lost), gained_placements=len(cpu_gain),
        lost_on_both_cpu_and_l4=len(cpu_lost & l4_lost), lost_only_on_l4=len(l4_lost-cpu_lost), lost_only_on_cpu=len(cpu_lost-l4_lost),
        gained_on_both=len(cpu_gain & l4_gain),
        outcome_agreement_l4_vs_cpu_warp=sum(gpu[k]['outcome']==cpu[k]['outcome'] for k in ref)))
speed = dict(paired_end_to_end_sps=dict(baseline=S['end_to_end_sps'], open_control=SO['end_to_end_sps']),
             paired_wall_seconds=dict(baseline=S['wall_seconds'], open_control=SO['wall_seconds']),
             paired_replay_sps=dict(baseline=S['replay_sps'], open_control=SO['replay_sps']), paired_batches=S['batches'],
             sweep=sweeps, fastest_steady_state=dict(worlds=best['worlds'], sps=best['steady_state_sps']),
             targets=dict(reference_sps=C['reference_sps'], native_trace_sps=90049, tenfold_sps=410052.4, stretch_sps=1_000_000))
meta = dict(tested_commit=S['source'], simulation_and_warpbench_identical_to='c8b316477a37f02a8044036254e3d0f84bcfb133',
            device=S['device'], device_name=S['device_name'], engine=S['engine'], versions=S['versions'],
            solver_tolerance=S['solver_tolerance'], solver_iteration_limit=S['solver_iteration_limit'], dt=S['dt'],
            seed=S['seed'], sim_sha256=S['sim_sha256'], thresholds=S['thresholds'],
            trials_sha256=dict(baseline=S['trials_sha256'], open_control=SO['trials_sha256']))
(OUT/'measurements.json').write_text(json.dumps(dict(meta=meta, speed=speed, resources=resources), indent=2)+'\n')
(OUT/'regression.json').write_text(json.dumps(grasp, indent=2)+'\n')
(OUT/'per_object.json').write_text(json.dumps(per_object, indent=2)+'\n')
with open(OUT/'attempts.csv','w',newline='') as f:
    w = csv.DictWriter(f, fieldnames=list(attempts[0])); w.writeheader(); w.writerows(attempts)
print(json.dumps(dict(best=best['worlds'], sps=best['steady_state_sps'], lost=len(lost_s), gained=len(gain_s), gain_from=dict(gain_from), lost_to=dict(lost_to), cpu=grasp['cpu_warp_diagnostic'], num=num, unstable=unstable, open_place=open_place), indent=1))
for s in sweeps: print(s['worlds'], round(s['steady_state_sps']), round(s['median_rollout_s'],3), round(s['warmup_rollout_s'],2), round(s['setup_and_compile_s'],1), round(s['first_rollout_end_to_end_sps']), s['peak_vram_mib'], s['median_gpu_util_pct'], s['min_host_available_mib'], s['replica_results'])
print({k:v for k,v in resources.items() if k in ('paired','grip_tests')})
