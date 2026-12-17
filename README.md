# Fri2 benchmark results

**Synthetic fixtures only.** Course times come from a scripted clock. CPU latency is measured on the runner. No Xavier, physical robot or trained model was used.

Source [d9f9c04def](https://github.com/rickyegl/Fri2-Research/commit/d9f9c04defb36aeb441d9972f4997d7dc9e0270f) · 2026-12-17T07:44:17+00:00 · [JSON history](history)

## Seven-minute course

| Active arms per action | Planned seconds | Verified transfers | First-attempt transfers/min | Transfers/min | Clean transfers/min | Outcome |
|---|---:|---:|---:|---:|---:|---|
| 1 | 487.0 | 12/12 | 1.710 | 1.710 | 0.000 | deadline exceeded |
| 2 | 421.0 | 12/12 | 1.710 | 1.710 | 0.000 | deadline exceeded |

The single-arm limit allows either hand on the same rig. The first-attempt rate credits each verified transfer once and excludes recovered misses. A timeout or failed attempt makes the clean rate zero. The runner checks the deadline between actions.

## CPU latency

| Operation | Samples | Median (ms) | p95 (ms) |
|---|---:|---:|---:|
| propose | 100 | 0.6137 | 0.6541 |
| replay | 100 | 2.5476 | 2.6714 |
| plan_single | 100 | 5.2025 | 7.0044 |
| plan_paired | 100 | 5.7126 | 6.9647 |

Repeated timings exclude five warmups. Shared runner speeds vary. Proposal timing starts with a point cloud. Replay includes scripted sensor and actuator responses.

## Controller replay

| Injected fault | Outcome | Last stage |
|---|---|---|
| none | Verified | retreat |
| stale | stale or future observation | Before motion |
| moved | target moved | approach |
| blocked | no feasible complete path | Before motion |
| slip | unstable grasp | probe |
| wrong | unverified destination | retreat |

[MuJoCo paired contact results](physics/README.md)
