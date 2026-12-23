# Fri2 benchmark results

**Synthetic fixtures only.** Course times come from a scripted clock. CPU latency is measured on the runner. No Xavier, physical robot or trained model was used.

Source [7641a56888](https://github.com/rickyegl/Fri2-Research/commit/7641a5688814a0b78565283c1d3346de7d7a6f9d) · 2026-12-23T07:48:29+00:00 · [JSON history](history)

## Seven-minute course

| Active arms per action | Planned seconds | Verified transfers | First-attempt transfers/min | Transfers/min | Clean transfers/min | Outcome |
|---|---:|---:|---:|---:|---:|---|
| 1 | 487.0 | 12/12 | 1.710 | 1.710 | 0.000 | deadline exceeded |
| 2 | 421.0 | 12/12 | 1.710 | 1.710 | 0.000 | deadline exceeded |

The single-arm limit allows either hand on the same rig. The first-attempt rate credits each verified transfer once and excludes recovered misses. A timeout or failed attempt makes the clean rate zero. The runner checks the deadline between actions.

## CPU latency

| Operation | Samples | Median (ms) | p95 (ms) |
|---|---:|---:|---:|
| propose | 100 | 0.3826 | 0.4219 |
| replay | 100 | 1.6878 | 2.9542 |
| plan_single | 100 | 3.6451 | 4.6090 |
| plan_paired | 100 | 3.9823 | 4.8131 |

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
