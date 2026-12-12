# Fri2 benchmark results

**Synthetic fixtures only.** Course times come from a scripted clock. CPU latency is measured on the runner. No Xavier, physical robot or trained model was used.

Source [df69fc00d1](https://github.com/rickyegl/Fri2-Research/commit/df69fc00d16cc86d3b0eb267a7a5e1c004be544d) · 2026-12-12T11:50:16+00:00 · [JSON history](history)

## Seven-minute course

| Active arms per action | Planned seconds | Verified transfers | Transfers/min | Clean transfers/min | Outcome |
|---|---:|---:|---:|---:|---|
| 1 | 487.0 | 12/12 | 1.710 | 0.000 | deadline exceeded |
| 2 | 421.0 | 12/12 | 1.710 | 0.000 | deadline exceeded |

The single-arm limit allows either hand on the same rig. A timeout or failed attempt makes the clean rate zero. The runner checks the deadline between actions.

## CPU latency

| Operation | Samples | Median (ms) | p95 (ms) |
|---|---:|---:|---:|
| propose | 100 | 0.4228 | 0.4549 |
| replay | 100 | 1.7642 | 1.9039 |
| plan_single | 100 | 3.8272 | 4.7805 |
| plan_paired | 100 | 4.2079 | 5.0877 |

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
