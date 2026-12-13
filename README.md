# Fri2 benchmark results

**Synthetic fixtures only.** Course times come from a scripted clock. CPU latency is measured on the runner. No Xavier, physical robot or trained model was used.

Source [64a20550af](https://github.com/rickyegl/Fri2-Research/commit/64a20550afe66a8169dee56dc29bfb3b8cbac780) · 2026-12-13T03:00:16+00:00 · [JSON history](history)

## Seven-minute course

| Active arms per action | Planned seconds | Verified transfers | Transfers/min | Clean transfers/min | Outcome |
|---|---:|---:|---:|---:|---|
| 1 | 487.0 | 12/12 | 1.710 | 0.000 | deadline exceeded |
| 2 | 421.0 | 12/12 | 1.710 | 0.000 | deadline exceeded |

The single-arm limit allows either hand on the same rig. A timeout or failed attempt makes the clean rate zero. The runner checks the deadline between actions.

## CPU latency

| Operation | Samples | Median (ms) | p95 (ms) |
|---|---:|---:|---:|
| propose | 100 | 0.6279 | 0.6802 |
| replay | 100 | 2.5776 | 2.6963 |
| plan_single | 100 | 4.8318 | 6.5770 |
| plan_paired | 100 | 5.3165 | 6.4089 |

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
