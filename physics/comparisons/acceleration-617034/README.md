# Dual xArm 6 speed and contact comparison

Seed 617034, 500 simultaneous two-object scenes. Each row covers 1,165,000 world steps and 1,000 attempted placements. The open-jaw controls use the same cases. All times below are single local seven-worker CPU runs. The L4 measurement is pending.

| Implementation | Grasp wall time | World steps/s | Sustained lifts | Placements | Open-jaw placements |
|---|---:|---:|---:|---:|---:|
| Original published reference | 28.411 s | 41,005 | 912 | 678 | 0 |
| Same-session reference | 22.988 s | 50,679 | 912 | 678 | 0 |
| MuJoCo 3.3.7 compiled trace | 12.937 s | 90,049 | 912 | 678 | 0 |
| MuJoCo Warp 3.13.0 on CPU | 224.312 s | 5,194 | 903 | 758 | 0 |

**The compiled trace passed.** It was 1.78x faster than the same-session reference and 2.20x the archived rate. Both reference reruns and both trace ledgers matched the [published baseline and control](../617034/) byte for byte. Their SHA-256 values are included in [measurements.json](measurements.json). The input cases, time step and control law were held fixed. Times include setup, trace compilation for the first native run, simulation, scoring and ledger creation. Runtime depends on CPU load and compilation caches.

**Warp failed the regression check.** Its 105 additional placements hid 25 previous successes that failed, including 19 fruit cases. It dropped 10 previously sustained lifts, gained one, and recorded two new premature releases. The open control recorded 32 collisions compared with 18 originally. Neither open control placed an object. The float32 solver uses a 1e-6 tolerance and a newer collision implementation. The exact cause of each difference remains unknown. No GPU speed or controller improvement can be inferred here.

* [Native comparison](native-parity.json)
* [Warp changes by scene, arm and object](warp-parity.json)
* [Warp CPU trial ledger](warp-baseline.jsonl) and [open control](warp-open.jsonl)
* [Reproduction and Colab instructions](https://github.com/rickyegl/Fri2-Research/blob/c8b316477a37f02a8044036254e3d0f84bcfb133/docs/warp.md)
* [CI run](https://github.com/rickyegl/Fri2-Research/actions/runs/48952579731)

The timing runs used the development workspace before commit. The published code adds an explicit Warp solver configuration check and records its effective tolerance. The native trace is an opt-in optimization. The original simulator remains the default.

## Independent verification

The [GitHub two-worker run](../../history/48952579731-1/) on the published code produced 23,445 steps/s with the Python reference and 50,768 with the compiled trace. Both ledgers matched byte for byte. Both recorded 677 placements and 912 lifts on seed 617034. The one-placement difference from the local host also appears in the original [cross-host comparison](../617034/).

On [seed 617035](independent-617035.json), seven local workers ran the same 500 new scenes through each path. The reference did 50,831 steps/s and the compiled trace did 123,098 steps/s. Both delivered 680 verified placements, 902 sustained lifts and 224 successful pairs. The open controls produced four sustained lifts through incidental contact and zero verified placements. Both 1,000-row ledgers matched byte for byte between implementations. Each rate is a single observation. Differences in timing between seeds include host load and scene complexity.

For this secondary check we called sim.trial.episode and warpbench.native.episode_fast in separate process pools on indices 0 through 499, with seed 617035 and the open flag set first to false, then to true. Each timed pass included creation of its worker pool and JSONL output. Native times also include trace compilation. We compared complete sorted-key rows in scene and arm order.
