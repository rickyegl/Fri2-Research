# MuJoCo Warp on an NVIDIA L4: speed and grasp parity, seed 617034

**Result: physics parity failed, so this run can't be promoted.** The L4 lost 20 of the reference's 678 placements and 10 of its 912 sustained lifts, and the open-gripper control gained 20 collisions. The same attempts fail on the earlier Warp CPU diagnostic, so the regressions come from the Warp model, not from the GPU.

The diagnostic speed sweep peaked at **970,647 steady-state steps/s with 4,096 worlds**. That is 23.7x the 41,005 steps/s CPU reference, but it was measured on duplicated can/box worlds and doesn't count as a grasp evaluation. The verified 1,000-attempt evaluation ran at 3,079 end-to-end steps/s, because each of its 36 geometry batches compiles its own kernels.

## Summary

| # | Measure | Value |
|---|---|---|
| 1 | Fastest steady-state steps/s (diagnostic sweep) | 970,647 |
| 1 | Verified end-to-end steps/s (1,000 grasps) | 3,079 (open control 21,620) |
| 2 | Best batch size | 4,096 worlds |
| 3 | Speedup vs 41,005 steps/s | 23.67x sweep; 0.075x verified end-to-end |
| 4 | Speedup vs 90,049 steps/s | 10.78x sweep; 0.034x verified end-to-end |
| 5 | Successful placements | 764 (reference 678) |
| 6 | Sustained lifts | 904 (reference 912) |
| 7 | Grip regressions | 27 baseline attempts: 20 lost placements, 10 lost lifts (5 overlap), 1 new premature release, 1 new early touch. Open control: 20 new collisions, 1 new sustained lift |
| 8 | Peak GPU memory | 11,214 MiB (16,384 worlds); 2,958 MiB at 4,096; 366 MiB in the paired run |
| 9 | 10x target (410,052 steps/s) | Not in a verified run. The sweep passes it from 512 worlds up |
| 10 | 1M target | No |
| 11 | Physics parity | Failed (8 blockers) |

## Speed sweep

Each size ran one warm-up rollout and three measured rollouts of the repeated can/box world. Every repeat returned identical results with 0 collisions and 0 drops. "First rollout end-to-end" counts setup, kernel compile and the warm-up rollout.

| Worlds | Steady-state steps/s | Median rollout (s) | Warm-up rollout (s) | Setup + compile (s) | First rollout end-to-end steps/s | Peak VRAM (MiB) | Median GPU util (1 Hz) |
|---:|---:|---:|---:|---:|---:|---:|---:|
| 256 | 273,541 | 2.181 | 2.18 | 27.4 | 20,195 | 430 | 0% |
| 512 | 465,074 | 2.565 | 2.55 | 56.9 | 20,081 | 622 | 0% |
| 1,024 | 704,699 | 3.386 | 3.38 | 29.1 | 73,554 | 942 | 0% |
| 2,048 | 915,317 | 5.213 | 5.21 | 29.5 | 137,395 | 1,614 | 0% |
| 4,096 | **970,647** | 9.832 | 9.76 | 66.7 | 124,870 | 2,958 | 0% |
| 8,192 | 887,782 | 21.500 | 21.27 | 32.5 | 354,911 | 5,742 | 100% |
| 16,384 | 852,586 | 44.775 | 44.22 | 67.8 | 340,905 | 11,214 | 100% |

GPU utilisation was sampled with nvidia-smi once a second over each whole step, setup included. Below 8,192 worlds most samples land in CPU-side setup and compile, so the median reads 0%; treat it as a rough signal only. Host memory never fell below 51.7 GB free.

Numerical health: no attempt in either paired arm ended as `unstable_simulation`, and no log mentions NaN, instability or contact or constraint buffer overflow.

## Grasp parity against the reference ledger

Both arms ran all 1,000 attempts from seed 617034 at dt 0.002 s with unchanged thresholds. Warp runs in float32 with solver tolerance 1e-6 and 40 iterations; the reference used 1e-9.

| Measure | Reference | L4 Warp |
|---|---:|---:|
| Successful placements | 678 | 764 |
| Sustained lifts | 912 | 904 |
| Dual-arm scenes, both placed | 228 | 295 |
| Collision flags | 49 | 3 |
| Open-gripper placements | 0 | 0 |
| Open-gripper sustained lifts | 1 | 2 |
| Open-gripper collisions | 18 | 32 |

Outcomes, baseline arm: success 764, outside_target 94, no_lift 85, unstable_placement 45, lost_grip 9, collision 3.

**Lost placements (20):** 0L mangostane, 28L apple, 44R apple, 52R pringles, 92L peach, 105R peach, 133L peach, 184R grey_shirt, 199R sponge, 205L peach, 267L apple, 338R white_shirt, 377L peach, 389L mangostane, 396R apple, 404R peach, 413L mangostane, 428R peach, 432R apple, 474R grey_shirt. On the L4, 15 of these became unstable placements and 5 became no-lift.

**Lost sustained lifts (10):** 50R plate, 52R pringles, 184R grey_shirt, 199R sponge, 211R plate, 248L plate, 338R white_shirt, 368L plate, 433R plate, 474R grey_shirt.

**New premature release:** 87L plate. **New early touch:** 474L lemon.

**Open control:** 20 new collisions (19 bell peppers and 268L lemon), 6 collisions gone, and one new sustained lift (82R instant_noodles). No open-gripper attempt placed anything, so there are no open-control false-positive placements.

**Gained placements (106), to review before any are trusted:** 46 were collisions in the reference and 59 were unstable placements; 1 was no-lift. The gains are mostly whole object classes changing at once: bowl +32 (0 before), red_bull +29, pringles +21, cup +10, instant_noodles +6, soju +4. The 46 reference collisions that are now clean placements could be missed contacts rather than better grasps, so they should be treated as possible false-positive placements until the native engine confirms them.

### Same as the Warp CPU diagnostic

| | CPU Warp diagnostic | L4 Warp |
|---|---:|---:|
| Placements | 758 | 764 |
| Lost reference placements | 25 | 20 |
| Gained placements | 105 | 106 |

All 20 placements lost on the L4 are also lost on the CPU diagnostic, and 105 of the 106 gains are shared. Outcomes agree on 988 of 1,000 attempts. The loss reproduces on the GPU and is slightly smaller.

### Numerical differences

On the 658 attempts that placed in both runs, absolute differences from the reference:

| Field | Median | 95th percentile | Max |
|---|---:|---:|---:|
| final_error_m | 0.00011 | 0.00296 | 0.00637 |
| min_carry_rise_m | 0.00005 | 0.02134 | 0.04598 |
| peak_rise_m | 0.00005 | 0.01278 | 0.02968 |
| bilateral_fraction | 0 | 0 | 0.00408 |
| stable_s | 0 | 0 | 0.21 |

Per-object results are in `per_object.json` and the table below; every attempt with its reference, L4 and CPU-Warp outcomes and field differences is in `attempts.csv`.

| Object | Ref placed | L4 placed | CPU Warp placed | Lost | Gained | Ref lifts | L4 lifts | Ref coll | L4 coll | Outcome match |
|---|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|
| apple | 23 | 18 | 17 | 5 | 0 | 34 | 34 | 0 | 0 | 82.4% |
| black_shirt | 26 | 26 | 26 | 0 | 0 | 27 | 27 | 0 | 0 | 100.0% |
| blue_shirt | 20 | 20 | 20 | 0 | 0 | 21 | 21 | 0 | 0 | 100.0% |
| bowl | 0 | 32 | 32 | 0 | 32 | 32 | 32 | 0 | 0 | 0.0% |
| coke | 31 | 32 | 31 | 0 | 1 | 32 | 32 | 0 | 0 | 96.9% |
| cornflakes | 34 | 34 | 34 | 0 | 0 | 34 | 34 | 0 | 0 | 100.0% |
| cup | 23 | 33 | 33 | 0 | 10 | 33 | 33 | 0 | 0 | 69.7% |
| dishwasher_tab | 34 | 34 | 34 | 0 | 0 | 34 | 34 | 0 | 0 | 100.0% |
| fork | 33 | 33 | 33 | 0 | 0 | 33 | 33 | 0 | 0 | 100.0% |
| grey_shirt | 26 | 24 | 24 | 2 | 0 | 26 | 24 | 0 | 0 | 94.1% |
| hand_towel | 31 | 31 | 31 | 0 | 0 | 31 | 31 | 0 | 0 | 100.0% |
| instant_noodles | 11 | 17 | 17 | 0 | 6 | 17 | 18 | 3 | 1 | 78.8% |
| knife | 34 | 34 | 34 | 0 | 0 | 34 | 34 | 0 | 0 | 100.0% |
| lemon | 0 | 1 | 0 | 0 | 1 | 34 | 34 | 0 | 0 | 82.4% |
| mangostane | 25 | 22 | 20 | 3 | 0 | 34 | 34 | 0 | 0 | 91.2% |
| milk | 32 | 32 | 32 | 0 | 0 | 32 | 32 | 0 | 0 | 100.0% |
| peach | 31 | 24 | 23 | 7 | 0 | 34 | 34 | 0 | 0 | 79.4% |
| pepsi | 33 | 34 | 34 | 0 | 1 | 34 | 34 | 0 | 0 | 97.1% |
| plate | 0 | 0 | 0 | 0 | 0 | 5 | 0 | 0 | 0 | 79.4% |
| pringles | 10 | 31 | 31 | 1 | 22 | 31 | 31 | 16 | 1 | 30.3% |
| red_bellpepper | 0 | 0 | 0 | 0 | 0 | 33 | 33 | 1 | 1 | 97.0% |
| red_bull | 4 | 33 | 33 | 0 | 29 | 33 | 33 | 29 | 0 | 12.1% |
| rubiks_cube | 34 | 34 | 34 | 0 | 0 | 34 | 34 | 0 | 0 | 100.0% |
| seaweed | 33 | 33 | 33 | 0 | 0 | 33 | 33 | 0 | 0 | 100.0% |
| soju | 29 | 33 | 33 | 0 | 4 | 33 | 33 | 0 | 0 | 87.9% |
| sponge | 32 | 31 | 31 | 1 | 0 | 32 | 31 | 0 | 0 | 96.9% |
| spoon | 34 | 34 | 34 | 0 | 0 | 34 | 34 | 0 | 0 | 100.0% |
| toothpaste | 33 | 33 | 33 | 0 | 0 | 33 | 33 | 0 | 0 | 100.0% |
| white_shirt | 22 | 21 | 21 | 1 | 0 | 22 | 21 | 0 | 0 | 97.1% |
| yellow_bellpepper | 0 | 0 | 0 | 0 | 0 | 33 | 33 | 0 | 0 | 87.9% |

## Blockers from `raw/paired/comparison.json`

baseline_success_lost, baseline_sustained_lift_lost, baseline_premature_release_added, baseline_early_touch_added, open_control_sustained_lift_added, open_control_collision_added, open_control_early_touch_added, new_success_needs_review. The regression checks were run unchanged.

## Hardware and versions

- GPU: NVIDIA L4, 23,034 MiB, driver 580.82.07, CUDA 13.0 (Google Colab)
- Python 3.13.18 (Colab system interpreter)
- mujoco 3.13.0, mujoco-warp 3.13.0, warp-lang 1.20.1, numpy 2.3.5 (`warpbench/requirements.txt`)
- Device `cuda:0`; timestep 0.002 s; seed 617034; sim archive sha256 `ce58cd4d497a1ae492b3336998527dd82c48c3c3a0e4fb1498980aad7533918d`
- Trial ledger sha256: baseline `db56564760cabcbf6e9c18181d4c919176de2272eb96fc1452fe285cfc3f130e`, open `29aef8d04288c6a273a5cc978134be42bf05d98d4cd6d783511c675df3d0ff8d`

## Tested commit

`b45c9a7e0aa59069fedec674daec64e3460828ee`, which is main `c8b316477a37f02a8044036254e3d0f84bcfb133` plus two runner-only fixes from `infra/colab-venv-without-ensurepip`. `sim/` and `warpbench/` are byte-identical to main. The fixes:

1. Colab's Python 3.13 has no `ensurepip`, so `python -m venv` failed. The runner now falls back to `uv venv --seed`. `train/physics_remote.py` has the same `python -m venv` call and will fail the same way; it was not changed.
2. A Colab connection drop during the 16,384-world sweep lost all results. The runner now rewrites the results ZIP before and after every step, downloads it even when the remote command fails, and logs GPU and host memory once a second.

## Files

- `measurements.json`: run metadata, paired speeds, sweep table and per-step resource peaks
- `regression.json`: every gained and lost attempt, blockers, numerical differences and the CPU-diagnostic overlap
- `per_object.json`, `attempts.csv`: per-object and per-attempt results
- `raw/`: the runner's own summaries, trial ledgers, comparison and sweep JSON, unchanged
- `analyze.py`: builds the files above from a results ZIP and the reference ledgers

Raw logs were left out. The full diagnostic ZIP from the run is kept outside the repository.

## Reproduce

```bash
git switch benchmark/l4-dual-xarm6-warp   # or check out b45c9a7
bash train/warp.sh                        # needs a signed-in Colab CLI; writes artifacts/<session>.zip

mkdir -p /tmp/ref /tmp/run && unzip -q artifacts/<session>.zip -d /tmp/run
git fetch origin benchmarks
B=physics/comparisons
git show origin/benchmarks:$B/617034/local.jsonl > /tmp/ref/617034_local.jsonl
git show origin/benchmarks:$B/617034/open.jsonl > /tmp/ref/617034_open.jsonl
git show origin/benchmarks:$B/617034/local.json > /tmp/ref/617034_local.json
git show origin/benchmarks:$B/acceleration-617034/warp-baseline.jsonl > /tmp/ref/acceleration-617034_warp-baseline.jsonl
python3 -I benchmarks/l4-warp/analyze.py /tmp/run /tmp/ref /tmp/out
```
