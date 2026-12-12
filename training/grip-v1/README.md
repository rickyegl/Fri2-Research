# First native grasp training run

[Source and replay instructions](https://github.com/rickyegl/Fri2-Research/blob/7f89f87870964f81397300190f1af746159fb0ac/docs/grip.md) · [Update history](training.json) · [CI](https://github.com/rickyegl/Fri2-Research/actions/runs/48955180986)

**Research candidate only.** On the fresh 617037 comparison the frozen policy added 14 placements and lost none. The same policy passed both existing regression sets. No hardware, camera inference or L4 timing was tested. All three seeds used the same policy hash. The original controller remains the default.

| Evaluation | Seed | Original | Frozen | Added | Lost | Collisions before / after | Open-jaw placements |
|---|---|---:|---:|---:|---:|---:|---:|
| Fresh | [617037](617037.json) | 683 | 697 | 14 | 0 | 43 / 31 | 0 |
| Regression | [617034](617034.json) | 678 | 696 | 18 | 0 | 49 / 36 | 0 |
| Regression | [617035](617035.json) | 680 | 699 | 19 | 0 | 50 / 36 | 0 |

Across these 3,000 attempts the controller verified 2,092 placements compared with 2,041 originally. Sustained lifts stayed at 2,708, collisions declined from 142 to 103 and successful pairs increased from 677 to 713 out of 1,500. The 4.66 s simultaneous cycle excludes resets and perception. **908 attempts still failed.** These cases include repeated use of a small catalog. A pass does not guarantee parity under new conditions.

## What changed

- Native MuJoCo 3.3.7, seven CPU workers. Eight actions per arm including the original trajectory. Successful simulated demonstrations initialized an arm/class categorical policy. Ten clipped PPO updates followed using randomized 240-scene batches. The 10,065,600 training world steps include all demonstration rollouts. This run did not isolate the contribution of each learning stage.
- The first 600-scene selection experiment gained 27 placements and lost one on [617036](617036.json). It failed the regression check. Its results are excluded from the frozen-policy total.
- With the same checkpoint, selection was extended to 1,800 validation scenes on seed 820000. The first combined policy lost a right-arm cup placement on validation scene 838. The original all-or-nothing fallback therefore selected no changes. The revised guard removed the active partner correction and reran the combined validation. Unchanged validation trajectories were reused only for matching actions before that replay. Four out of 60 arm/class choices remained active. Selection used validation results only. The 617037 baseline had previously been run with the unchanged fallback.
- The paired test uses 500 new dual-arm scenes for seed 617037 and 500 for each earlier benchmark. The files include ledger hashes, class breakdowns and individual regression flags. Checkpoints and raw training artifacts are kept separate from the public reports.

## Frozen policy results by object

| Object | Attempts | Original placements | Frozen placements | Change |
|---|---:|---:|---:|---:|
| white_shirt | 100 | 59 | 59 | +0 |
| grey_shirt | 102 | 76 | 76 | +0 |
| blue_shirt | 99 | 53 | 53 | +0 |
| black_shirt | 100 | 69 | 69 | +0 |
| hand_towel | 99 | 95 | 95 | +0 |
| rubiks_cube | 101 | 101 | 101 | +0 |
| pringles | 98 | 40 | 40 | +0 |
| seaweed | 100 | 100 | 100 | +0 |
| apple | 101 | 73 | 73 | +0 |
| peach | 101 | 86 | 86 | +0 |
| mangostane | 100 | 89 | 89 | +0 |
| lemon | 100 | 0 | 0 | +0 |
| yellow_bellpepper | 101 | 0 | 0 | +0 |
| red_bellpepper | 100 | 0 | 0 | +0 |
| instant_noodles | 100 | 34 | 34 | +0 |
| cornflakes | 100 | 100 | 100 | +0 |
| coke | 98 | 95 | 98 | +3 |
| red_bull | 101 | 17 | 55 | +38 |
| milk | 98 | 94 | 94 | +0 |
| soju | 100 | 89 | 96 | +7 |
| pepsi | 102 | 100 | 100 | +0 |
| dishwasher_tab | 101 | 101 | 101 | +0 |
| sponge | 99 | 99 | 99 | +0 |
| toothpaste | 101 | 101 | 101 | +0 |
| cup | 100 | 70 | 70 | +0 |
| spoon | 99 | 99 | 99 | +0 |
| plate | 100 | 0 | 0 | +0 |
| knife | 100 | 100 | 100 | +0 |
| fork | 101 | 101 | 101 | +0 |
| bowl | 98 | 0 | 3 | +3 |
