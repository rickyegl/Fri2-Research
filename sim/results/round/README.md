# Opposing side approaches for rounded objects

**The four-model extension placed 1,014/1,264 (80.2%) on the 79-model suite.** The previous policy placed 1,000 (79.1%). We reran all 64 affected requests on the original physics and reused 1,200 unchanged decisions. There were 18 gains, four regressions and 41 collisions across the suite, down from 49. The 95% threshold requires 187 further successes.

[Paired requests](trials.csv) · [Full suite](suite.csv) · [Vessel-only comparison](vessels.csv) · [Summary](summary.json) · [Previous policy](../lateral/)

## First-attempt placements

Each column represents 16 poses per model. The suite uses seed 984211. The new seed 985449 changes initial position, yaw, friction, goal and stereo noise for familiar models. All rejections count as failures.

| Model | Suite before | Suite after | Fresh before | Fresh after |
| --- | ---: | ---: | ---: | ---: |
| Pitcher base | 7 | 13 | 6 | 14 |
| Mug | 10 | 16 | 11 | 16 |
| Skillet lid | 5 | 4 | 0 | 6 |
| Mini soccer ball | 2 | 5 | 3 | 2 |
| **Total** | **24** | **38** | **20** | **38** |

**The pitcher and mug gave the most consistent gains.** A vessel-only alternative chosen during the suite run placed 29/32 on that split and 30/32 on the fresh split. It had no collisions on either set of vessel requests. It would score 1,012/1,264 with two regressions on the suite. The four-model policy scored two additional placements with two additional regressions. Neither policy replaces the default.

On fresh poses the four-model policy gained 20 placements, lost two and reduced collisions from 16 to five. Both losses involved the ball. All five collisions involved the lid. Use the vessel-only option as the starting point for more tests. Track rolling between observation and contact before revisiting the ball. Inspect wrist and arm clearance around the lid.

## Method and controls

The [planner](../../../train/gazebo/side_policy.py) can opt into rounded objects with `include_round=True`. It compares the reference motion with six opposing approaches at three angles and two closure depths. It estimates the body center from a segmented stereo cloud using a circle fit or a known-radius sphere fit. The two arms bring vertical grippers horizontally toward the object. Model-specific contact heights and spans are fixed before execution. Selection uses the same three estimated scenes as the previous side policy. Only the chosen motion runs on the scored scene. The [contact sensitivity experiments](../contact/) have no effect on these scores.

The evaluation independently replayed every chosen no-squeeze control. Pitcher scene 13 on the suite succeeded without squeezing and is recorded as a failed request. Mug scene 9 rose 152 mm in the control before losing grip. It passed the existing criterion because the control achieved neither a sustained lift nor placement. If any control rise of 90 mm disqualified a new success, the suite score would be 1,013/1,264. No fresh control rose 90 mm. Some controls collided. Every credited gripping motion was collision-free.

Across all tested options, nine more suite poses have a verified solution, bringing [previous hindsight coverage](../lateral/coverage.csv) from 1,143 to 1,152 (91.1%). Even perfect selection among those options would still need 49 additional solvable requests to reach 95%. Large-scale ranking training remains deferred.

## Reproduction

Use the [Linux CPU and asset setup](../../../docs/gazebo.md#reproduce-on-a-cpu). From the repository root run

```bash
export OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1 MKL_NUM_THREADS=1
python -m train.gazebo.round_bench --out local/round-report
python -m unittest train.gazebo.contact_checks train.gazebo.lateral_checks train.gazebo.oracle_checks train.gazebo.grip_checks train.gazebo.selector_checks train.gazebo.ggx_checks train.gazebo.checks
bash scripts/check.sh
```

Use a fresh `--work` directory if changing the experiment. The scorer verifies that reference results match the previous ledger, treating an unreachable plan as a rejection. These are native CPU MuJoCo trials. The test does not measure real hardware speed or reliability.
