# Side approaches and wider tool selection

**1,000 of 1,264 first attempts succeeded (79.1%), up from 963 (76.2%).** The new policy gained 37 placements and lost none on this benchmark. Collisions fell from 67 to 49. Reaching 95% requires 201 more placements. This is an opt-in native MuJoCo experiment with known models and simulated stereo. The default controller is unchanged.

[Paired suite](suite.csv) · [New poses](first-attempt.csv) · [Computed summary](summary.json) · [Benchmark conditions](../../../docs/gazebo.md)

## Which approaches helped?

We paired each request with the published mixed selector on seed 984211. We ran all 128 requests for the eight affected models and kept the original results for the other 1,136. The table shows successful placements. Each model had 16 suite poses. A separate seed (985369) tested the six models eligible for side approaches on eight new poses each. Starts, goals, friction, upright yaw and simulated depth noise vary. The tests use known labels and masks. Objects do not start with arbitrary 3D orientations.

| Model | Suite before | Suite after | New poses before | New poses after |
| --- | ---: | ---: | ---: | ---: |
| Sugar box | 0 | 8 | 0 | 4 |
| Soup can | 16 | 16 | 8 | 8 |
| Mustard | 16 | 16 | 8 | 8 |
| Skillet | 0 | 10 | 0 | 6 |
| Colored wood blocks A | 0 | 6 | 0 | 3 |
| Nine-hole peg test | 0 | 9 | 0 | 6 |
| Scissors | 13 | 15 | See tool test | See tool test |
| Adjustable wrench | 14 | 16 | See tool test | See tool test |

On the six-model test, **35/48 succeeded, up from 16/48**. A single wrist entering horizontally or at a shallow angle added four sugar boxes. Opposing arms moving horizontally at pickup height added six skillets, three wood blocks and two peg boards. The existing style of downward two-arm edge clamp added four peg boards with a new setting. The controller retained the original approach for all soup and mustard poses. There were 12 rejections and one collision, down from 13 collisions. All rejections count as misses.

The [side policy](../../../train/gazebo/side_policy.py) compares the reference motion with feasible alternatives using the segmented stereo scan and an aligned model. One hand can enter at 0° or 15° below horizontal. Two arms can approach from opposite sides with vertical fingers. The skillet uses the estimated bowl center for pickup and compensates for the handle's effect on the model origin when placing. Forecasts use nominal friction 0.72 and two 2 mm perturbations with friction 0.45 and 1.05. A motion needs at least two of three successes and zero forecast collisions. On equal success counts the original plan wins, then smaller worst placement error among successful forecasts. The policy commits before seeing the scored outcome. It gets one attempt, including when no motion qualifies.

## Wider tool search

The [wider tool policy](../../../train/gazebo/wide_bench.py) evaluates up to 12 analytical choices, forecasts with the same lift-to-lowering grip feedback used during execution, and favors lower median peak tilt when wins and duration tie. The 32 suite tool requests previously used a four-slot mixed GraspGen-X and analytical selector with pickup feedback. Several settings changed together, so the gain cannot be attributed to search width alone. The two separate tests below compare with the four-slot analytical policy with grip regulation during execution.

| Scissors and wrench | Before | After | Gained | Lost | Mean planning time |
| --- | ---: | ---: | ---: | ---: | ---: |
| [Earlier poses, seed 985073](wide-985073.csv) | 114/128 | 121/128 (94.5%) | 9 | 2 | 7.25 s |
| [New poses, seed 985311](wide-985311.csv) | 53/64 | 62/64 (96.9%) | 9 | 0 | 9.36 s |

Both losses were scissors. Neither test recorded a collision. The new sample clears 95% by one placement and covers only two familiar models. The earlier sample misses by one. Planning times are CPU wall times under concurrent workload. These runs cannot establish Xavier throughput or physical reliability.

## What further ranking could recover

The [diagnostic search](side.csv) tried 960 alternatives on nine models, including 38° and 45° inclined entry and delayed gentle release for thin objects. The search recorded 252 successful alternatives, 107 infeasible motions, 304 collision outcomes, five numerical failures and three skillet motions whose no-squeeze controls lifted the object. These last eight failures received no credit. Every credited new motion passed the existing placement and collision checks. Controls could collide but could neither lift nor place successfully.

The [combined coverage](coverage.csv) counts each request once if **any** tested option worked, including the [previous analytical and GraspGen-X search](../oracle/README.md). It rose from 1,106 to 1,143 (90.4%). The 37 additional solvable requests were 13 skillets, 12 wood blocks, ten peg boards and two sugar boxes. This is a separate comparison from the 37 first-attempt gains. Even perfect hindsight over tested motions falls 58 placements short of 95%.

## Stability before pickup

With both arms parked for 4.66 seconds, we applied the usual final 250 ms rest thresholds at the source rather than the destination. The [passive test](passive.csv) found no arm collisions. All 16 poses each of the skillet, wood blocks and peg board passed. All 16 each of the gelatin box, sponge and spray bottle failed. The gelatin box and rigid sponge exceeded 0.4 rad/s despite tilting less than 1°. The spray bottle tipped over in every trial. These results warrant checking initial support, inertia, collision geometry and contact dynamics. They do not establish that those objects are impossible to transfer.

All 48 affected requests stay in the suite with the original controller. The experiment leaves physics and scoring unchanged. Audit these models and expand grasp coverage before starting large-scale ranking training. The proposed 99% coverage threshold has yet to be met.

## Reproduction

Follow the [Linux CPU setup and asset conversion](../../../docs/gazebo.md#reproduce-on-a-cpu). Run from the repository root with the checked-in reference ledgers. The additional motions use analytical proposals. Regenerating the earlier neural search separately requires the [oracle setup](../../../docs/oracle.md#reproduction). Use fresh work directories if changing code or inputs because completed requests are cached by seed, model and index.

```bash
export OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1 MKL_NUM_THREADS=1
python -m unittest train.gazebo.lateral_checks train.gazebo.oracle_checks train.gazebo.grip_checks train.gazebo.selector_checks train.gazebo.ggx_checks train.gazebo.checks
bash scripts/check.sh
out=local/side-results
mkdir -p "$out"
python -m train.gazebo.passive
cp local/passive.csv "$out/"
python -m train.gazebo.side_bench --work local/side2 --workers 3 --out "$out"
python -m train.gazebo.side_policy --out "$out"
python -m train.gazebo.wide_bench --out "$out"
python -m train.gazebo.lateral_suite --out "$out"
python -m train.gazebo.lateral_report --out "$out"
```
