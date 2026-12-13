# Grasp selection for scissors and adjustable wrenches

[Method and reproduction](../../../docs/selector.md) · [Earlier GraspGen-X benchmark](../graspgenx/)

**Use analytical candidates with physics forecasts as the CPU starting point.** Adding 100 GraspGen-X proposals per request yielded one more placement on each of the first two splits. CPU inference cost outweighed that gain. Keep the mixed planner available for a GPU comparison. Neither variant reached zero misses.

## Full development suite

Seed 984211 covers 79 known models and 16 poses per model. Only 32 requests use the new selector. We reran the 1,232 unchanged requests and verified identical outcomes, sustained lifts and collisions against the frozen reference, including open controls. We also reran the previous policy on the 32 changed requests and verified the same fields. The selector combines pose fitting, candidate search, parallel physics forecasts, faster motion and simulated finger-load feedback. Gains over the previous policy include all these changes.

| Policy | Placed / 1,264 | Gained / lost vs previous | Collisions | Placed / simulated min | Estimated serial placements / min |
| --- | ---: | ---: | ---: | ---: | ---: |
| [Previous two-tool policy](../graspgenx/selective/) | 943 | — | 74 | 9.61 | 9.09 |
| [Analytical candidates](geodev/suite.json) | 962 | 21 / 2 | 67 | 9.85 | 9.80 |
| [Mixed candidates](seldev/suite.json) | 963 | 21 / 1 | 67 | 9.86 | 9.25 |
| [Mixed with tilt preference](leveldev/suite.json) | 962 | 20 / 1 | 67 | 9.85 | 9.24 |

The mixed planner placed 13 scissors and 14 wrenches, up from seven total tool placements. Of 32 selected grasps, 29 came from the analytical search. The full mixed evaluation recorded 1,094 sustained lifts. No open-gripper control lifted or placed an object in any run.

Simulated throughput charges motion time and one standard cycle for each rejection. The serial estimate adds selector planning wall time and logged per-call CPU network time, including cached calls, to motion time. It omits common sensing and other system overhead. CPU contention and initialization affect these estimates. All rollouts used native MuJoCo 3.3.7. GPU and hardware throughput remain unmeasured.

## Two-tool transfer checks

Each set contains 32 poses per tool. A rejected request counts as a miss. The older seed was already used in the [previous experiment](../graspgenx/fresh/). Both replay runs matched that ledger for every reference outcome, lift and collision.

| Seed | Policy | Placed / 64 | Gained / lost vs previous | Collisions | Early releases |
| --- | --- | ---: | ---: | ---: | ---: |
| 984957, new | Previous | 19 | — | 15 | 3 |
| 984957 | [Analytical](geotest/trials.csv) | 47 | 32 / 4 | 0 | 11 |
| 984957 | [Mixed](seltest/trials.csv) | 48 | 33 / 4 | 0 | 11 |
| 984957 | [Mixed with tilt preference](leveltest/trials.csv) | 52 | 35 / 2 | 0 | 7 |
| 984923, replay | Previous | 17 | — | 18 | 2 |
| 984923 | [Mixed](selreplay/trials.csv) | 55 | 44 / 6 | 0 | 6 |
| 984923 | [Mixed with tilt preference](levelreplay/trials.csv) | 55 | 43 / 5 | 0 | 4 |

On seed 984957, the mixed selector placed 22 scissors and 26 wrenches. All 11 selected neural grasps succeeded. The other 53 requests used 52 analytical grasps and one rejection. The analytical comparison shows how often an alternative worked without neural proposals.

[Replays of all 11 early releases](seltest/drops.csv) show loss of two-pad contact during lowering, 234–528 ms before commanded release. Nine exceeded 38 degrees of tilt. This observation motivated the tilt preference, so its 52/64 score on the same poses is exploratory. It tied the mixed planner on the older replay and lost one development placement. Leave it optional.

These are simulated transfers with known CAD models, supplied segmentation and a simulated stereo camera. The tests cover new poses of two familiar objects. For the next comparison, vary lowering speed and monitor finger load through descent on unseen poses, then measure the cost of neural proposals on an L4.
