# Grasp ranking ceilings

**Ranking the current choices cannot reach 95% on either benchmark.** The two tools have enough good grasps before pruning. The 79-model suite also needs better ways to grasp and place objects. These are hindsight results from native CPU MuJoCo 3.3.7. No learned controller was trained or deployed.

[Methods and reproduction](../../../docs/oracle.md) · [Previous selector](../selector/) · [Previous grip feedback](../grip-feedback/)

## Scissors and adjustable wrench

The 95% target requires 122 successes in 128 requests. The analytical selector used simulated finger-load feedback from lift through lowering. Both the original and wider selectors screened candidates using the original three forecasts.

| Choices available | Poses with a verified placement | Coverage |
| --- | ---: | ---: |
| Published first attempt | 114 | 89.1% |
| Perfect ranking of approved actions with four slots | 119 | 93.0% |
| All reachable four-slot actions at both speeds, ignoring forecasts | 120 | 93.8% |
| Prior successes plus approved options from twelve slots | 124 | 96.9% |
| Full analytical candidate pool before pruning | 128 | 100.0% |

Of the 14 baseline misses, five already had an approved alternative. One more had a successful shortlisted action outside the approved set. Eight needed a grasp beyond the shortlist. The full search tested 996 shortlisted trajectories plus 435 additional trajectories. Beyond the shortlist, it stopped as soon as one placement proved a pose was solvable.

The wider diagnostic tested 109 approved trajectories on the 14 misses. Ten misses had at least one successful choice. Scissors scenes 13, 17, 29 and 47 still had none among the approved options. The wider result assumes the original 114 successes stay available. It is an upper bound for keeping the original plan as an option alongside the wider search. A policy that loses three of those 114 can no longer reach 95% even if it recovers all ten.

**Next test.** Keep the original plan available, forecast additional candidates using the same grip feedback as execution, then measure first-attempt placement and planning latency on new poses. Use the wider pool when collecting training examples. The current four-slot choices alone cannot teach a ranker to recover the missing grasps.

[Per-pose coverage](tools/requests.csv) · [Candidate trials](tools/trials.csv) · [Wider approved trials](tools/wide.csv) · [Wider summary](tools/wide.json)

## All 79 Gazebo models

The published mixed selector placed 963 of 1,264. It ranked choices on just 32 tool requests. The other 1,232 each had a single reference decision. There are 1,201 placements needed for 95%.

| Choices available | Poses with a verified placement | Coverage |
| --- | ---: | ---: |
| Published first attempt | 963 | 76.2% |
| Perfect ranking of currently approved actions | 967 | 76.5% |
| All reachable shortlisted tool actions at both speeds | 967 | 76.5% |
| Full tool pool, other objects unchanged | 968 | 76.6% |
| Full tool pool plus analytical alternatives for other objects | 1,050 | 83.1% |
| All of the above plus GraspGen-X projections | 1,106 | 87.5% |

**Where the extra 143 placements came from.** Five came from the two tools. Of the remaining 296 failed requests, 34 were solvable only with the additional analytical options, 56 only with the new neural proposals, and 48 with either. This leaves 158 requests unresolved, 95 more than the target permits.

Two dice requests had fewer than 100 points. For the other 294 non-tool misses we used 100 source-hand neural samples per request. Across the 296 requests, 63 had no executable neural projection, including the two sparse inputs. The first feasible projection succeeded on 56 misses. The first four covered 89, the first eight covered 100 and the full search covered 104. These are recoveries conditional on knowing the original plan failed. No robot could choose that fallback in advance without its own failure predictor.

**Where to work next.** Six models account for 96 of the 158 unresolved requests. None of their 16 poses had a successful tested motion. For the gelatin box, 246 of 268 motions ended in unstable placement. Test gentler set-down and finger withdrawal. For the spray bottle, 212 of 247 failed to lift and 35 collided. Test new contact heights and hand assignments. The other four are the sponge, skillet, colored wood blocks A and nine-hole peg test. The rigid model of a sponge does not capture foam deformation. Explore compliant contact models and alternative support grasps before increasing training volume.

[Per-request coverage](suite/requests.csv) · [Candidate trials](suite/trials.csv) · [Unresolved counts by object](suite/summary.json)

## Verification

Across the main tool and full-suite searches we scored 6,028 candidate executions and 2,767 no-squeeze controls. The wider diagnostic added 109 executions and 109 controls. These counts exclude planning forecasts. No control produced a sustained lift or placement. Each winning motion passed the ordinary collision and placement criteria. Failed candidates include collisions.

Rebuilding a MuJoCo model at each pose changed one baseball failure label in an initial comparison. The reported non-tool runs compile the model once per side and reset it before each request, as in the original benchmark. The matched replay reproduced the original outcomes. All reported counts use one credit per request. The two benchmarks use different control modes and should be read separately.
