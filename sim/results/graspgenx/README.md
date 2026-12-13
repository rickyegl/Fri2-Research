# GraspGen-X in Fri2

**Keep Fri2 as the default.** GraspGen-X improved simulated placements on two tools, but using its proposals broadly reduced placements in both screens. The optional [tool planner](../../../train/gazebo/ggx_policy.py) makes the two-tool version available for further simulation research. [Reproduction and scope](../../../docs/graspgenx.md)

| Matched run | Fri2 placed | With GraspGen-X | Gained | Lost | Collision outcomes, Fri2 → candidate |
|---|---:|---:|---:|---:|---:|
| [79 Gazebo models, two poses each](gazebo/trials.csv) | 123/158 | 110/158 | 4 | 17 | 8 → 11 |
| [30 parallel mixed scenes](mixed/trials.csv) | 42/60 | 38/60 | 3 | 7 | 3 → 0 |
| [Full Gazebo suite, two labels enabled](selective/trials.csv) | 936/1,264 | 943/1,264 | 7 | 0 | 67 → 74 |
| [Fresh tool poses](fresh/trials.csv) | 0/64 | 17/64 | 17 | 0 | 2 → 18 |

All executed no-squeeze controls had zero sustained lifts and zero placements. Each row is a separate comparison. The broad Gazebo screen overlaps the full run. Gains and losses count paired placement changes, so new collisions on prior misses can coexist with zero lost placements. A collision outcome is a simulator flag, including unintended palm contact.

## Where the model helped

The first two comparisons are screens. The Gazebo screen used seed 984211, indices 0 and 1 per model. The model supplied 125 grasps. The other 33 requests kept their reference paths. All six edge-search placements on the power drill, extra-large clamp and Duplo G regressed. The mixed screen used the first 30 scenes of the original 1080p stereo benchmark, seed 617034. Each arm saw every catalog object once. The model supplied 55 of 60 grasps. Both objects reached their destinations in 14 scenes versus 16 for Fri2.

Scissors and the adjustable wrench each gained a placement in the screen and had zero Fri2 placements across the 16-case reference. We selected these two labels after examining those results. The subsequent full run therefore measures a development choice. GraspGen-X supplied 25 single-hand plans, scoring six placements on scissors and one on the wrench. Seven prior misses turned into palm collisions. The 1,239 unchanged requests retain the reference results, including the coordinated and blocked tool requests. The full reference ledger matched the independent baseline rerun for outcome, lift, collision and strategy on every grip and control.

On seed 984923, unseen during selection, the same policy placed 8/32 scissors and 9/32 adjustable wrenches. Of the 64 requests, 49 used the model and 15 retained a coordinated approach. The 16 additional collision outcomes comprised 15 palm contacts and one pad-to-pad contact. This is insufficient for a zero-miss system.

## Time cost

The full suite charges 4.66 simulated seconds per request. The two-label variant increased correct placements per simulated minute from 9.534 to 9.606 before inference. Its seven extra placements would pay for about 44.05 seconds of added latency across 25 calls, or **1.76 seconds per call** on average. The logged CPU calls took 333.43 seconds in total under concurrent workloads. Adding that time serially to simulated motion gives an illustrative 9.09 placements per minute. This excludes startup and other perception and planning costs. No Xavier, GPU or physical robot timing was measured.

The measurements apply to the released generator and discriminator projected into Fri2's vertical approach controller. Full 6-DoF execution, fine-tuning and real hardware are outside this comparison.
