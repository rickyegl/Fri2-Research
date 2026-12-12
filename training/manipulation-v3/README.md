# Two-arm plate grasp and mixed-object experiments

[Code and reproduction](https://github.com/rickyegl/Fri2-Research/blob/f3ecdbcd6cf4e76db3e88d26bdee093b11aa95b4/docs/v3.md) · [CI](https://github.com/rickyegl/Fri2-Research/actions/runs/48958770470) · [Ledger hashes](audit.json)

**The cooperative plate strategy passes its paired regression check. The combined mixed-object candidate fails.** All numbers below come from local CPU MuJoCo 3.3.7 simulations with approximate rigid objects, parallel grippers and synthetic pose estimates. The robot and v2 checkpoint defaults remain unchanged.

## One plate per cycle

[Plate results and failure IDs](plate.json). Seed 981001 used 500 targets per side, always with the second item present. A two-plate scene is tested separately for each target. The comparison uses the same multiple-contact physics, timing, targets and collision checks for all three conditions.

| Strategy | Verified / 1,000 | Sustained lifts | Collisions | Placed per sim min |
|---|---:|---:|---:|---:|
| One rim pinch, other gripper parked | 99 | 100 | 33 | 1.27 |
| Two opposed rim pinches | 998 | 1,000 | 2 | 12.85 |
| Both grippers held open | 0 | 0 | 49 | 0 |

The two-arm strategy added 899 placements, kept all 99 prior successes and introduced no new measured regression. Its rate was 10.08 times the single-arm plate reference. Both arms are occupied. This ratio applies only to the simulated plate task. Every cooperative carry retained all four pad contacts throughout hold and carry. Minimum carry rise was 142.175 mm. No wrist levering or object attachment was used.

Scenes 2154 and 8938 failed because a non-target red pepper contacted the left base. Replaying the initial hover commands throughout reproduced those contacts at 4.544 s and 4.540 s. Both count as failures. An initial version of the solo audit checked only the active arm and reported 100 successes. The published rerun applies the same whole-scene robot collision checks to both strategies.

## Two independent items per cycle

We used the frozen v1 reference table and [validation selection](selection.json). The planner chose alignment for right Pringles, left apple, both peaches and left mangostane. It rejected the gentle-release candidate. Selection used seed 973000 before either test. The mixed experiment keeps single-arm plate attempts in the denominator. No result from the specialized plate benchmark is substituted here.

| Seed | V1 original physics | V1 multiple contacts | Selected planner with multiple contacts | Controller gains / losses on same physics |
|---|---:|---:|---:|---:|
| [981000](981000-combined.json) | 700 | 780 | 787 | [7 / 0](981000-controller.json) |
| [981003](981003-combined.json) | 705 | 784 | 796 | [12 / 0](981003-controller.json) |
| Total / 2,000 | 1,405 | 1,564 | 1,583 | 19 / 0 |
| Placements per simulated minute | 18.09 | 20.14 | 20.38 | |

The [physics change](physics.json) accounts for a net 159 placements across both tests. The planner added 19 on fixed multiple-contact physics with zero new adverse events. Those gains came from peaches (12), apples (2), mangostane (2) and Pringles (3). The complete candidate still missed 417 attempts. The counts exclude perception latency, reset and navigation. The average of 16 synthetic pose detections assumes independent noise and enough camera samples before contact.

Across both tests the combined change gained 179 placements and lost one. Three previous lifts were lost. On 981000, scene 400, the right noodle container also lifted under the original open command. Its 90.2 mm width exceeds the 84 mm nominal opening. On 981003, the right plate in scene 442 went from 91.3 to 88.8 mm of sustained rise, below the unchanged 90 mm threshold. The left noodle container in scene 468 lost a previously successful placement. All regressions count. The candidate open controls delivered zero placements but seven sustained lifts, consistent with wedging of rigid proxies.

A final cross-check ran the frozen selection on the original physics. It scored [706/1,000](981000-legacy-controller.json) and [718/1,000](981003-legacy-controller.json), keeping all previous placements but introducing one new right-arm Pringles collision in each test. It also fails the strict gate. Keep the original reference unchanged.

## Stability and sensitivity

[Diagnostic data](diagnostics.json). Seed 981002 used 40 untouched bowls. All 40 exceeded the final angular-speed limit on the original engine, and zero did with multiple contacts enabled. Bowl placements across the two mixed tests went from 2/65 to 65/65.

The selected controller placed one of 201 lemon and bell pepper attempts in the two mixed tests. All use smooth ellipsoids that can roll on their narrow axis. The table shows a **separate** 120-attempt sensitivity study with no learned table. Only nonzero settings activate six-dimensional fruit/table contacts. Values are uncalibrated.

| Rolling length | Original plan | Alignment | Gentle release |
|---|---:|---:|---:|
| Original contact model | 2 | 0 | 0 |
| 0.12 mm | 1 | 1 | 0 |
| 0.60 mm | 30 | 55 | 34 |
| 1.50 mm | 97 | 107 | 104 |

The next physical measurement should be passive roll distance and settling time of the actual produce on the competition surface. Do not include favorable rolling settings in the benchmark without calibration.

## Reproduction notes

The plate, diagnostic and 981000 runs started on the local development snapshot. In that snapshot the unselected gentle mode's open path could differ from the reference by a rounding unit. The published revision preserves the exact open command. This affects none of the reported runs. Test 981003 reused the frozen selection without refitting. The comparison files and hashes identify the code, trials and private baseline. The two test suites use fixed 4.66 s cycles, with no missed items removed.
