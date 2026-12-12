# Whole-scene manipulation with at most two xArm 6 arms

[Code and commands](https://github.com/rickyegl/Fri2-Research/blob/68e19e4a7005e5af1c99c915335f48d3828a11ca/docs/v4.md) · [CI](https://github.com/rickyegl/Fri2-Research/actions/runs/48961202671)

**V4 placed all 2,000 requested items on the two fresh seeds with revised rigid produce models.** With the original shapes V4 placed 1,800/2,000. The strict regression gate failed on both runs. Keep the existing default. These results are simulation evidence, with no hardware, Jetson, actual camera, calibrated gripper or competition validation.

## Matched tests

Each seed has 500 scenes, 1,000 attempts and six runs. Each scene begins at hover with two free items. Both arms share the same physics world until the scene ends. The public reproduction uses analytical control, no private checkpoint, the same 30 item labels, multiple contacts, 2 ms timesteps and the original physical scoring thresholds.

| Shape set | Controller | [995000](995000.json) | [996000](996000.json) | Complete scenes / 1,000 | Placed per simulated minute |
|---|---|---:|---:|---:|---:|
| Original | Reference | 786 | 784 | 608 | 20.21 |
| Original | V4 | 899 | 901 | 820 | 21.20 |
| Revised | Reference | 885 | 880 | 771 | 22.73 |
| Revised | V4 | 1,000 | 1,000 | 1,000 | 23.56 |
| Original | Grip disabled | 0 | 0 | 0 | 0 |
| Revised | Grip disabled | 0 | 0 | 0 | 0 |

[Per-object counts on 995000](995000-objects.csv) · [Per-object counts on 996000](996000-objects.csv). Both disabled controls had zero sustained lifts on each seed. They did register impacts, including from grippers descending with no commanded squeeze. See individual reports for all contact counts.

With the original geometry held fixed, V4 gained 232 placements and lost two. With the revised geometry held fixed, V4 gained 235 and lost none. Replacing the pepper and lemon shapes alone added 200 placements to V4. The revised shape parameters are procedural assumptions, never fitted to the physical objects. The 23.56 rate is a 3.7% increase over 22.73 on the same shapes. No tenfold whole-task improvement has been demonstrated.

## What passed and what failed

- On the revised models V4 held every lift, had zero collision flags and placed both items in all 1,000 scenes. The original shape tests still had 16 collision flags and 200 misses. With the original shapes serial actions give unattended rolling objects more time to reach other parts of the scene.
- The scorer checks adverse events per attempt. Seed 995000 introduced an early left-gripper contact with a bowl in scene 269 on both shape sets, despite successful placement. The revised-shape comparison passed the strict check on 996000. Across the original-shape comparisons there were 15 new collision flags, two new drops, one new early contact and two lost placements. Counts can overlap.
- Rates use total simulated steps across worlds, including transitions. V4 used parallel transfers in 756 scenes, with two transfers in the other 244. The revised runs included 68 cooperative plate placements and 175 two-arm exterior clamps. Each shared carry counts once. Extra setup, sensor latency, approach from home, route computation and physical reset are excluded. Exterior grip requires suitable pad surfaces. Real joint velocity, force, compliance and collision limits require hardware validation.
- The run with seed 995000 was a local native CPU evaluation under a development label. Seed 996000 ran through an offline Colab CLI simulation using local dependencies and six workers. Its ZIP was checked by the launcher. Both result files include the public Git tree equivalent as public_revision. All 12 ledgers passed independent checks on matching, counts, world duration, contact criteria and hashes. The runner intentionally exits nonzero for the failed strict comparison.

## Replay and GPU cross-check

[Replay of 994000](994000-replay.json). This seed was used for debugging. Before clearance screening, two arm collisions rejected four placements on the revised shapes. After screening the same 500 scenes, only scenes 280 and 346 changed. Shifting both contacts along the fabric edges cleared the wrists. Both objects passed in both scenes. The replay is excluded from the fresh results.

[Audit of the L4 results](l4-crosscheck.json) · [Original agent branch](https://github.com/rickyegl/Fri2-Research/tree/benchmark/l4-dual-xarm6-warp/benchmarks/l4-warp). On the older analytical task, seed 617034, 46 cases changed from a native reference collision to a successful L4 Warp placement. All 46 also succeeded in native 3.3.7 with multiple contacts enabled and native 3.13.0 with default settings. Contact configuration can explain those changes without attributing them to better planning. L4 Warp still lost 24 placements versus native 3.3.7 with multiple contacts and 23 versus native 3.13.0. The diagnostic GPU throughput does not qualify for promotion. V4 uses native CPU physics.
