# Stereo angle and jaw-clearance benchmark

Native CPU MuJoCo, revised V4 shapes and two xArm 6 proxies. Single simulated stereo frame per scene. Known labels and perfect masks. Rates use simulated movement time. Camera and planning latency are excluded.

| Scenes | Depth | Before | Fitted | Before/min | Fitted/min | Open lifts before → after | Open placements before → after | New adverse events | Pass |
|---|---|---:|---:|---:|---:|---:|---:|---:|---|
| Replay | 1080p | 1985/2000 | 2000/2000 | 23.405 | 23.657 | 9 → 0 | 1 → 0 | 0 | yes |
| Replay | 720p | 1987/2000 | 2000/2000 | 23.453 | 23.706 | 6 → 0 | 0 → 0 | 0 | yes |
| Development | 1080p | 1985/2000 | 2000/2000 | 23.553 | 23.767 | 6 → 0 | 0 → 0 | 0 | yes |
| Development | 720p | 1982/2000 | 2000/2000 | 23.547 | 23.792 | 8 → 0 | 0 → 0 | 0 | yes |
| Fresh | 1080p | 993/1000 | 999/1000 | 23.043 | 23.238 | 6 → 0 | 0 → 0 | 0 | no |
| Fresh | 720p | 991/1000 | 1000/1000 | 23.087 | 23.357 | 5 → 0 | 0 → 0 | 0 | yes |
| 995000 | 1080p | 992/1000 | 1000/1000 | 23.312 | 23.666 | 5 → 0 | 0 → 0 | 0 | yes |
| 995000 | 720p | 992/1000 | 1000/1000 | 23.359 | 23.712 | 3 → 0 | 0 → 0 | 0 | yes |
| 996000 | 1080p | 993/1000 | 1000/1000 | 23.498 | 23.647 | 4 → 0 | 1 → 0 | 0 | yes |
| 996000 | 720p | 995/1000 | 1000/1000 | 23.547 | 23.699 | 3 → 0 | 0 → 0 | 0 | yes |
| 997000 | 1080p | 990/1000 | 1000/1000 | 23.606 | 23.958 | 4 → 0 | 0 → 0 | 0 | yes |
| 997000 | 720p | 989/1000 | 1000/1000 | 23.628 | 24.005 | 5 → 0 | 0 → 0 | 0 | yes |
| 998000 | 1080p | 995/1000 | 1000/1000 | 23.500 | 23.578 | 2 → 0 | 0 → 0 | 0 | yes |
| 998000 | 720p | 993/1000 | 1000/1000 | 23.467 | 23.584 | 3 → 0 | 0 → 0 | 0 | yes |
| 999000 | 1080p | 993/1000 | 999/1000 | 23.043 | 23.238 | 6 → 0 | 0 → 0 | 0 | no |
| 999000 | 720p | 991/1000 | 1000/1000 | 23.087 | 23.357 | 5 → 0 | 0 → 0 | 0 | yes |

The replay pools 995000 and 996000. 997000 and 998000 informed the follow-up changes. Fresh seed 999000 uses the same catalog with new scene draws. Rows by seed repeat those totals in detail. The same scenes run at both resolutions.

## Median absolute yaw error in degrees

| Scenes | Depth | Object | Before | Fitted |
|---|---|---|---:|---:|
| Replay | 1080p | lemon | 4.28 | 0.18 |
| Replay | 1080p | red_bellpepper | 19.67 | 0.11 |
| Replay | 1080p | yellow_bellpepper | 15.66 | 0.10 |
| Replay | 1080p | peach | 51.47 | 2.22 |
| Replay | 1080p | apple | 45.64 | 4.84 |
| Replay | 720p | lemon | 3.88 | 0.61 |
| Replay | 720p | red_bellpepper | 18.64 | 0.22 |
| Replay | 720p | yellow_bellpepper | 14.68 | 0.22 |
| Replay | 720p | peach | 51.47 | 5.33 |
| Replay | 720p | apple | 45.64 | 11.80 |
| Fresh | 1080p | lemon | 4.08 | 0.16 |
| Fresh | 1080p | red_bellpepper | 24.58 | 0.10 |
| Fresh | 1080p | yellow_bellpepper | 18.72 | 0.11 |
| Fresh | 1080p | peach | 50.37 | 2.39 |
| Fresh | 1080p | apple | 32.91 | 3.96 |
| Fresh | 720p | lemon | 3.47 | 0.72 |
| Fresh | 720p | red_bellpepper | 20.39 | 0.15 |
| Fresh | 720p | yellow_bellpepper | 18.52 | 0.29 |
| Fresh | 720p | peach | 50.37 | 5.64 |
| Fresh | 720p | apple | 32.91 | 8.59 |

Yaw error uses the nearest equivalent parallel-jaw direction modulo 180°. A passing row requires all placements, no new adverse events, no open lifts or placements, and at least the previous simulated rate. The run checks each individual seed and mode.

[Methods](https://github.com/rickyegl/Fri2-Research/blob/main/docs/angle.md) · [Detailed counts and changed attempts](summary.json) · [995000](995000.csv) · [996000](996000.csv) · [997000](997000.csv) · [998000](998000.csv) · [999000](999000.csv)

## Interpretation and reproducibility

[Controller commit](https://github.com/rickyegl/Fri2-Research/commit/fde612acb32eeb30ddb500f2439235bf527b705e) · [Software checks](https://github.com/rickyegl/Fri2-Research/actions/runs/48971508440) · [First attempt and regressions](first/README.md)

**One strict comparison failed.** On seed 999000, scene 330, the left mangosteen missed the 1080p settling criterion with both controllers. The fitted controller ended within 1 mm of the goal but recorded only 184 ms of stable rest against a 250 ms requirement. The code checks passed separately. No fitted open control lifted or placed an item. Early contacts still occur and are counted in the summary.

The first implementation blocked a shirt scene, missed an apple placement, blocked another apple scene and hit a can with the palm. Follow-up changes fitted apples, added a second two-arm wrist spacing, raised the slim-can grasp and increased spare jaw travel for round fruit. The final timing test included the start of the unloaded transition in the first item's settling window. Both objects still had to pass final stability checks.

For each revision, unaffected rows were retained and affected scenes were rerun with both arms. The original three seeds used cached simulated point clouds. Changes to serial timing were retested by physically resimulating each fitted serial scene, including its open control. The comparison policy matched the archived mixed-depth trials on seeds 995000 and 996000. The public command in the methods recomputes all rows. The new seed 999000 supplied a separate check with fresh draws from the same catalog.

These are rigid-body simulation results only. The original plate proxy appears here. The separate sloped-plate suite, real imagery, clutter, onboard compute latency and hardware performance are outside this result.
