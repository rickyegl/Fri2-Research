# Stereo angle and jaw-clearance benchmark

Native CPU MuJoCo, revised V4 shapes and two xArm 6 proxies. Single simulated stereo frame per scene. Known labels and perfect masks. Rates use simulated movement time. Camera and planning latency are excluded.

| Scenes | Depth | Before | Fitted | Before/min | Fitted/min | Open lifts before → after | Open placements before → after | New adverse events | Pass |
|---|---|---:|---:|---:|---:|---:|---:|---:|---|
| Replay | 1080p | 1985/2000 | 1998/2000 | 23.405 | 23.509 | 9 → 0 | 1 → 0 | 4 | no |
| Replay | 720p | 1987/2000 | 1998/2000 | 23.453 | 23.482 | 6 → 0 | 0 → 0 | 4 | no |
| Fresh | 1080p | 990/1000 | 999/1000 | 23.606 | 23.717 | 4 → 0 | 0 → 0 | 0 | no |
| Fresh | 720p | 989/1000 | 997/1000 | 23.628 | 23.663 | 5 → 0 | 0 → 0 | 4 | no |
| 995000 | 1080p | 992/1000 | 1000/1000 | 23.312 | 23.489 | 5 → 0 | 0 → 0 | 0 | yes |
| 995000 | 720p | 992/1000 | 1000/1000 | 23.359 | 23.486 | 3 → 0 | 0 → 0 | 0 | yes |
| 996000 | 1080p | 993/1000 | 998/1000 | 23.498 | 23.529 | 4 → 0 | 1 → 0 | 4 | no |
| 996000 | 720p | 995/1000 | 998/1000 | 23.547 | 23.478 | 3 → 0 | 0 → 0 | 4 | no |
| 997000 | 1080p | 990/1000 | 999/1000 | 23.606 | 23.717 | 4 → 0 | 0 → 0 | 0 | no |
| 997000 | 720p | 989/1000 | 997/1000 | 23.628 | 23.663 | 5 → 0 | 0 → 0 | 4 | no |

The replay pools 995000 and 996000. Fresh seed 997000 uses the same catalog with new scene draws. Rows by seed repeat those totals in detail. The same scenes run at both resolutions.

## Median absolute yaw error in degrees

| Scenes | Depth | Object | Before | Fitted |
|---|---|---|---:|---:|
| Replay | 1080p | lemon | 4.28 | 0.18 |
| Replay | 1080p | red_bellpepper | 19.67 | 0.11 |
| Replay | 1080p | yellow_bellpepper | 15.66 | 0.10 |
| Replay | 1080p | peach | 51.47 | 2.22 |
| Replay | 720p | lemon | 3.88 | 0.61 |
| Replay | 720p | red_bellpepper | 18.64 | 0.22 |
| Replay | 720p | yellow_bellpepper | 14.68 | 0.22 |
| Replay | 720p | peach | 51.47 | 5.33 |
| Fresh | 1080p | lemon | 4.73 | 0.18 |
| Fresh | 1080p | red_bellpepper | 32.27 | 0.10 |
| Fresh | 1080p | yellow_bellpepper | 17.90 | 0.10 |
| Fresh | 1080p | peach | 52.07 | 2.69 |
| Fresh | 720p | lemon | 4.55 | 0.83 |
| Fresh | 720p | red_bellpepper | 25.35 | 0.26 |
| Fresh | 720p | yellow_bellpepper | 17.11 | 0.27 |
| Fresh | 720p | peach | 52.07 | 6.51 |

Yaw error uses the nearest equivalent parallel-jaw direction modulo 180°. A passing row requires all placements, no new adverse events, no open lifts or placements, and at least the previous simulated rate. The run checks each individual seed and mode.

[First implementation](https://github.com/rickyegl/Fri2-Research/tree/df69fc00d16cc86d3b0eb267a7a5e1c004be544d/train/angle) · [Initial summary](summary.json)
