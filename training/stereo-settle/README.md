# Stereo fitting with standard final rest after serial fruit transfers

Native CPU MuJoCo, revised V4 shapes and two xArm 6 proxies. Single simulated stereo frame per scene. Known labels and perfect masks. Rates use simulated movement time. Camera and planning latency are excluded.

| Scenes | Depth | Before | Fitted | Before/min | Fitted/min | Open lifts before → after | Open placements before → after | New adverse events | Pass |
|---|---|---:|---:|---:|---:|---:|---:|---:|---|
| Replay | 1080p | 1985/2000 | 2000/2000 | 23.405 | 23.612 | 9 → 0 | 1 → 0 | 0 | yes |
| Replay | 720p | 1987/2000 | 2000/2000 | 23.453 | 23.661 | 6 → 0 | 0 → 0 | 0 | yes |
| Development | 1080p | 2978/3000 | 3000/3000 | 23.380 | 23.565 | 12 → 0 | 0 → 0 | 0 | yes |
| Development | 720p | 2973/3000 | 3000/3000 | 23.392 | 23.614 | 13 → 0 | 0 → 0 | 0 | yes |
| Fresh | 1080p | 991/1000 | 1000/1000 | 23.502 | 23.842 | 5 → 0 | 0 → 0 | 0 | yes |
| Fresh | 720p | 994/1000 | 1000/1000 | 23.573 | 23.835 | 5 → 0 | 0 → 0 | 0 | yes |
| 995000 | 1080p | 992/1000 | 1000/1000 | 23.312 | 23.626 | 5 → 0 | 0 → 0 | 0 | yes |
| 995000 | 720p | 992/1000 | 1000/1000 | 23.359 | 23.672 | 3 → 0 | 0 → 0 | 0 | yes |
| 996000 | 1080p | 993/1000 | 1000/1000 | 23.498 | 23.599 | 4 → 0 | 1 → 0 | 0 | yes |
| 996000 | 720p | 995/1000 | 1000/1000 | 23.547 | 23.651 | 3 → 0 | 0 → 0 | 0 | yes |
| 997000 | 1080p | 990/1000 | 1000/1000 | 23.606 | 23.934 | 4 → 0 | 0 → 0 | 0 | yes |
| 997000 | 720p | 989/1000 | 1000/1000 | 23.628 | 23.980 | 5 → 0 | 0 → 0 | 0 | yes |
| 998000 | 1080p | 995/1000 | 1000/1000 | 23.500 | 23.543 | 2 → 0 | 0 → 0 | 0 | yes |
| 998000 | 720p | 993/1000 | 1000/1000 | 23.467 | 23.549 | 3 → 0 | 0 → 0 | 0 | yes |
| 999000 | 1080p | 993/1000 | 1000/1000 | 23.043 | 23.227 | 6 → 0 | 0 → 0 | 0 | yes |
| 999000 | 720p | 991/1000 | 1000/1000 | 23.087 | 23.323 | 5 → 0 | 0 → 0 | 0 | yes |
| 1000000 | 1080p | 991/1000 | 1000/1000 | 23.502 | 23.842 | 5 → 0 | 0 → 0 | 0 | yes |
| 1000000 | 720p | 994/1000 | 1000/1000 | 23.573 | 23.835 | 5 → 0 | 0 → 0 | 0 | yes |

The replay pools 995000 and 996000. 997000 and 998000 informed the follow-up changes. Seed 999000 informed the final rest change. Fresh seed 1000000 uses the same catalog with new scene draws. Rows by seed repeat those totals in detail. The same scenes run at both resolutions.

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
| Fresh | 1080p | lemon | 4.54 | 0.21 |
| Fresh | 1080p | red_bellpepper | 19.79 | 0.09 |
| Fresh | 1080p | yellow_bellpepper | 12.20 | 0.08 |
| Fresh | 1080p | peach | 42.00 | 2.33 |
| Fresh | 1080p | apple | 36.01 | 4.18 |
| Fresh | 720p | lemon | 4.51 | 0.58 |
| Fresh | 720p | red_bellpepper | 17.67 | 0.18 |
| Fresh | 720p | yellow_bellpepper | 13.03 | 0.18 |
| Fresh | 720p | peach | 42.00 | 4.82 |
| Fresh | 720p | apple | 36.01 | 12.27 |

Yaw error uses the nearest equivalent parallel-jaw direction modulo 180°. A passing row requires all placements, no new adverse events, no open lifts or placements, and at least the previous simulated rate. The run checks each individual seed and mode.

[995000](995000.csv)[Methods](https://github.com/rickyegl/Fri2-Research/blob/main/docs/angle.md) · [Detailed counts and changed attempts](summary.json) ·  · [996000](996000.csv)[Methods](https://github.com/rickyegl/Fri2-Research/blob/main/docs/angle.md) · [Detailed counts and changed attempts](summary.json) ·  · [997000](997000.csv)[Methods](https://github.com/rickyegl/Fri2-Research/blob/main/docs/angle.md) · [Detailed counts and changed attempts](summary.json) ·  · [998000](998000.csv)[Methods](https://github.com/rickyegl/Fri2-Research/blob/main/docs/angle.md) · [Detailed counts and changed attempts](summary.json) ·  · [999000](999000.csv)[Methods](https://github.com/rickyegl/Fri2-Research/blob/main/docs/angle.md) · [Detailed counts and changed attempts](summary.json) ·  · [1000000](1000000.csv)

## Pooled results

The same 6,000 targets repeat at each resolution. Each target gets one attempt in a paired scene. Only seed 1000000 was held out from the final timing decision. The previous column is the earlier mixed-depth controller.

| Depth | Before | Fitted | Fitted per simulated min | Early touches | Collision flags | Open lifts | Open placements |
|---|---:|---:|---:|---:|---:|---:|---:|
| 1080p | 5954 | 6000 | 23.626 | 2 | 0 | 0 | 0 |
| 720p | 5954 | 6000 | 23.666 | 4 | 0 | 0 | 0 |

[By object](by-object.csv) · [Pooled counts](pooled.json) · [Before the timing change](../stereo-angle) · [Final code](https://github.com/rickyegl/Fri2-Research/commit/24ca3b4f5e9458e6528e713b9de32216a25b0f6c) · [CI](https://github.com/rickyegl/Fri2-Research/actions/runs/49044566090)

Relative to the preceding angle experiment the final rest adds 180 ms after a fast serial scene whose first item is fruit. Of the 2,500 previously evaluated scenes at each resolution, 109 needed the extra time. The total increase is 19.62 simulated seconds per resolution. Only one placement changed. The 1080p left mangosteen in scene 330 of seed 999000 now satisfies both stability checks. Earlier rows outside the affected condition are reused from the same model and were checked for equality. The public reproduction command recomputes the entire suite. All new-seed trials and their controls ran from scratch.

This is a test of rigid catalog models with perfect labels and masks. The plate is a simplified proxy. The separate sloped-plate tests and actual robot behavior remain unresolved.
