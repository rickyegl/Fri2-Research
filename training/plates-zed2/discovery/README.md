# Plate and depth benchmark

Native MuJoCo 3.3.7 on CPU. Synthetic geometry and disparity errors. No physical ZED 2, learned detector, robot or Jetson measurement.

Each cell counts successful transfers in 32 matched trials. Seed 981208. The proxy is excluded from the aggregate below.

| Profile | exact | 720p | 1080p | damaged | adaptive | open | adaptive_open |
|---|---:|---:|---:|---:|---:|---:|---:|
| proxy | 32 | 32 | 32 | 32 | 32 | 0 | 0 |
| raised_side | 32 | 32 | 32 | 32 | 32 | 0 | 0 |
| dessert | 0 | 0 | 0 | 3 | 0 | 0 | 0 |
| picnic | 9 | 6 | 6 | 32 | 13 | 0 | 0 |
| opal_glass | 0 | 0 | 0 | 0 | 0 | 0 | 0 |
| porcelain | 0 | 0 | 0 | 0 | 0 | 0 | 0 |
| stoneware | 0 | 0 | 0 | 15 | 1 | 0 | 0 |
| deep_pasta | 0 | 0 | 0 | 16 | 0 | 0 | 0 |

## Seven new profiles

| Mode | Placed | Sustained lift | Outcomes |
|---|---:|---:|---|
| exact | 41/224 | 41 | 21 collision, 29 lost_grip, 133 no_lift, 41 success |
| 720p | 38/224 | 38 | 16 collision, 30 lost_grip, 140 no_lift, 38 success |
| 1080p | 38/224 | 38 | 23 collision, 20 lost_grip, 143 no_lift, 38 success |
| damaged | 98/224 | 102 | 30 collision, 67 lost_grip, 27 no_lift, 2 premature_release, 98 success |
| adaptive | 46/224 | 47 | 9 collision, 4 lost_grip, 165 no_lift, 46 success |
| open | 0/224 | 0 | 2 collision, 222 no_lift |
| adaptive_open | 0/224 | 0 | 224 no_lift |

### Absolute error in mm, median / 95th percentile

| Depth | Center | Diameter | Rim above table | Rim above well |
|---|---:|---:|---:|---:|
| 720p | 0.99 / 2.27 | 0.38 / 1.20 | 0.73 / 2.53 | 0.56 / 1.27 |
| 1080p | 0.96 / 2.13 | 0.75 / 1.25 | 0.57 / 1.84 | 0.34 / 0.77 |
| damaged | 2.30 / 4.04 | 8.57 / 9.82 | 1.13 / 3.25 | 1.00 / 3.03 |

### Paired placement changes on the seven new profiles

- exact to 1080p gained 0 and lost 3.
- 720p to 1080p gained 1 and lost 1.
- 1080p to damaged gained 60 and lost 0.
- 1080p to adaptive gained 8 and lost 0.

Exact uses true center and diameter. The first four modes use a fixed tip height. Damaged removes edge data at 1080p. Adaptive sets tip height from the 1080p estimate. Open controls keep both grippers commanded open. Errors include fitted scenes only.

[Methods and reproduction](https://github.com/rickyegl/Fri2-Research/blob/main/docs/plates.md) · [Summary](summary.json) · [Trial data](trials.csv)
