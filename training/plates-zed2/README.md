# Plate and depth benchmark

Native MuJoCo 3.3.7 on CPU. Synthetic geometry and disparity errors. No physical ZED 2, learned detector, robot or Jetson measurement.

## Can depth guide the pinch?

On a fresh seed, the rule based on rim shape placed **150 of 224** new plates versus **38 of 224** with the original pinch. It retained every baseline success in this sample. The original proxy scored 32/32 with both. The two shallow, wide profiles still failed every time. Lost grip accounts for 56 of those 64 failures.

| Profile | Original | Always 8 mm farther in | Select by rim drop |
|---|---:|---:|---:|
| Raised side | 32 | 10 | 32 |
| Dessert | 0 | 32 | 32 |
| Picnic | 6 | 32 | 32 |
| Opal glass | 0 | 0 | 0 |
| Porcelain | 0 | 0 | 0 |
| Stoneware | 0 | 28 | 28 |
| Deep pasta | 0 | 26 | 26 |
| **Total** | **38** | **128** | **150** |

The selector measures how far the surface drops from the outer lip to a band 10–14 mm inward. A drop of 10 mm or more keeps the original 3 mm inset. Otherwise each hand moves 8 mm farther in. Selection uses only the simulated 1080p points. Both alternatives run on identical fresh states, and the selector is scored from its chosen trajectory. Matched open-jaw controls had zero sustained lifts and zero placements across all 256 scenes including the proxy.

Seed 981210 varies pose, mass and friction on the same eight shapes. It tests a rule suggested by the earlier runs. Unseen shapes, real stereo, and real grasp reliability remain untested. The rule is experimental and the default controller is unchanged.

[Selector trials](selector.csv) · [Selector script](selector.py) · [Discovery run, seed 981208](discovery/README.md) · [Simulator source](https://github.com/rickyegl/Fri2-Research/tree/6a78dd7615fd82726916318bde01b3c5bb51a74a/train/plates)

To reproduce the follow-up, download selector.py into the source checkout, install the simulation dependencies and run `PYTHONPATH=. OPENBLAS_NUM_THREADS=1 python selector.py`.

![Model surfaces and fitted depth profiles](profiles.png)

Each depth trace shows the median visible surface in 2 mm radial bins in one scene, aligned to its own estimated rim. A top view misses the underside. [Plot script](plot.py)

## Controlled comparisons on seed 981209

Each cell counts successful transfers in 32 matched trials. Seed 981209. The proxy is excluded from the aggregate below.

| Profile | exact | 720p | 1080p | damaged | adaptive | inset4 | inset8 | open | adaptive_open | inset4_open | inset8_open |
|---|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|
| proxy | 32 | 32 | 32 | 32 | 32 | 31 | 0 | 0 | 0 | 0 | 0 |
| raised_side | 32 | 32 | 32 | 32 | 32 | 32 | 8 | 0 | 0 | 0 | 0 |
| dessert | 0 | 0 | 0 | 6 | 0 | 3 | 31 | 0 | 0 | 0 | 0 |
| picnic | 8 | 6 | 4 | 32 | 13 | 32 | 32 | 0 | 0 | 0 | 0 |
| opal_glass | 0 | 0 | 0 | 0 | 0 | 0 | 0 | 0 | 0 | 0 | 0 |
| porcelain | 0 | 0 | 0 | 0 | 0 | 0 | 0 | 0 | 0 | 0 | 0 |
| stoneware | 0 | 0 | 0 | 15 | 0 | 13 | 27 | 0 | 0 | 0 | 0 |
| deep_pasta | 0 | 0 | 0 | 17 | 0 | 18 | 29 | 0 | 0 | 0 | 0 |

## Seven new profiles

| Mode | Placed | Sustained lift | Outcomes |
|---|---:|---:|---|
| exact | 40/224 | 40 | 31 collision, 28 lost_grip, 125 no_lift, 40 success |
| 720p | 38/224 | 38 | 31 collision, 13 lost_grip, 142 no_lift, 38 success |
| 1080p | 36/224 | 36 | 30 collision, 18 lost_grip, 140 no_lift, 36 success |
| damaged | 102/224 | 105 | 33 collision, 63 lost_grip, 25 no_lift, 1 premature_release, 102 success |
| adaptive | 45/224 | 47 | 19 collision, 5 lost_grip, 155 no_lift, 45 success |
| inset4 | 98/224 | 102 | 37 collision, 56 lost_grip, 31 no_lift, 2 premature_release, 98 success |
| inset8 | 127/224 | 160 | 2 collision, 57 lost_grip, 5 no_lift, 33 premature_release, 127 success |
| open | 0/224 | 0 | 6 collision, 218 no_lift |
| adaptive_open | 0/224 | 0 | 224 no_lift |
| inset4_open | 0/224 | 0 | 7 collision, 217 no_lift |
| inset8_open | 0/224 | 0 | 6 collision, 218 no_lift |

### Absolute error in mm, median / 95th percentile

| Depth | Center | Diameter | Rim above table | Rim above well |
|---|---:|---:|---:|---:|
| 720p | 1.36 / 2.55 | 0.44 / 1.34 | 1.41 / 3.19 | 0.51 / 1.25 |
| 1080p | 1.37 / 2.46 | 0.79 / 1.34 | 1.10 / 2.49 | 0.31 / 0.70 |
| damaged | 2.15 / 4.06 | 8.43 / 9.96 | 1.56 / 4.12 | 0.97 / 3.21 |

### Paired placement changes on the seven new profiles

- exact to 1080p gained 0 and lost 4.
- 720p to 1080p gained 0 and lost 2.
- 1080p to damaged gained 66 and lost 0.
- 1080p to adaptive gained 9 and lost 0.
- 1080p to inset4 gained 62 and lost 0.
- 1080p to inset8 gained 115 and lost 24.

Exact uses true center and diameter. The first four modes use a fixed tip height. Damaged removes edge data at 1080p. Adaptive sets tip height from the 1080p estimate. Inset4 and inset8 shift both pinches 4 or 8 mm inward at 1080p with the original tip height. Open controls keep both grippers commanded open. Errors include fitted scenes only.

[Methods and reproduction](https://github.com/rickyegl/Fri2-Research/blob/main/docs/plates.md) · [Summary](summary.json) · [Trial data](trials.csv)
