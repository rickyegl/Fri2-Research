# Grip feedback through lowering

[Selector benchmark](../selector/) · [Reproduction](../../../docs/selector.md#grip-feedback-experiment)

**Start feedback at lift for further simulation trials.** On fresh poses the controller recovered seven placements and lost two compared with the published analytical selector. Most of the gain also appeared with a fixed increase in squeeze. Keep both variants experimental.

## Fresh poses

Seed 985073 covers 64 poses each of the known scissors and adjustable wrench. The selector used analytical candidates and the same three forecast scenes as before. Each policy used exactly the same selected wrist motion, hand and clock for each request. The only change was how the fingers closed after pickup confirmation. All four policies counted one rejected request as a miss.

| Grip control | Placed / 128 | Gained / lost vs pickup | Early releases | Lost grips | Collisions | Placements / simulated min |
| --- | ---: | ---: | ---: | ---: | ---: | ---: |
| Pickup check only | 109 | — | 11 | 2 | 0 | 13.80 |
| Fixed extra squeeze from lift | 113 | 5 / 1 | 7 | 3 | 0 | 14.31 |
| Feedback from lowering | 110 | 2 / 1 | 9 | 2 | 0 | 13.93 |
| Feedback from lift | 114 | 7 / 2 | 6 | 3 | 0 | 14.44 |

[All paired trials](geonew/trials.csv) · [Counts by tool](geonew/summary.json)

Feedback from lift placed 53 scissors and 61 wrenches. Its two regressions were scissors scene 6 (early release) and scene 12 (outside target). Compared directly with fixed squeeze, feedback from lift won two cases and lost one. Three differing results offer little evidence of a reliable advantage. Six early releases, three lost grips, three failures to lift, one placement outside the target and one rejection remain.

All four runs charged 473.84 simulated seconds each. This counts commanded motion, extra pickup checks and a full cycle for a rejection. It excludes computation. None of the 127 executed no-squeeze controls lifted or placed an object.

## Replays of previous splits

These splits informed development, including the force target. They measure repeatability on the earlier problem cases. Mixed selection includes 100 GraspGen-X proposals alongside analytical candidates. Rows for the same seed share poses.

| Seed | Selector | Requests | Pickup only | Fixed | From lowering | From lift |
| --- | --- | ---: | ---: | ---: | ---: | ---: |
| 984211 | [Analytical](geodev/trials.csv) | 32 | 26 | 28 | 28 | 28 |
| 984211 | [Mixed](seldev/trials.csv) | 32 | 27 | 29 | 29 | 29 |
| 984957 | [Analytical](geotest/trials.csv) | 64 | 47 | 52 | 50 | 52 |
| 984957 | [Mixed](seltest/trials.csv) | 64 | 48 | 53 | 51 | 53 |

All four pickup and open-control replays matched the published outcomes, lifts, hands and collisions. No collision, open lift or open placement occurred. On the 64 mixed poses, feedback from lift reduced early releases from 11 to four while lost grips rose from two to five. Counting placements captures both effects.

The tests used native CPU MuJoCo 3.3.7 with segmented simulated stereo and known CAD models. Only these two labels were evaluated. No hardware calibration, GPU speed test or new full 79-model run was performed.
