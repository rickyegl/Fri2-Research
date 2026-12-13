# Grasp angles from one stereo observation

[Paired results](https://github.com/rickyegl/Fri2-Research/tree/benchmarks/training/stereo-angle) · [Previous depth study](mixed-depth.md) · [V4 motion and geometry](v4.md)

This optional path uses the revised V4 rigid produce models. It keeps the old planner available for paired evaluation. The historical V3, original-shape V4 and dedicated sloped-plate experiments are separate. No neural checkpoint is involved.

## Reproduce

Use Linux, Python 3.12 and a C compiler. From the repository root run

```bash
python -m pip install -r sim/requirements.txt
export OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1
python -m unittest -v train.angle.checks
python -m train.angle.bench --workers 7 --out local/angle
```

Each seed generates 500 two-target scenes. The previous and fitted policies share one synthetic ZED 2 frame per scene and resolution. Both repeat with commanded grip disabled in fresh MuJoCo data. The run writes a CSV per seed, summary.json and README.md before returning a failure if any comparison fails. Use a new output directory for each run. A small run with `--scenes 5` checks the pipeline only.

## Estimation and dispatch

The [stereo assumptions](mixed-depth.md#observation-boundary) remain unchanged. The model fits known templates to visible points from perfect instance masks. It receives the label and destination of each request. Ground truth pose and size are reserved for evaluation. The template family matches the simulation. Departures from that family, real occlusion, errors in recognition and poorly textured or reflective surfaces could all change the result.

- Fit center, free vertical offset, common scale and yaw by robust Gauss–Newton iterations with multiple initial orientations. The solver fits four rounded lobes for peppers, a tapered section profile for lemons and ellipsoids for apples and peaches. It drops high pepper points to reduce stem influence. Other classes keep their existing estimates. Angular errors use the closest equivalent parallel-jaw direction, modulo 180 degrees.
- Check estimated width against the 84 mm right jaw for objects grasped across their full span. When spare width is under 4 mm (6 mm on fruit with a long-to-short axis ratio under 1.03) the scheduler considers the 115 mm left gripper for a serial transfer. It retains the existing two-arm options for wide cans and folded clothing. For folded items too wide for the right jaw, a further candidate rotates the two-arm grip by 90 degrees and uses a 78 mm jaw gap to separate the wrists. Cans under 60 mm wide with a height-to-width ratio above 2.3 receive an extra 3 mm of palm clearance. A local right-hand fallback requires at least 3 mm of total estimated clearance. If no supported path passes, the scene stays in the denominator. This width check covers the nominal grasp axis. It cannot guarantee collision-free motion.
- Send the fitted measurements to both the routing and motion code. The jaw limits, pad geometry, contact solver, gravity, control frequency and scoring thresholds remain unchanged. The previous policy continues to use its original routing.
- Once the first hand has retreated, start the unloaded transition to the next pickup while observing the first object for the last 200 ms of its rest phase. This removes 100 idle simulation ticks per serial scene. Every transition tick still runs with the empty-hand contact checks and both arms' limits. The first object must pass the complete original stability window and remain settled at the end. Parallel scenes have no transition.

For the planner alone, pass two ordered request objects and two already segmented point arrays in table coordinates, in metres. The first request is on the left. Reject a missing estimate before calling the scheduler.

```python
from train.angle.fit import observations
from train.depth.bench import BASE
from train.v4.plan import schedule

_, fitted = observations(requests, [left_xyz, right_xyz])
if any(obj is None for obj in fitted):
    raise ValueError("insufficient stereo support")
moves = schedule(requests, 0, 0, BASE, observations=fitted, guard=True)
```

## How to interpret the results

Seeds 995000 and 996000 were used in development. Seed 997000 exposed an apple estimation error and a can collision in the first implementation. It became a development seed. Seed 998000 exposed early contact on a large apple and informed the larger clearance margin. Seed 999000 uses the same catalog with fresh draws and was reserved for the final comparison. Every physical scene repeats at both resolutions. Each simulated world is counted once when computing movement time, including serial bridges. Sensor capture, registration, fitting, motion planning, navigation and physical reset are excluded. This is not an end-to-end Jetson rate.

The comparison checks every matched attempt for a new collision flag, early pad contact, premature release, lost lift or lost placement. Each seed and resolution must have all placements, no new adverse events, zero sustained lifts and placements in the fitted open controls, and a simulated placement rate at least as high as its paired reference. Existing early contacts are reported in the summary even if unchanged. This is simulation validation only.

## Optional final rest for rolling fruit

[Follow-up trial ledgers](https://github.com/rickyegl/Fri2-Research/tree/benchmarks/training/stereo-settle)

On seed 999000, scene 330, the first object met the stability requirement immediately after release but rocked again during the second transfer. The follow-up keeps both arrival checks and all 500 Hz contact scoring. If the first transfer in a fast serial scene is a fruit, the controller holds the final command after the **second** retreat for the original standard 0.50 s instead of the fast 0.32 s. This adds 90 actual ticks to the scored world, including in the open control. Timing is chosen from the observed category and planned order before execution. Parallel and standard-duration scenes are unaffected.

Run the following command with the dependencies above.

```bash
python -m train.angle.bench --settle --workers 7 --out local/settle
```

The earlier 999000 result remains a development case for this comparison. Seed 1000000 is the fresh evaluation. The previous column uses the pre-fitting depth controller. Compare the earlier and follow-up ledgers on the same IDs to isolate the cost and any outcome changes from the added time. A missed placement fails the strict check even when the reference also misses.
