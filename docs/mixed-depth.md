# Mixed-object depth sensitivity

[Results and attempt ledgers](https://github.com/rickyegl/Fri2-Research/tree/benchmarks/training/mixed-depth) · [Plate depth assumptions](plates.md) · [V4](v4.md)

Can the earlier policies still place objects when the planner has to infer size and pose? These CPU simulations replace the pose and size inputs. They preserve the two-arm physics, jaws, timing, route options, contact criteria and success thresholds. No policy is trained here.

## Reproduce

Run in the repository root on Linux with Python 3.12 and a C compiler.

```bash
python -m pip install -r sim/requirements.txt
export OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1
python -m unittest -v train.depth.checks
python -m train.depth.bench --workers 7 --out local/mixed-depth
```

A nonzero exit after writing the ledgers is expected if an open control lifts or places an item. Preserve this failure. To inspect it separately run the following command after the benchmark.

```bash
python -m train.depth.contact local/mixed-depth
```

For open controls in parallel motion the diagnostic replays the commanded path and measures actual gap, minimum rise and the fraction of hold and carry with simultaneous two-pad contact and no table support. It records serial events without assigning the object to one hand. Joint limits in the model are soft. At the 84 mm right-hand opening, an oversized item can wedge between both pads and push the gap beyond its nominal limit. Open controls suppress commanded closure. They do not remove the fingers or change collisions.

## Matched trials

- Seed 617034 replays the 500 original scenes with fixed 4.66 s parallel motion. It uses the original single-contact configuration.
- Seeds 995000 and 996000 each replay 500 scenes using V3 parallel motion on original geometry, V4 routing on original geometry, and V4 routing with revised peppers and lemons. These variants use the V4 multiple-contact setting. Both V4 variants retain fast timing except for right-side fruit. The public action table stays at its defaults.
- Each scene has two targets. Prior, 1080p and 720p use identical initial states. Each camera run has a separate grip-disabled control using the same estimates. Missing fits block both requests and keep them in the denominator. The benchmark checks historical placement totals on full runs and fails if a control is missing or lifts or places an object.
- The CSV files record seed, scene, source arm, target label, outcomes, interference, early contacts, drop flags, strategy, elapsed ticks and fit errors. Center error is a distance. Width and height errors are signed. A world tick lasts 2 ms and counts once per pair. The paired changes file lists gains and losses by attempt. The two fresh camera conditions use the same scenarios, so their counts cannot be pooled as independent observations.

## Observation boundary

The historical prior supplies the exact randomized dimensions and true pose with synthetic offsets. Selected policies average 16 detections. The depth runs replace both initial and refined observations with the same stereo frame. The planner gets the item name and goal plus estimates of center, yaw and size. It does not get simulator poses, true dimensions or the previous noisy detection. Labels and perfect instance masks are assumed. No camera SDK, sensor hardware, learned segmentation, reflective material response or Jetson timing is involved.

The virtual ZED 2 uses the [plate study's calibrated geometry assumptions](plates.md#measuring-shape) at 0.80 m. Target-only ray casts use an expanded work zone for tall objects. Both hands share camera registration and disparity bias. The items have separate per-pixel noise and dropout. Sparse stereo samples are taken along rows roughly 4 mm apart. Shape fitting assumes an upright object resting on the table. Catalog aspect ratios are known, and a common size multiplier is estimated and bounded between 0.90 and 1.10.

- Boxes, folded fabric proxies and utensils use the upper surface and a fitted oriented rectangle.
- Cylinders and bottles use the visible top or cap. Plates, bowls and cups use the upper ring and its 12-fold radial pattern.
- Produce uses the projected outline near the nominal equator and principal axes for elongated shapes. Circular or nearly circular shapes use a canonical direction. Symmetric items can therefore approach at a different wrist angle from a prior that knows yaw.

The result measures the combined change in pose, dimension, symmetry handling and detection count. It cannot isolate stereo accuracy alone. All rates use simulated task time, excluding image capture, computation and physical setup. These are empty-table, rigid-object tests with no occluding clutter.
