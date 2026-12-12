# What can two xArm 6 grippers lift from a depth map?

[Matched trial data and results](https://github.com/rickyegl/Fri2-Research/tree/benchmarks/training/plates-zed2)

Run from the repository root on Linux with Python 3.12 and a C compiler.

```bash
python -m pip install -r sim/requirements.txt
export OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1
python -m unittest -v train.plates.checks
python -m train.plates.bench --seed 981209 --cases 32 --workers 7 --out local/plate-report
```

The CSV contains 32 scenes per profile with 11 paired conditions per scene. Each cycle attempts one shared placement. The aggregate excludes the old cylindrical proxy. The report keeps all failures in the placement denominator and computes depth errors only where a fit exists. The four open controls fail the benchmark if they sustain a lift or place a plate.

## Empty plate models

| Profile | Diameter × height (mm) | Well height (mm) | Nominal mass (g) | Nominal friction |
|---|---:|---:|---:|---:|
| Original proxy | 202 × 21 | 6 | 290 | .78 |
| Raised side | 190 × 22 | 6 | 275 | .76 |
| Dessert | 205 × 17 | 6 | 305 | .68 |
| Picnic | 225 × 18 | 3 | 115 | .56 |
| Opal glass | 250 × 15 | 4 | 360 | .43 |
| Porcelain | 265 × 24 | 6 | 570 | .62 |
| Stoneware | 275 × 26 | 8 | 815 | .74 |
| Deep pasta | 240 × 45 | 7 | 590 | .66 |

These are plausible test dimensions and friction assumptions. No specific retail plate was measured. Each new shape combines a flat disk with 24 convex sectors per sloped or flat band. Diameter spans opposing flats. The disk overlaps the inner seam slightly. All pieces belong to one rigid free body. No attachment, support fixture, foot ring, payload, flex or breakage is modeled. Surface labels affect geometry, mass and friction only. In particular the glass test cannot establish whether stereo matching works on glass.

The seed pairs the initial position, goal, yaw, mass multiplier (0.9–1.1) and friction multiplier (0.8–1.2) across profiles and conditions. Starts alternate between the two work zones. A stationary-at-start free box occupies the opposite zone. The old proxy uses the original collision geometry with this sampling scheme and a world-Y approach. Its score here is separate from the V3 benchmark.

## Measuring shape

A virtual overhead stereo pair sits 0.80 m over the table, centered at (0.385, 0) m. The simulated left and right views look down the table normal with a 120 mm baseline along Y. The [ZED 2 datasheet](https://www.mouser.com/datasheet/2/1520/ZED_2_Datasheet_v1_1-3498705.pdf) and [Stereolabs calibration table](https://support.stereolabs.com/articles/8809264540-what-is-the-camera-focal-length-and-field-of-view) give the nominal geometry. Use the actual rectified intrinsics and calibrated camera-to-table transform on hardware.

| Grid per eye | Typical focal length in pixels | Lateral mm/pixel at table | Depth change for 0.25 px disparity error, first order |
|---|---:|---:|---:|
| 1280 × 720 | 528 | 1.52 | 2.53 mm |
| 1920 × 1080 | 1066 | 0.75 | 1.25 mm |
| 2208 × 1242 | 1066 | 0.75 | 1.25 mm |

For range Z, focal length f in pixels and baseline B, lateral sample pitch is Z/f. Depth is fB/disparity. Small disparity errors propagate as Z²/(fB) times the disparity error. The last column illustrates sensitivity to a chosen error. It gives no hardware accuracy guarantee. The paired benchmark uses 720p and 1080p. 2K has the same nominal scale as 1080p with a wider crop.

1. Cast MuJoCo rays through both views of the resting target. Sample each column on rows approximately 4 mm apart within the work zone. Keep left returns consistent within 3 mm of the projected right depth. This assumes a perfect plate mask and parked arms. Correspondences start from ideal geometry.
2. Add Gaussian disparity bias (0.10 px standard deviation per scene), independent pixel noise (0.25 px), 10% random sample loss and a common 1 mm standard deviation XYZ registration shift. These are sensitivity assumptions. No ZED SDK, RGB detector, motion blur or material-specific optical model is involved.
3. Fit a circle to the outer points of 72 angular sectors, iterating three times. Measure the median height in the outer 3 mm and over the central 35% of the radius. Relief is rim height minus central well height. A single overhead view cannot measure the hidden underside or reliably infer lip thickness. The CSV gives signed errors except for center distance.
4. For the damaged observation, also erase roughly 4 mm around the perimeter and a 60° sector near one grasp. This is a deliberate stress test.

## Contact and comparisons

Each trajectory starts from fresh MuJoCo data at 500 Hz. Both hands pinch along world Y. The baseline uses a tip 8 mm above the table and a pinch center 3 mm inside the edge. The exact control uses true center and diameter. Camera runs use the fitted values. The adaptive variant sets the tip 5 mm below the measured rim, clipped to 8–45 mm above the table. The inset variants retain the original height and shift the pinch centers an extra 4 or 8 mm inward. No tested variant changes the default controller.

Discovery seed 981208 revealed better placements with eroded edges and an underestimated diameter. That motivated the two inward offsets. Seed 981209 tests these hypotheses on new poses and friction draws using the same shape families. The offsets are exploratory and need validation on unseen shapes. The open controls repeat the four 1080p policies with a commanded 29 mm jaw gap.

A successful transfer requires at least 90 mm sustained rise, simultaneous contact by all four pads for at least 90% of hold and carry, no disallowed contact or premature drop, and a released, settled plate within 35 mm of the goal and 15° of upright for at least 250 ms. The scorer checks both arms' joint limits. Each motion takes 4.66 simulated seconds. Camera acquisition, planning, recovery and Jetson runtime are excluded. These results cannot establish real transfers per minute.
