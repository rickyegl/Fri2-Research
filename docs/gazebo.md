# Transfer tests on the virtual league's Gazebo assets

The [official 2021 Virtual RoboCup@Home OPL environment](https://github.com/RoboCupAtHome/Simulation-OPL-TiaGO/tree/04edfdf29624e846a70b79671d43abd254a4b5e5/src) pins [tmc_wrs_gazebo at 777adea](https://github.com/hsr-project/tmc_wrs_gazebo/tree/777adea0028bb302f058f72911313ff61a1c2395/tmc_wrs_gazebo_worlds/models).
This experiment uses all 79 YCB model folders in that dependency. It makes no claim that all 79 were used in competition. The physical [Incheon 2026 known objects](https://github.com/RoboCupAtHome/Incheon2026/blob/main/objects/objects.md) are a separate list.

## Reproduce on a CPU

Use Linux, Python 3.12, Git and a C compiler. Run from the repository root. The first command after installation downloads a sparse checkout, verifies the Git revision and converts the models locally. Keep all checkout, cache and output files under the ignored local directory.

```bash
python -m pip install -r train/gazebo/requirements.txt
export OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1
python -m train.gazebo.assets --workers 4
python -m unittest -v train.gazebo.checks
python -m train.gazebo.bench --seed 984211 --cases 16 --workers 4 --out local/gazebo-test
python -m train.gazebo.bench --seed 984213 --cases 32 --workers 3 \
  --only ycb_024_bowl ycb_029_plate ycb_053_mini_soccer_ball --out local/gazebo-extra
```

Each run writes `trials.csv` and `summary.json` locally. Use a different output directory per run. Use `--overhead` to disable the new two-arm side entry, or `--previous` to reproduce the older controller from before the cross-section search. To reproduce the original dish ablation, use `--baseline`. That switch fixes the finger tip height at 8 mm on dishes, uses the original radial fit, pinches both kinds of rim and chooses the gripper by projected width alone. Any sustained lift or successful placement in a no-squeeze control exits with an error after saving the diagnostics. The report counts collisions during these controls separately in `open_collisions`. A control still follows the carry and lowering path even if the object remains at pickup. This can cause contact when the object overlaps the destination. Check misses and collisions separately. Passing the lift control alone does not establish a perfect run.

## What is measured

- Each request gets one attempt in its own dual xArm 6 scene. Even and odd indices alternate source side. Starts, destinations, yaw, friction and stereo noise vary by seed and index. A small distractor stays across the table. The policy knows the category, mask, side and goal. It estimates geometry and pose from a single simulated ZED 2 style 1080p stereo frame with disparity noise, calibration error and missing returns. The fixed crop can truncate large objects.
- Deep rims get a two-hand pinch with the tips 12 mm below the observed lip, subject to 8 mm of table clearance. On shallow slopes, a circle fitted to the visible outer boundary sets the spacing of an opposing exterior clamp. A single-hand candidate for an oversized round object also has to clear its measured height. Other objects use the existing vertical grasps or a two-arm clamp.
- For selected utensils, tools and the banana, the planner estimates the width across the middle of the object from points within a 30 mm band. This captures the part between the pads when a wider head or curved end would keep the jaws too far apart. The gripper carries the same XY offset at pickup and release so the destination still refers to the object. Sparse observations, sections outside the jaw span and infeasible arm poses fall back to the previous plan before motion begins. A banana section narrower than half the whole-outline width also uses the previous plan to avoid pinching the raised curve.
- The native MuJoCo recorder follows the free body through lift, hold, carry, release and settling. A rim grasp requires all four pads, a clamp requires the assigned outside pad of each hand and a single grasp requires both pads. The existing score requires 90 mm of lift, at least 90% qualifying contact during hold and carry, and 250 ms stable on the table within 35 mm of the destination. Collision, joint limit, early release and stability checks still apply. Each reachable motion gets a separate matched trial with squeeze disabled.
- Correct transfers per simulated minute divide first-attempt placements by all requested cycles, each charged 4.66 seconds including blocked requests. Controls are outside the denominator. This measures isolated manipulation. It excludes robot travel between scenes, image capture, inference and planning latency. It cannot predict Xavier throughput, full challenge points or a physical success rate.

## Two-arm side entry

The Gazebo planner uses opposing exterior pads for the nine-hole peg board, colored wood blocks A, sugar box and skillet. Both wrists point down. The arms start on opposite sides at pickup height and move horizontally toward the object. The first 20 mm of motion leaves 12 mm of nominal clearance on each side. During closure the arms move inward together. The commanded jaw opening stays at 60 mm for the skillet, 70 mm for the sugar box and 80 mm for the board and blocks unless the optional effort check adds a correction. The CSV strategy remains `clamp`, with contacts required on L0 and R1.

This extends the [opposed motion experiment](https://github.com/rickyegl/Fri2-Research/blob/993029d/train/gazebo/lateral.py) with a measured span and contact location. For the board and blocks, the planner fits a rectangle to the noisy stereo points and shifts both pads along the chosen edges toward the centroid of the top 8 mm of visible surface. The shift is capped at half a pad width (14 mm) and follows the object through placement. This helps balance an asymmetric top surface. A partial view can bias the estimate.

For the board and blocks the planner tries the face normal closest to the line between the bases first, then the perpendicular pair.

### Sugar box

A single hand can lift `ycb_004_sugar_box` across its narrow dimension and still let it tip during carry. The two-arm planner fits an upright rectangle to the stereo cloud and presses on the short ends, using the measured long dimension for pad spacing. It accepts widths of 30–60 mm, lengths of 80–105 mm and heights of 160–190 mm, with strict bounds. The planner uses the known label and assumes an upright box.

The finger tips start 90 mm above the table. Each arm commands 12 mm of travel past nominal first contact, with compliance in the simulated actuators. Both arms lift 145 mm. After release the hands rise 110 mm in place. This avoids sweeping an unused finger sideways through a box left at pickup in a no-squeeze control. Reach and arm clearance can rule out this end grasp at some positions and orientations. Use `--overhead` to compare the original single-hand grasp on identical scenes.

### Skillet

A rectangle around both the handle and the pan can put one pad in empty space. For `ycb_027_skillet`, the planner fits the low silhouette below 54 mm to a circle with a nominal radius of 132 mm. It requires rim points around the center and estimates handle direction from the raised points beyond a 160 mm radius. A missing handle, a broad scatter of handle points or a rim seen only on one side of the center blocks the attempt.

The planner rotates two model-specific offsets with the observed handle. One maps the requested object destination to the pan center. The other estimates the center of mass so the line between the pads can pass through the estimated load. The grip uses a nominal 261 mm contact span and tries up to five diagonal orientations relative to the handle. These assumptions come from the pinned skillet geometry and inertia. They require a known upright, empty skillet with the correct label and segmentation. They do not generalize to arbitrary cookware or contents.

### Clearance and comparison

For all four objects, the planner checks reach and samples both inter-arm and same-arm clearance every 20 ms on the active and no-squeeze paths. It selects the first feasible pair before execution, without consulting the simulated outcome. Missing evidence or no feasible angle counts as a miss. There is no simulated retry. This screen cannot guarantee clearance during loaded motion. The side approach assumes clear space beside the object at the start of the cycle and excludes travel into that starting pose.

Compare the two approaches on matching scenes with the pinned cache installed.

```bash
models=(ycb_004_sugar_box ycb_070-a_colored_wood_blocks ycb_071_nine_hole_peg_test ycb_027_skillet)
python -m train.gazebo.bench --seed 987431 --cases 32 --only "${models[@]}" --overhead --out local/overhead-test
python -m train.gazebo.bench --seed 987431 --cases 32 --only "${models[@]}" --out local/opposed-test
```

## Pinching the mug wall with one arm

A rectangle around the entire mug includes the handle. That can shift a grasp away from the wall or put a finger too deep into the tapered base. For the known upright, empty `ycb_025_mug`, the planner fits a circle to the outer edge of the top 6 mm of stereo returns. It requires a measured radius between 42 and 50 mm and rim coverage with no angular gap above 90 degrees. Points beyond a 52 mm radius indicate handle direction. A missing or ambiguous handle or an incomplete fit counts as a `no_fit` miss.

The source arm pinches the opposite wall at a nominal radius of 34 mm with its fingertips 35 mm above the table. The curved, tapered section between the simulated pads has an effective width of about 26 mm. The planner starts with a 49 mm opening to clear the inner taper and commands a 3 mm gap during closure. Contact limits actual closure. The no-squeeze control keeps the 49 mm opening throughout the same trajectory. The planner estimates the model origin 12 mm from the rim center toward the handle and preserves the offset from origin to grip during placement. These dimensions are specific to this mesh. The experiment assumes a known mask and label and leaves the second arm parked.

Compare the original rectangle grasp with the `mug_wall` strategy on matching scenes.

```bash
python -m train.gazebo.bench --only ycb_025_mug --seed 511327 --cases 64 --fixed-angle --out local/mug-outline
python -m train.gazebo.bench --only ycb_025_mug --seed 511327 --cases 64 --out local/mug-wall
```

## Choosing the wrist angle from opposite edges

The power drill, extra-large clamp, Duplo model G, scissors, adjustable wrench and hammer use an additional search before motion. The known model label selects the search and the maximum admissible section width. The search estimates the grasp from the segmented stereo points.

The controller samples wrist yaw within 36 degrees of the fitted box at 4-degree intervals. At each yaw it tests 17 positions at 7 mm spacing around the projected cloud center. Four adjacent 7 mm strips cover one pad. Each strip needs at least 6 mm of measured span. The fit must leave 9 mm of jaw clearance. Empirical width limits of 54 mm for the drill and 75 mm for the clamp steer the search away from broader sections.

The original score adds the variation in each opposing edge position and 0.12 times the distance from the visible cloud center, all in metres. For the drill, the search rejects grips more than 40 mm from the visible center to reduce the tendency to twist. The lowest remaining score wins. The center approximates balance and can be biased by occlusion or uneven mass. If the right gripper cannot span the Duplo section, the planner also checks the wider left gripper with increased fingertip clearance. In the CSV, side identifies the source of the object. The controller offsets the release point by the same amount as the grasp. It falls back to the prior plan when no candidate fits or inverse kinematics fails. Each scene has one physical attempt. The CSV labels this route `edge_pinch`.

To compare matched scenes, use the same seed and a distinct output directory for each mode.

```bash
models=(ycb_035_power_drill ycb_052_extra_large_clamp ycb_073-g_lego_duplo)
python -m train.gazebo.bench --seed 984332 --cases 24 --only "${models[@]}" --fixed-angle --out local/fixed
python -m train.gazebo.bench --seed 984332 --cases 24 --only "${models[@]}" --out local/search
python -m train.gazebo.bench --seed 984332 --cases 24 --only "${models[@]}" --effort --out local/search-effort
```

## Checking the closing gap on tools

The single-hand planner normally commands a final gap 23 mm below the estimated width with a 0.5 mm floor. A wide head or handle can inflate that estimate enough to leave the fingers clear of the shaft. The scissors, adjustable wrench and hammer now use the opposing-edge search with a 55 mm section limit. For the heavier wrench and hammer the distance penalty has weight 1.0. For the wrench, the search center shifts half a pad width toward the end favored by the observed point centroid. This approximates the heavier head using the known category and the visible outline. Occlusion can bias the estimate. The planner uses the same section offset for pickup and placement.

Compare the original whole-object plans with the new section plans on these three models. Both commands execute separate no-squeeze controls and count rejected requests.

```bash
tools=(ycb_037_scissors ycb_042_adjustable_wrench ycb_048_hammer)
python -m train.gazebo.bench --only "${tools[@]}" --seed 986217 --cases 32 --fixed-angle --out local/tools-outline
python -m train.gazebo.bench --only "${tools[@]}" --seed 986217 --cases 32 --out local/tools-section
```

The Gazebo and side-entry plate CSVs report the final close step, including any extra effort checks. Blocked requests have blank fields.

- `L_command_mm` and `L_gap_mm` give the commanded and measured left jaw opening. The right hand uses the corresponding `R_` fields. Inactive hands are blank. An exterior clamp uses the outer pad on each hand, so its jaw opening differs from the distance between the two contact surfaces.
- `close_required` lists the assigned pads. `close_touching` lists those touching the target at that step, or `none`. A target gap reached without contact can indicate excess opening or a misplaced grasp. One pad can resist closure without securing the object.
- Full contact at the end of closure does not establish a stable hold. Check lift, transport contact, collision and final placement separately. Contact identities come from the simulator and are used only for diagnostics and scoring.

## One-arm side entry on plates

Run the paired simulation with the Gazebo Python requirements installed.

```bash
python -m unittest train.plates.side_checks
python -m train.plates.side --seed 981209 --cases 16 --out local/plate-side.csv
```

The benchmark compares the existing two-arm clamp or rim pinch against an inclined one-arm pinch across the eight plate profiles in `train/plates/shapes.py`. Both routes use the same noisy 1080p depth observation, start pose, goal and friction. The side entry reads rim thickness from the profile as a known geometry prior. The overhead depth image can supply the outline and lip height, while the underside requires separate evidence on hardware.

The side-entry planner checks nominal lower-pad clearance and wrist reach across a fixed set of approach directions. It selects the first eligible pose before the physics rollout. The comparison includes geometrically rejected requests in both the attempt count and the fixed-cycle throughput denominator. Each feasible motion has a matched open control. The ledger records collision pairs, lift height and bilateral contact to distinguish interference from an unsuccessful close. Throughput uses the simulated motion clock. Camera and planning time require a separate measurement.

The wrist solver comes from the [lateral grasp study](https://github.com/rickyegl/Fri2-Research/blob/4ff5ee0/train/gazebo/lateral.py). This experiment uses the standard simulated pads and a plate resting on the table. A different pad geometry, an overhanging rim or a deliberate plate tilt calls for a separate comparison.

## Experimental pre-lift load check

Compare the two commands on the same seed. Each request still has one approach.

```bash
python -m train.gazebo.bench --cases 2 --seed 984317 --out local/reference
python -m train.gazebo.bench --cases 2 --seed 984317 --effort --out local/effort
```

The optional controller reads jaw opening, opening speed and summed slide actuator effort per active gripper. This simulates a single drive per hand. Simulator contact identities and object motion go to the scorer. The controller requires two consecutive readings 10 ms apart with at least 2 N of opposing effort, a gap above 1 mm and absolute gap speed below 35 mm/s on every active hand. These are simulator parameters. The model has no calibrated electrical current or tactile pressure measurement.

An unloaded hand with a slow jaw can move another 1.5 mm per finger in a 40 ms interval. Each finger has 6 mm of additional travel at most, subject to the modeled jaw limits. Pinches close inward. An exterior clamp spreads the jaws so the facing outer surfaces move toward the object. Corrections persist through carry and fade during release. If confirmation fails after at most 320 ms, the episode stops before lift and counts as a miss. The benchmark charges the full cycle plus the extra time even on an abort. Open controls bypass feedback and replay the nominal no-squeeze path.

Check `effort_state`, `max_adjustment_mm` and `extra_steps` in each trial. A ready signal can result from a jam, partial contact or interference. Only the usual contact, lift, transfer and settling tests earn credit. The optional load check leaves grasp selection to the stereo planner.

## Conversion and limitations

The source [YCB attribution and license](https://github.com/hsr-project/tmc_wrs_gazebo/blob/777adea0028bb302f058f72911313ff61a1c2395/tmc_wrs_gazebo_worlds/README.md) credit B. Calli et al., *The YCB Object and Model Set* (2015). The Gazebo conversions are available under [CC BY 4.0](https://creativecommons.org/licenses/by/4.0/).

The importer reads the original collision STL in metres and recenters the SDF center of mass in the same frame. It retains mass and the full inertia tensor. The local manifest records both input hashes, original dimensions and changes in bounding extents. Stereo rays see the original STL triangles. Contact uses convex hulls with V-HACD decomposition for vessels and deeper concavities. The runner rejects a missing or filled bowl, mug, cup or plate cavity and discrepancies over 5 mm at its center. This check cannot validate every edge or wall thickness.

MuJoCo uses the project's contact solver, randomized friction and approximate parallel jaws. Thin surfaces, rigid representations of flexible objects, hand geometry and ideal segmentation limit transfer to hardware. This optional experiment leaves the existing V4, Warp and training paths unchanged.
