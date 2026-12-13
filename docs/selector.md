# Selecting a tool grasp with parallel MuJoCo forecasts

[Results and paired ledgers](../sim/results/selector/README.md) · [Original comparison](graspgenx.md) · [Gazebo benchmark](gazebo.md)

The experimental selector handles the pinned scissors and adjustable wrench. Other labels retain Fri2's analytical controller. No physical robot driver or production default is changed.

## Information boundary

The planner receives a segmented stereo point cloud, object label, goal and source side. It looks up a known CAD mesh, inertia and mass for the label. It fits the projected outline using both signs of the principal axis, then compares an estimated stereo view with the observed one to correct bias from occluded edges. This is a known-model task with perfect masks. The simulator's randomized body pose, friction draw, contact identities and outcomes never enter selection. The two-hand scene and table dimensions are known.

## Candidate evaluation

1. Each source gripper gets 100 GraspGen-X proposals, including when the earlier controller chose two hands or blocked the request. In analytical mode the candidate pool excludes the network entirely. The benchmark still reads cached proposals to reproduce the reference.
2. Project approaches within 30 degrees of vertical. Search a second set of wrist angles and contact positions around the fitted center of mass. Require lateral clearance and visible support under both halves of the pads. Penalize sloped edges and distance to the estimated center of mass. For right-side scissors, also try the wider left hand.
3. Keep up to four distinct poses. Test them concurrently in native MuJoCo with separate data for each rollout. One scene uses the fitted pose at friction 0.72. Two shift the estimate 2 mm in opposite directions along local Y at friction 0.45 and 1.05. Reject any candidate with a predicted collision or fewer than two verified placements in the three forecasts.
4. Try the fast trajectory first. If none passes all three forecasts, compare the original timing as well. Rank by placement count, then worst-case duration, then geometric cost. The optional level preference breaks equal-count, equal-time ties using median peak tilt during hold and carry before considering cost. If nothing qualifies, charge a full standard cycle and count a miss.
5. Execute once in the scored scene. Prior to lifting, require sustained opposing slide effort of at least 1 N on each finger with a stable nonempty gap at two readings 10 ms apart. Allow bounded closure corrections. These are simulated independent slide signals. A single motor current on real hardware cannot indicate both pad loads individually. Continue scoring the normal lift, hold, carry, release and settling requirements. Replay each executed trajectory without squeeze.

## Reproduction

Use Linux, Python 3.12, a C compiler and the [pinned setup](graspgenx.md). The analytical planner alone needs the Gazebo requirements and Pillow. Reproducing both reference and candidate also requires the original GraspGen-X installation and weights.

```bash
export PYTHONPATH="$PWD/local/GraspGenX:${PYTHONPATH:-}"
export OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1 MKL_NUM_THREADS=1
python -m train.gazebo.assets --workers 4
python -m unittest train.gazebo.selector_checks train.gazebo.ggx_checks train.gazebo.checks
python -m train.gazebo.bench --seed 984211 --cases 16 --workers 3 --out local/selector-reference
for split in dev test replay; do
  seed=984211
  cases=16
  if [[ "$split" == test ]]; then seed=984957; cases=32; fi
  if [[ "$split" == replay ]]; then seed=984923; cases=32; fi
  python -m train.gazebo.ggx_proposals --weights local/weights --source-hand --workers 5 \
    --seed "$seed" --cases "$cases" --out local/selector-"$split" \
    --only ycb_037_scissors ycb_042_adjustable_wrench
  for mode in sel geo level; do
    if [[ "$mode$split" == georeplay ]]; then continue; fi
    args=()
    workers=6
    if [[ "$mode" == geo ]]; then args+=(--analytical); fi
    if [[ "$mode" == level ]]; then args+=(--prefer-level); fi
    if [[ "$mode$split" == seltest || "$split" == replay ]]; then workers=4; fi
    out="local/$mode$split"
    python -m train.gazebo.selector_bench --seed "$seed" --cases "$cases" --workers "$workers" \
      --cache local/selector-"$split" --out "$out" "${args[@]}"
    if [[ "$split" == dev ]]; then
      python -m train.gazebo.selector_report --rerun local/selector-reference --experiment "$out"
    fi
  done
done
python -m train.gazebo.selector_drops --cache local/selector-test --seed 984957 --result local/seltest
```

For live simulation, construct `train.gazebo.selection.Selector(lib, executor)` with the native recorder path and a thread pool. Pass `weights=Path('local/weights')` to add neural proposals. Call `plan(obs, xyz, j, seed, index)` and inspect the returned motion and diagnostics. An absent motion means rejection. Otherwise unpack `moves, clock` and use the returned clock with `bench.execute`. Enable feedback for an active tool grasp, never for a no-squeeze replay.

## L4 follow-up

From a clean checkout with a signed-in Colab CLI, `bash train/selector.sh` requests an L4 and downloads a results ZIP. The job uses CUDA for neural inference. Candidate simulations stay on parallel native CPU MuJoCo because the prior Warp comparison failed contact parity. The launcher records progress every ten seconds and checks completion, revision and request count. The L4 job has not been run here.

## Grip feedback experiment

[Paired results and failures](../sim/results/grip-feedback/README.md)

For a simulated tool grasp, pass `feedback=True, grip_mode='lift'` to `bench.execute` with the clock returned by the selector. Omitting `grip_mode` preserves the published pickup check. The experiment freezes selection and changes execution only. Each scored variant receives a fresh MuJoCo data instance. The shared no-squeeze trajectory runs with feedback off.

After pickup confirmation, `lift` samples both simulated slide actuator forces every 10 ms through lift, hold, carry and lowering. The `lower` variant starts at lowering. Both use the weaker opposing load to adjust the common finger command toward 30 N per slide. A reading below 1 N freezes the correction for that sample. The change is limited to 0.5 mm per finger per sample, 6 mm total inward adjustment including pickup, and a minimum commanded half-gap of 1.5 mm. The controller unwinds the correction smoothly during release. The `fixed` comparison ramps in an extra 2.25 mm per finger from lift under the same travel limits.

The 30 N target is specific to the simulated 32 N actuators. Real gripper current needs separate calibration and cannot directly measure each contact. The controller has no access to object tilt, pose, contact flags, friction or score. The ledger records samples below 1 N as `low_samples` and peak additional correction in millimetres as `peak_mm`.

Run the fresh analytical comparison after preparing the pinned Gazebo assets and installing Pillow. To repeat the four older comparisons, first generate the proposal caches in the reproduction section above.

```bash
python -m unittest train.gazebo.grip_checks
python -m train.gazebo.grip_bench --seed 985073 --cases 64 --out local/feedback/geonew
for split in dev test; do
  seed=984211
  cases=16
  if [[ "$split" == test ]]; then seed=984957; cases=32; fi
  for mode in geo sel; do
    args=()
    if [[ "$mode" == sel ]]; then args+=(--cache "local/selector-$split"); fi
    python -m train.gazebo.grip_bench --seed "$seed" --cases "$cases" \
      --reference "sim/results/selector/$mode$split" --out "local/feedback/$mode$split" "${args[@]}"
  done
done
```
