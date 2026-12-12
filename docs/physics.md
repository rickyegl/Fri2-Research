# Dual xArm 6 contact benchmark

[Initial results](../sim/results/617034/) · [Latest Actions report](https://github.com/rickyegl/Fri2-Research/tree/benchmarks/physics) · [Arm data and licensing](../sim/assets/SOURCE.md)

## Colab agent handoff

Run in a clean checkout on the machine with the authenticated Colab CLI. The two worker processes use native MuJoCo on CPU. An L4 allocation is optional and does not accelerate this reference code. The ranker smoke test runs separately.

```bash
git switch main
git pull --ff-only
git rev-parse HEAD
colab sessions
bash train/physics.sh 617034 1000 2
colab sessions
```

The runner creates a fresh session, uploads a tracked snapshot of sim/ and four arguments, installs pinned dependencies in an isolated environment, prints a heartbeat every ten seconds during long subprocesses, runs 500 paired scenes, checks the downloaded ZIP against the request and stops that session on exit. If disconnected, check for a leftover fri2-physics session. Use `FRI2_L4=1 bash train/physics.sh 617034 1000 2` if only an L4 runtime is available. No API keys belong in the repo.

1. Keep the printed `artifacts/fri2-physics-*.zip`. Return the source SHA, sim_sha256, trials_sha256, versions, overall, both_success, by_arm and wall_seconds from summary.json. Compare with [baseline.json](../sim/results/617034/baseline.json). A later documentation commit changes the source SHA without changing the simulation digest. Compare outcomes by (scene, arm) on any ledger mismatch. Floating-point differences can affect contacts.
2. After reproduction, run `bash train/physics.sh 617035 1000 2` for an independent evaluation. Keep evaluation seeds out of training. Retain both archives and report all misses. Do not tune the scorer or remove difficult objects.
3. For a full audit, unzip each archive into a separate fresh folder on the matching revision with the dependencies below and run `python -m scripts.physics_audit FOLDER --attempts 1000`. The audit checks input generation, order, trial hash, simulation digest, recorded success criteria and aggregate counts. It does not independently rerun dynamics.

## Local run

Use Python 3.12 from the checkout root. No display or GPU is needed for scoring. Each command needs a fresh output directory.

```bash
python3.12 -m venv .venv
source .venv/bin/activate
python -m pip install -r sim/requirements.txt
export OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1
python -m unittest -v tests.test_physics
python -m sim.benchmark --seed 617034 --attempts 1000 --workers 2 --out local/paired
python -m scripts.physics_audit local/paired --attempts 1000
python -m sim.benchmark --seed 617034 --attempts 1000 --workers 2 --open-control --out local/open
python -m scripts.physics_audit local/open --attempts 1000
```

Each folder contains README.md, summary.json and trials.jsonl. An interrupted run may leave trials.partial. GitHub Actions runs the paired benchmark on main pushes and daily and publishes audited results under [physics/history](https://github.com/rickyegl/Fri2-Research/tree/benchmarks/physics/history) on the benchmarks branch after the other validation jobs pass.

## Replay or export

Scene indices are zero based. Use the same seed and scene from the ledger. Interactive playback needs a display. On Linux with EGL and ffmpeg, the second command records a video and phase snapshots. Use `--camera top` for an overhead view. The last command exports a portable MJCF model with a start keyframe. Playback uses the controller in sim/control.py.

```bash
mkdir -p local
python -m sim.viewer --seed 617034 --scene 2
MUJOCO_GL=egl python -m sim.viewer --scene 0 --video local/pair.mp4 --rgbd local/rgbd
python -m sim.viewer --scene 2 --export local/mjcf
```

Snapshots include RGB, depth in meters, geometry segmentation, L/R object masks, camera intrinsics and an optical-frame pose in world coordinates.

## What counts

Each scene has two free bodies, two six-axis arms and four sliding fingers. Both arms run concurrently in separate lanes. The open-loop controller uses a vertical wrist, inverse kinematics and smooth position targets. It starts over the objects. All transfers rely on simulated friction and contact. No attachment constraints, object pose commands, retries or skipped attempts are used.

Each hand gets a separate shuffled permutation of 30 object classes per 30 scenes. Start and target positions and yaw vary. Uniform scale ranges from 94 to 106 percent, mass from 75 to 125 percent, and sliding friction from 0.42 to 1.12. The controller receives known dimensions and perturbed poses with Gaussian noise of 2.5 mm per horizontal axis and 0.055 rad in yaw.

- A sustained lift requires 90 mm of rise throughout hold and carry. Both pads must touch the object without table support for at least 90 percent of those 0.98 seconds.
- During lowering and release, losing bilateral contact for over 20 ms while above 20 mm of rise fails the transfer.
- For the final 250 ms the object must be supported only by the table, centered within 35 mm of the goal, tilted at most 15 degrees and moving at most 30 mm/s and 0.4 rad/s.
- Unexpected contacts, including palm strikes, joint range excursions over 0.01 rad and numerical instability invalidate success. Early finger touches are diagnostic. Each miss has one primary reason and may have multiple flags.
- Report placements over all attempts and scenes where both succeeded. The clean-pair rate credits two placements for each fully successful scene over all simulated time. A zero-miss run requires every placement to pass. The reported interval uses paired scene totals and is approximate under stratified sampling.

## Scope

The arms use UFACTORY geometry, inertias and joint limits. The 510 mm base spacing, 115 mm left and 84 mm right parallel jaws, servos, gravity compensation and rigid objects are assumptions. Folded clothing is represented by blocks. No cloth, fluid, clutter, perception latency, mobile base, handoffs or shared loads are modeled. The fixed 4.66 s cycle excludes home approach and resets. Peak joint speeds are logged without enforcing hardware speed limits. These timings cannot predict real xArm or Jetson performance. This is a simulation-only reference, separate from the robot execution path.
