# Training grasp corrections

[Initial experiment](https://github.com/rickyegl/Fri2-Research/tree/benchmarks/training/grip-v1) · [Physics and scoring](physics.md) · [Acceleration checks](warp.md)

This is a simulation-only residual controller for the dual xArm 6 task. It uses the original MuJoCo 3.3.7 physics and scorer. The Warp backend changed previously successful grips, so all transitions and evaluation here use the verified native trace. There is no robot connection or automatic deployment.

## Colab

From a clean checkout on the machine that already has the Colab CLI authenticated, run the following.

```bash
git switch main
git pull --ff-only
git rev-parse HEAD
colab sessions
bash train/grip.sh 10
colab sessions
```

The runner requests a CPU runtime with two simulation workers. It uploads the tracked simulator, native trace and training files, creates a venv, prints heartbeats, runs training, selects corrections on 1,800 validation scenes and tests seed 617038. The argument is the total number of PPO updates. Keep it at 10 for a reproduction. A fresh job starts from demonstrations. No API key belongs in the repo. Check for a remaining fri2-grip session after a disconnect.

Keep the downloaded artifacts/fri2-grip-*.zip private, including on a nonzero exit. The runner checks the revision, hashes, paired inputs, chosen actions and regressions after download. If a stage failed, inspect status.json and the logs. If the comparison failed, retain the original controller. Return a sanitized comparison, source revision and checkpoint hash. Report gains and losses separately. Do not tune the policy on the test scenes.

## Local training

Use Linux, a C compiler and Python 3.12. Run from the repo root. The commands below use seven workers. Reduce this setting on small hosts.

```bash
python3.12 -m venv .venv
source .venv/bin/activate
python -m pip install -r sim/requirements.txt
export OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1
python -m unittest -v train.grip.checks
python -m train.grip.fit --out local/training --updates 10 --workers 7
python -m train.grip.evaluate --checkpoint local/training/checkpoint.json \
  --out local/evaluation --validation-worlds 1800 --seed 617037 --workers 7 --strict
```

To resume or extend a run, use the same training folder, world counts and code. The update count is a cumulative target. Each completed demonstration batch and update is saved atomically.

```bash
python -m train.grip.fit --out local/training --updates 20 --workers 7 --resume
```

To replay an already frozen policy, use a fresh output folder and specify the policy explicitly. This skips all training and model selection.

```bash
python -m train.grip.evaluate --policy local/evaluation/policy.json \
  --seed 617037 --workers 7 --out local/replay --strict
```

## How learning works

Each paired scene contains two simultaneous attempts. Each arm makes one discrete decision per cycle. The actor and critic have one row for each of 30 object labels and two arm identities. The actor chooses the original motion or one of seven small corrections. The maximum lift of the grip point is 23 mm and the largest reduction in squeeze opens the commanded gap by 12 mm. Landing height and release timing can change within the fixed cycle. Gripper motion stays within the nominal opening. There are no hidden attachments or changes to free-body state.

1. Run all eight actions on the same randomized demonstration scenes. For each arm, imitate the highest-rated successful option per scene, with a small near-tie preference for the original motion. Smooth action counts to preserve exploration.
2. Use fresh on-policy native rollouts for clipped categorical PPO. This is a contextual bandit with a terminal reward. Each update fits the critic to returns and applies six full-batch actor updates with a 0.2 clip and entropy regularization. Correct placements receive 1 and sustained lifts 0.1. Costs are 0.70 for collision, 0.45 for premature release, 0.80 for a joint-limit failure and 0.02 for early contact. These training rewards never replace the benchmark score.
3. Increase pose noise from 40 percent to full by update five. Object geometry, position, mass, yaw and friction are randomized. The policy sees the object class and arm. The underlying analytical controller still uses known dimensions and noisy poses. No live visual or tactile feedback is trained.
4. On validation only, compare the deterministic actor to the original by arm and class. Retain a change only if it adds a success or removes a collision without a new adverse event. Recheck the combined choices in shared scenes. On a combined regression, restore the original choices for both arms in the affected pairing and rerun the whole validation set. Repeat until the combined policy passes. Export a small JSON action table.

## Reproducibility and qualification

| Stage | Seed | Default budget |
|---|---:|---:|
| Demonstrations | 810000 | 8 actions x 240 scenes |
| PPO | 810001 onward | 10 updates x 240 scenes |
| Selection | 820000 | CLI default 600 scenes, extended run 1,800 |
| Evaluation | 617036 to 617038 | 500 paired scenes per seed |
| Existing regression sets | 617034 and 617035 | Evaluation only |

The first 10 updates and demonstrations use 4,320 dual-arm scenes and 10,065,600 world steps. Validation and evaluation are separate. The checkpoint records actor logits, critic, training history and a code fingerprint. Simulation settings, scoring thresholds and phase times stay fixed. Every evaluation writes complete original, candidate and open-control ledgers, per-object summaries and comparison.json. Its approximate interval resamples complete 30-scene randomization blocks. All attempts, including the final partial block, count for the headline results.

A strict failure means at least one lost placement or lift, newly observed collision, drop or early contact, invalid candidate state, or open-control placement. The archive and reports remain available on failure. A strict pass can still include failures shared by both controllers. The separate zero_misses flag tests the perfect-run objective. Placements per simulated minute exclude resets and perception. No Xavier or real-arm speed is implied.
