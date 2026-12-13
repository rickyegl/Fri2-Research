# Testing GraspGen-X with Fri2

The [paired results](../sim/results/graspgenx/README.md) compare simulated first-attempt placements. The reference is Fri2 commit 072f18156e1b44fd8a870852b2abaf435e174c7c. The experiments use native MuJoCo 3.3.7, the existing grippers, the same noisy single-frame 1080p stereo inputs, known labels, perfect instance masks, unchanged timing and a matched no-squeeze control. The reference and candidate see the same request. No training or simulated outcome feeds the grasp selection for a request.

## What the model controls

[NVIDIA GraspGen-X](https://github.com/NVlabs/GraspGenX/tree/16349a5c5d5cea1da6c3b0541d60c8312f0b0db6) runs in eager PyTorch with the [released weights](https://huggingface.co/adithyamurali/GraspGenXModel/tree/7c834043c11a11417e31d6d5ea9355801e40a2c1). Each call produces 100 diffusion proposals with 20 denoising steps and discriminator scores. The code verifies both configurations and weight files. It uses CPU tensors with the upstream sampler directly, bypassing the convenience loader that transfers the model to CUDA.

The input boxes describe Fri2's simulated sliders. Their openings are 115 and 84 mm, halved for the second box. Both are 28 mm wide along the pad and 95 mm deep, centered 82.5 mm ahead of the palm origin. The model closes along local X and approaches along local Z.

Fri2 executes vertical approaches. The adapter sorts by score, rejects tilts over 30 degrees and projects the closing axis and pad center into the table plane. It fits the visible section under the 28 mm pads, clamps tip height for table and palm clearance, permits at most 15 mm of centering correction and requires 4 mm of spare opening. It carries the same horizontal offset through release. It picks the first feasible path before motion, with no simulated retries. The model does not plan the transport, coordinate the two grippers, or sense contact. Confidence scores refer to the original poses. The projection and the downstream controller can also cause failures.

Gazebo retains the reference hand assignment, two-hand grasps and blocked requests. The mixed test keeps both arms on the original parallel schedule. Fewer than 100 points or no feasible pose leaves the original plan in place. Gazebo reuses a reference result only for identical unchanged paths. Both arms are replayed together for each mixed variant. The controls use the same paths with commanded squeeze disabled. Model weights and intermediate proposal caches stay outside Git.

## Reproduce on Linux

Use Python 3.12 and a C compiler. The setup script downloads the pinned code and about 1.7 GB of model data. Review the upstream code and model licenses before use. The experiment loads the inference modules through PYTHONPATH because upstream package metadata pins NumPy 1.26.4 and the simulation uses 2.3.5. The test used CPU Torch 2.15.0. The optional CUDA mode needs a compatible Torch installation and one inference worker.

```bash
python -m pip install torch==2.15.0 --index-url https://download.pytorch.org/whl/cpu
bash train/gazebo/ggx_setup.sh
export PYTHONPATH="$PWD/local/GraspGenX:${PYTHONPATH:-}"
export OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1 MKL_NUM_THREADS=1
python -m train.gazebo.assets --workers 4
python -m unittest -v train.gazebo.ggx_checks train.gazebo.checks
python -m train.gazebo.bench --cases 16 --seed 984211 --out local/ref

# Broad screen, one request from each side for all 79 models.
python -m train.gazebo.ggx_proposals --weights local/weights --out local/ggx --workers 5 --cases 2
python -m train.gazebo.ggx --proposals local/ggx --out local/pair --cases 2

# The first complete permutation of all 30 catalog objects on each arm.
python -m train.gazebo.ggx_mixed --weights local/weights --out local/mix --workers 3 --scenes 30

# Test the two selected labels on the whole Gazebo suite and separately on new poses.
labels=(ycb_037_scissors ycb_042_adjustable_wrench)
python -m train.gazebo.ggx_proposals --weights local/weights --out local/ggx --workers 4 --cases 16 --only "${labels[@]}"
python -m train.gazebo.ggx --proposals local/ggx --out local/selective --cases 16 --use-for "${labels[@]}"
python -m train.gazebo.ggx_proposals --weights local/weights --out local/holdout --workers 4 --cases 32 --seed 984923 --only "${labels[@]}"
python -m train.gazebo.ggx --proposals local/holdout --out local/fresh --cases 32 --seed 984923 --only "${labels[@]}"
```

To extend broad coverage, use 16 cases in both broad Gazebo commands and 500 scenes in the mixed command. Each cache checks the stereo point bytes and assigned hand. Use separate output directories per seed, device and model revision. The elapsed times include model preprocessing, sampling and score retrieval under concurrent CPU load. Exclude duplicate timing fields on control rows. They are not Jetson timings.

## Experimental starting grasps

For the two selected tool labels, the simulation-only planner can run the network directly. Create one planner per process and reuse it. The entry point accepts an observation from the Gazebo perception function, a segmented cloud in metres, the source-side index, the seed and the scene index.

```python
from pathlib import Path
from train.gazebo.ggx_policy import ToolPlanner

planner = ToolPlanner(Path("local/weights"))
moves = planner.plan_pair(obs, xyz, j, seed, index)
```

The two returned moves are the normal grasp and its no-squeeze control. A blocked request returns an empty list. The planner preserves the existing behavior for coordinated approaches, other labels, sparse clouds and unexecutable proposals. The default Fri2 benchmark continues to run without Torch. The extra collisions and measured latency preclude promotion to the default controller.
