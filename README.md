# Fri2 Research

RoboCup@Home manipulation research for up to two UFACTORY xArm 6 arms and a Jetson AGX Xavier. The objective is verified, first-attempt placements per minute over complete tasks. The system counts misses and unfinished work.

## Coordinate both arms in one persistent scene

[Fit produce shape and check jaw clearance](docs/angle.md) · [Stereo angle results](https://github.com/rickyegl/Fri2-Research/tree/benchmarks/training/stereo-angle) · [Final rest experiment](https://github.com/rickyegl/Fri2-Research/tree/benchmarks/training/stereo-settle)

[Single-frame stereo on earlier benchmarks](docs/mixed-depth.md) · [Paired results](https://github.com/rickyegl/Fri2-Research/tree/benchmarks/training/mixed-depth)

[Run the native V4 benchmark](docs/v4.md) · [Colab agent instructions](docs/v4.md#colab-agent) · [Paired reports](https://github.com/rickyegl/Fri2-Research/tree/benchmarks/training/whole-scene-v4)

V4 assigns both requests to parallel or sequential grasps and counts the transition time. Six matched runs isolate the effects of motion, produce geometry and disabling the grip.

## Test the virtual league’s Gazebo objects

[Run first-attempt transfers on 79 pinned YCB models](docs/gazebo.md) with simulated stereo, hollow collision geometry and matched no-squeeze controls.

[Compare GraspGen-X and analytical grasps with MuJoCo forecasts](docs/selector.md) · [Paired selector results](sim/results/selector/README.md) · [Grip feedback results](sim/results/grip-feedback/README.md)

[Can better grasp ranking reach 95%?](docs/oracle.md) · [Oracle results](sim/results/oracle/README.md)

[Side approaches, two-arm clamps and wider tool selection](sim/results/lateral/README.md)

[Contact stability audit](sim/results/contact/README.md) · [Two-arm approaches for rounded objects](sim/results/round/README.md)

## Test coordinated plate grasps and placement

[Plate profiles and simulated ZED 2 depth](docs/plates.md) · [Paired placement report](https://github.com/rickyegl/Fri2-Research/tree/benchmarks/training/plates-zed2)

[Two-arm plate grasp, contact controls and mixed-object evaluation](docs/v3.md) · [V3 benchmarks](https://github.com/rickyegl/Fri2-Research/tree/benchmarks/training/manipulation-v3)

The plate task uses both grippers on one object. The mixed benchmark still scores two independent attempts per scene. Both are simulation experiments.

## Train the 50 Hz grip controller

[Closed-loop PPO and Colab resumption](docs/v2.md) · [V2 pilot and contact diagnostics](https://github.com/rickyegl/Fri2-Research/tree/benchmarks/training/closed-loop-v2)

V2 tests continuous grip and path corrections against the frozen v1 controller, a feedback-only variant and an open-jaw control. It uses native CPU physics and simulated sensors.

## Learn grasp corrections

[Training, checkpoints and held-out evaluation](docs/grip.md) · [Colab training command](docs/grip.md#colab) · [Pilot benchmark](https://github.com/rickyegl/Fri2-Research/tree/benchmarks/training/grip-v1)

The simulation-only policy selects bounded corrections to the analytical controller. It runs on the verified native engine. The existing simulator and hardware defaults remain unchanged.

## Dual xArm 6 in MuJoCo

[Accelerated native runner and experimental L4 benchmark](docs/warp.md) · [Colab GPU command](docs/warp.md#colab-agent)

[Run, replay or export the scene](docs/physics.md) · [Colab agent commands](docs/physics.md#colab-agent-handoff) · [Initial results by object](sim/results/617034/) · [Latest physics benchmark](https://github.com/rickyegl/Fri2-Research/tree/benchmarks/physics)

The first 500 paired scenes produced 912 sustained lifts and 678 verified placements in 1,000 attempts. Both arms succeeded in 228 scenes. A matched open-jaw control produced zero verified placements. This is a simulated tabletop baseline using approximate grippers, rigid objects and noisy known poses.

## Start with a CPU replay

Use Python 3.10+ and NumPy. Run from the checkout root.

```bash
python3 -m pip install 'numpy>=1.22'
python3 -m unittest discover -v
python3 -m homebot.replay
python3 -m homebot.replay --fault slip
python3 -m challenge.plan demo
```

The injected fault exits with status 1 after the test lift. The replay uses generated depth and scripted feedback. No dynamics, hardware or benchmark claims are implied. The scheduler uses hypothetical travel times in demo mode.

| Area | Implementation |
|---|---|
| [Challenge](challenge/README.md) | Route optimization over measured single and paired trips, timing budgets and first-pass audit |
| [Objects](challenge/grasps.md) | Trial strategies for the Incheon set and additional cases |
| [Geometry](homebot/grasp.py) | Calibrated depth, oriented footprints, hand selection, tool limits and optional outcome ranker |
| [Execution](homebot/control.py) | Stationary transfers, full-path preflight, target recheck, contact and release checks |
| [Training](train/README.md) | Colab CLI jobs, group-held-out evaluation, CPU inference export |

A run qualifies as clean only when the twelve transfers and seven additional actions finish without a recorded miss, incident or timeout. Only a referee can establish the total score. These targets use the [2026 world rules](https://robocupathome.github.io/RuleBook/rulebook/master.pdf). Confirm the event revision before testing.

## Scope

The replay and training pipeline are research software. There are no trained competition weights or physical performance measurements in this repository. Unseen rigid objects need a mask. Handles, cloth and rims need a contact patch. Large shared loads need dedicated coordinated trajectories. The route optimizer treats each calibrated trip as an indivisible action. A suggested paired route does not certify simultaneous motion.

Keep calibration, camera data, identities, credentials and model artifacts outside Git. Use a separate branch for experimental training changes. Review third-party code, model and dataset licenses before using or redistributing them.

## Robot integration and run metrics

See [commissioning](docs/commissioning.md) for the ROS 2 camera bridge, MoveIt planning client, gripper interfaces and Nav2 recipe runner. Default stationary mode is plan-only. The full-course runner needs externally commissioned station skills, actuator calibration and sensor feedback. The repository does not include a trained perception model, hardware-specific skill servers or a validated autonomous competition run.

```bash
mkdir -p local
python3 -m challenge.run --log local/demo.json
python3 -m challenge.run --miss cup --log local/miss.json
python3 -m challenge.metrics local/demo.json local/miss.json
```

The synthetic timing fixture intentionally illustrates a 421-second timeout. The metric counts elapsed time for every start. Measured and synthetic runs must be analyzed separately.

## Benchmark history

[Latest synthetic benchmark](https://github.com/rickyegl/Fri2-Research/tree/benchmarks) · [Per-run JSON files](https://github.com/rickyegl/Fri2-Research/tree/benchmarks/history) · [Validation runs](https://github.com/rickyegl/Fri2-Research/actions/workflows/check.yml)

The CPU validation workflow benchmarks every main push and runs daily at 01:37 UTC (10:37 Japan time, subject to runner delays). Successful validation publishes the report on the separate benchmarks branch. Pull requests only get a job summary. A failed run leaves the previous report intact. Each JSON filename contains the Actions run ID and attempt. Look up the tested commit in the source field.

Run `python3 -m scripts.benchmark` locally to create local/benchmark/README.md and result.json. The default is 100 measured samples per operation after five warmups. The script uses the current Git HEAD as its identifier, so use a clean checkout for comparisons. Planner latency is CPU wall time. The seven-minute scenarios use invented input times and scripted outcomes. The report counts verified transfers up to a stop, including a final action that overruns the clock. Only a complete zero-miss run inside the deadline earns a nonzero clean rate.

These reports exclude real sensor data, Xavier performance, Colab training metrics and physical competition scores. Keep measured runs separate and use `python3 -m challenge.metrics` with measured logs for offline evaluation.
