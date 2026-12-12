# Fri2 Research

RoboCup@Home manipulation research for up to two UFACTORY xArm 6 arms and a Jetson AGX Xavier. The objective is verified, first-attempt placements per minute over complete tasks. The system counts misses and unfinished work.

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
