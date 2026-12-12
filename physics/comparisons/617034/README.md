# Seed 617034 · cross-run comparison

[Simulation and Colab instructions](https://github.com/rickyegl/Fri2-Research/blob/df4b0a43b6e5a588cbc77a5a88e16d8fc88fa364/docs/physics.md) · [Actions run](https://github.com/rickyegl/Fri2-Research/actions/runs/48950698147)

All three runs use the same 500 dual-arm scenes, seed, simulation digest, MuJoCo 3.3.7 and NumPy 2.3.5. Each trial row is keyed by scene and arm. Compare input fields and measured outcomes separately. Transfer rates count only simulated tabletop motion.

| Run | Sustained lifts | Verified placements | Both arms succeeded | Summary | Ledger |
|---|---:|---:|---:|---|---|
| Local | 912 | 678 / 1000 | 228 / 500 | [JSON](local.json) | [JSONL](local.jsonl) |
| GitHub Actions | 912 | 677 / 1000 | 228 / 500 | [JSON](../../history/48950698147-1/summary.json) | [JSONL](../../history/48950698147-1/trials.jsonl) |
| Local, jaws held open | 1 | 0 / 1000 | 0 / 500 | [JSON](open.json) | [JSONL](open.jsonl) |

## Every differing outcome between the two baseline runs

The randomized inputs match for every attempt. Success flags match on 995 of 1,000 attempts. All five pass/fail differences involve the final stability check. One plate also changed failure category. The runs show numerical differences in contact dynamics. The exact cause has not been isolated.

| Scene | Arm | Object | Local | GitHub Actions |
|---:|---|---|---|---|
| 76 | R | pringles | unstable_placement | success |
| 266 | R | plate | no_lift | lost_grip |
| 323 | L | instant_noodles | success | unstable_placement |
| 331 | L | instant_noodles | success | unstable_placement |
| 366 | R | cup | unstable_placement | success |
| 494 | L | instant_noodles | success | unstable_placement |

To inspect a case run `python -m sim.viewer --scene 323 --seed 617034` from the source checkout with a display. Retain all cases in evaluation. Each summary includes a SHA-256 hash of its original JSONL. To audit a local run, copy its JSON and JSONL to a fresh folder as summary.json and trials.jsonl and use the audit command from the linked instructions.

## Failure diagnosis

In a local replay of all 32 bowls, the angular-speed threshold was exceeded during the last 250 ms in all 32 cases. In 15 of those cases the linear speed threshold was also exceeded. All 32 met the target distance, tilt and support checks in that interval. Test a slower release with reduced residual rotation while holding the scoring thresholds constant.
