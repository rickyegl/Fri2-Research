# Can better grasp ranking reach 95%?

[Coverage and trials](../sim/results/oracle/README.md) · [Selector](selector.md) · [GraspGen-X adapter](graspgenx.md)

This offline experiment uses outcomes to ask whether any tested action would have placed the object. It provides an upper bound on selecting from that set on these exact scenes. It cannot measure generalization, inference cost or the success rate of a deployable model.

## Frozen comparisons

* **Tools** uses the [128-request analytical grip experiment](../sim/results/grip-feedback/geonew/) with force regulation starting at lift, seed 985073. There are 64 poses each for scissors and adjustable wrenches.
* **Suite** uses the [1,264-request mixed selector](../sim/results/selector/seldev/suite.json), seed 984211. Only the 32 scissors and wrench requests use that selector, including neural proposals and the original pickup check. The remaining 1,232 requests use the original controller from the [paired ledger](../sim/results/graspgenx/selective/). The two benchmarks differ in both cases and controller configuration.

Each counterfactual receives fresh MuJoCo data, the original pose, friction and goal, and the same segmented stereo observation. No trajectory begins from the end state of a failed attempt. The existing score requires a sustained lift, a controlled transfer and a stable placement within 35 mm. A failed collision check invalidates the result. Every winning motion is also checked without squeezing. A control lift or placement fails the run.

## Reading the ledgers

Each row of `requests.csv` is one original request. A win counts once, even when several grasps work. In order of increasing freedom, the columns mean

1. `placed` is the published first-attempt result. A prior success already proves existence.
2. `reranked` allows a perfect choice among actions the existing selector considered and admitted. For each failed tool request we log which timing and grasp pairs passed at least two of three placement forecasts with zero forecast collisions. The selector can stop after the fast timing. Original forecasts use the published pickup check, including when actual execution also regulates during transport. Other objects have only one current action.
3. `shortlist` considers every reachable combination of the four proposed grasp slots and both timings, even when the original forecasts excluded it. The scoring rules in the actual simulated scene still apply. This is a diagnostic upper bound.
4. `pool` also permits the remaining stereo-derived tool grasps before diversity pruning. Right-side scissors include the wider left hand. Search stops at the first verified placement or exhaustion.
5. `expanded` adds two diagnostic searches on non-tool misses. The `alternate` and `network` indicators can overlap. Analytical alternatives include previous Fri2 planning modes, switching hands, and available two-arm clamp orientations, extensions and offsets. Identical grip trajectories are skipped. The neural search uses 100 source-hand GraspGen-X samples when at least 100 points are available. It tests reachable vertical projections in descending score order until success or exhaustion. The original non-tool trajectories and the alternative trials use the same per-side model initialization and scene reset as the published benchmark.

The early exits preserve exact yes/no coverage. They do not measure the fraction of the entire pool that succeeds. In `trials.csv`, rank refers to the stage-specific order. The unpruned rank indexes the source-hand pool followed by the additional hand when available. The neural rank is the original confidence rank before filtering. Blank forecast fields indicate a skipped forecast, an already successful request or a stage outside the selector. Blank control fields indicate a failed alternative where an open replay was unnecessary. No rejected or unreachable request is dropped from the denominator.

The separate `wide.csv` diagnostic keeps all previous successes available and adds forecast-approved choices from a 12-slot selector for the 14 original tool misses. It replays only the approved motions and their controls. It cannot establish whether a different policy would retain the old successes.

## Reproduction

Use the [pinned Linux CPU setup](graspgenx.md#reproduce-on-linux), including the Gazebo assets, GraspGen-X code, weights and single-threaded numerical libraries. Run from the repository root. Use a fresh work directory and proposal cache if changing the code, models, seeds or parameters. The stages resume completed requests from the work directory.

```bash
export PYTHONPATH="$PWD/local/GraspGenX:${PYTHONPATH:-}"
export OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1 MKL_NUM_THREADS=1
python -m unittest train.gazebo.oracle_checks train.gazebo.grip_checks train.gazebo.selector_checks train.gazebo.ggx_checks train.gazebo.checks
cache=local/oracle-proposals
python -m train.gazebo.oracle generate --cache "$cache" --weights local/weights --workers 4
for stage in tools forecast other network; do
  python -m train.gazebo.oracle "$stage" --cache "$cache" --workers 4
done
python -m train.gazebo.oracle report
python -m train.gazebo.oracle_width
```

The outputs are in `local/oracle-results`. The oracle is isolated from live planning. Simulated truth and counterfactual outcomes are for evaluation only.
