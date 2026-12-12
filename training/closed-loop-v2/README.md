# Dual xArm 6 closed-loop pilot

[Code and commands](https://github.com/rickyegl/Fri2-Research/blob/b207b415fab4f9f7d41883e33d3652878c2f1f22/docs/v2.md) · [CI](https://github.com/rickyegl/Fri2-Research/actions/runs/48957216517) · [Training](training.json) · [All 72 updates](updates.csv)

**Keep the v1 reference.** The selected v2 actor gained 15 placements and lost zero previously completed placements across the two tests. It introduced one early contact, which fails the paired regression rule. There were 584 misses. No perfect run, hardware speedup or transfer to Xavier has been demonstrated.

## Frozen comparisons

Each row uses the same 500 two-arm scenes across all four variants, with 1,000 attempts per variant. Rates use 4.66 simulated seconds per scene, with no physical reset, perception setup or navigation.

| Test | v1 | Feedback only | V2 | Gained / lost vs v1 | Both placed, v1 → v2 | Placements per sim min, v1 → v2 |
|---|---:|---:|---:|---:|---:|---:|
| [Fresh 960000](960000.json) | 704 | 691 | 712 | 8 / 0 | 248 → 254 | 18.13 → 18.33 |
| [Historical 617037](617037.json) | 697 | 687 | 704 | 7 / 0 | 235 → 239 | 17.95 → 18.13 |
| Combined | 1,401 | 1,378 | 1,416 | 15 / 0 | 483 → 493 | 18.04 → 18.23 |

- V1 held 1,801 sustained lifts and v2 held 1,803. No prior sustained lift was lost. Collisions were unchanged at 65. All historical v1 trial fields matched the previous run after excluding its extra action label.
- Early contacts fell from 236 to 234 overall, but on fresh scene 189 the right gripper touched the hand towel during descent for the first time. Both variants succeeded on that attempt. The paired audit catches this change even though the aggregate looks better.
- With the same enable mask and zero learned outputs, the fixed feedback rules regressed against v1. Restoring the network gained 39 placements and lost one relative to that comparison. This measures its contribution within the selected contexts.
- Forced-open controls placed 0/2,000. Three rigid shirt proxies still lifted and failed to settle. Replaying these with v1 and v2 confirmed the same sustained lifts and unmodified open commands. Widths were 83.3–86.5 mm with about 84 mm of gap, consistent with wedging. Treat simulated lifts alone cautiously.
- Counts use all cases. The two JSON reports also include paired bootstrap intervals using the 960 attempts in complete randomization blocks, and per-object results.

## Training and selection

The CPU pilot used native MuJoCo 3.3.7, NumPy 2.3.5 and seven simulation workers. Training ran from the local development snapshot before publication. The saved fingerprint matches the published training code. The private checkpoint contains the frozen v1 table, optimizer state and neural networks. No Colab or GPU result is included.

There were 10,065,600 physics steps over 4,320 worlds, 1,477,440 active arm decisions and 248,645 trainable parameters. The actor alone has 124,804 parameters. On seed 950000, enabling every correction scored 1,331/1,800 versus 1,274 for v1, with 87 gains and 30 lost placements. The validation filter kept the right hand towel and left peach, mangostane and soju contexts. Their combined result was 1,289 with 15 gains and zero regressions on validation. Both tests used the same frozen actor and mask. Reserve seed 960002 for the larger run.

## Separate contact diagnostic

[Matched case changes and trial hashes](contact.json) for the **original analytical controller**, seed 617034. These are separate from the learned-controller results.

| Engine and contact option | Placed / 1,000 | Sustained lifts | Collisions |
|---|---:|---:|---:|
| Native 3.3.7 default | 678 | 912 | 49 |
| Native 3.3.7 multiple contacts on | 786 | 911 | 3 |
| Native 3.13.0 default | 786 | 916 | 4 |
| Native 3.13.0 multiple contacts off | 679 | 908 | 49 |
| Warp 3.13.0 on CPU | 758 | 903 | 3 |

Changing the contact option explains much of the aggregate difference between the native versions. The two 786 totals conceal three gains and three losses. Warp on CPU still lost 28 placements and 13 sustained lifts relative to native 3.13.0. Keep scoring on the pinned native engine.
