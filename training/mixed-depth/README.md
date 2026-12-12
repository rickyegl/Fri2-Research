# Mixed-object stereo sensitivity

Native MuJoCo simulations. Each depth run starts with one overhead frame, known object labels and perfect masks. The prior uses the historical pose noise and exact item dimensions. All rates exclude perception and planning latency.

| Controller | Observation | Placed | Held lift | Collision flags | Both placed | Placed/min | Gains | Losses |
|---|---|---:|---:|---:|---:|---:|---:|---:|
| Original | prior | 678/1000 | 912 | 49 | 228/500 | 17.46 | 0 | 0 |
| Original | 1080p | 692/1000 | 910 | 44 | 244/500 | 17.82 | 40 | 26 |
| Original | 720p | 693/1000 | 908 | 45 | 241/500 | 17.84 | 45 | 30 |
| V3 parallel | prior | 1570/2000 | 1791 | 7 | 608/1000 | 20.21 | 0 | 0 |
| V3 parallel | 1080p | 1579/2000 | 1807 | 7 | 615/1000 | 20.33 | 41 | 32 |
| V3 parallel | 720p | 1578/2000 | 1805 | 7 | 616/1000 | 20.32 | 41 | 33 |
| V4 original shapes | prior | 1800/2000 | 2000 | 16 | 820/1000 | 21.20 | 0 | 0 |
| V4 original shapes | 1080p | 1791/2000 | 2000 | 20 | 814/1000 | 21.12 | 5 | 14 |
| V4 original shapes | 720p | 1796/2000 | 2000 | 10 | 814/1000 | 21.20 | 9 | 13 |
| V4 revised shapes | prior | 2000/2000 | 2000 | 0 | 1000/1000 | 23.56 | 0 | 0 |
| V4 revised shapes | 1080p | 1985/2000 | 2000 | 0 | 985/1000 | 23.41 | 0 | 15 |
| V4 revised shapes | 720p | 1987/2000 | 2000 | 0 | 987/1000 | 23.45 | 0 | 13 |

Gains and losses compare the exact same targets against the prior for each controller. The original run uses seed 617034. V3 and both V4 runs pool seeds 995000 and 996000. Every scene contains two attempts. A shared carry counts once.

## V4 with revised shapes

| Object | Attempts | Prior | 1080p | 720p |
|---|---:|---:|---:|---:|
| apple | 67 | 67 | 67 | 67 |
| black_shirt | 66 | 66 | 66 | 66 |
| blue_shirt | 68 | 68 | 68 | 68 |
| bowl | 67 | 67 | 67 | 67 |
| coke | 67 | 67 | 67 | 67 |
| cornflakes | 68 | 68 | 68 | 68 |
| cup | 68 | 68 | 68 | 68 |
| dishwasher_tab | 68 | 68 | 68 | 68 |
| fork | 66 | 66 | 66 | 66 |
| grey_shirt | 67 | 67 | 67 | 67 |
| hand_towel | 66 | 66 | 66 | 66 |
| instant_noodles | 64 | 64 | 64 | 64 |
| knife | 66 | 66 | 66 | 66 |
| lemon | 67 | 67 | 60 | 62 |
| mangostane | 66 | 66 | 66 | 66 |
| milk | 67 | 67 | 67 | 67 |
| peach | 68 | 68 | 67 | 64 |
| pepsi | 65 | 65 | 65 | 65 |
| plate | 68 | 68 | 68 | 68 |
| pringles | 67 | 67 | 67 | 67 |
| red_bellpepper | 67 | 67 | 61 | 63 |
| red_bull | 66 | 66 | 66 | 66 |
| rubiks_cube | 67 | 67 | 67 | 67 |
| seaweed | 67 | 67 | 67 | 67 |
| soju | 66 | 66 | 66 | 66 |
| sponge | 67 | 67 | 67 | 67 |
| spoon | 65 | 65 | 65 | 65 |
| toothpaste | 67 | 67 | 67 | 67 |
| white_shirt | 66 | 66 | 66 | 66 |
| yellow_bellpepper | 66 | 66 | 65 | 66 |

Grip disabled across 14,000 attempts yielded 1 placements and 27 sustained lifts.

## Open-jaw validation

| Controller | Mode | Controls | Open lifts | Open placements | Normal placements with open lift |
|---|---|---:|---:|---:|---:|
| Original | 1080p | 1000 | 1 | 0 | 0 |
| Original | 720p | 1000 | 1 | 0 | 0 |
| V3 parallel | 1080p | 2000 | 6 | 0 | 0 |
| V3 parallel | 720p | 2000 | 4 | 0 | 0 |
| V4 original shapes | 1080p | 2000 | 0 | 0 | 0 |
| V4 original shapes | 720p | 2000 | 0 | 0 | 0 |
| V4 revised shapes | 1080p | 2000 | 9 | 1 | 2 |
| V4 revised shapes | 720p | 2000 | 6 | 0 | 2 |

**Validation failed.** The tables retain all raw outcomes. An object can wedge between pads at maximum opening. Check [the replay](control-replay.csv) before interpreting these as deliberate grasps.

[Methods](https://github.com/rickyegl/Fri2-Research/blob/main/docs/mixed-depth.md) · [Per-object scores](objects.csv) · [Changed outcomes](changes.csv) · [Summary](summary.json)

## What changed on V4 revised shapes?

Every 1080p miss failed final stability after a sustained lift. Seven were lemons, six red peppers, one a yellow pepper and one a peach. At 720p the same failure criterion accounted for all 13 misses. On both modes, the two normal placements with a matching open lift deserve scrutiny. At seed 996000, scene 383, right arm, 1080p, a red pepper even passed the placement test in the open control. The commanded gap remained 84 mm. During hold and carry the actual median gap was 85.264 mm and both pads retained contact throughout.

The table below counts recoveries when replaying only missed targets and overriding a single estimated field with simulator truth. These are overlapping diagnostic counts on a failure subset. They cannot be added or treated as a new policy score.

| Camera | Misses | True center | True yaw | True dimensions | All three |
|---|---:|---:|---:|---:|---:|
| 1080p | 15 | 5 | 14 | 1 | 15 |
| 720p | 13 | 7 | 12 | 1 | 13 |

The wrist angle is a promising next test. For a nearly symmetric object, a stable orientation may matter more than recovering a unique yaw. Each unmodified replay reproduced the original failure. Copy [isolate.py](isolate.py), [995000.csv](995000.csv) and [996000.csv](996000.csv) together, and run the script with the source checkout on PYTHONPATH. [Recovery ledger](isolate.csv).

[Source revision](https://github.com/rickyegl/Fri2-Research/commit/a9edcdbec79639f5e26201cbb9b3445bed9ade42) · [Original trials](617034.csv) · [GitHub checks](https://github.com/rickyegl/Fri2-Research/actions/runs/48966639802)

The historical replay matched 7,000 archived outcomes, sustained lift flags and collision flags attempt by attempt. GitHub checks validate the software and standard benchmark separately. The mixed-depth validation failed as documented above.
