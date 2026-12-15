# Dual xArm 6 · MuJoCo contact benchmark

Seed 617034 · 500 simultaneous two-object scenes · baseline · MuJoCo 3.3.7

Source revision `1fb562a3e902560bff2cb4e04840e1fc8c7815f7`

This measures a fixed tabletop motion in simulation. The controller receives perturbed object poses and known dimensions. Objects and parallel jaws are approximations. The simulation excludes camera inference, approach from home, navigation and reset time.

**679 of 1000** verified releases (67.9%). Both arms succeeded in **229 of 500** scenes.

One cycle lasts 4.66 simulated seconds. The controller delivered 17.48 placements per simulated minute. Counting only complete pairs over all elapsed cycles gives 11.79.

## Breakdown

| Group | Attempts | Sustained lifts | Verified placements | Success | Collision flags |
|---|---:|---:|---:|---:|---:|
| All | 1000 | 912 | 679 | 67.9% | 49 |
| L | 500 | 485 | 370 | 74.0% | 24 |
| R | 500 | 427 | 309 | 61.8% | 25 |
| apple | 34 | 34 | 23 | 67.6% | 0 |
| black_shirt | 34 | 27 | 26 | 76.5% | 0 |
| blue_shirt | 34 | 21 | 20 | 58.8% | 0 |
| bowl | 32 | 32 | 0 | 0.0% | 0 |
| coke | 32 | 32 | 31 | 96.9% | 0 |
| cornflakes | 34 | 34 | 34 | 100.0% | 0 |
| cup | 33 | 33 | 24 | 72.7% | 0 |
| dishwasher_tab | 34 | 34 | 34 | 100.0% | 0 |
| fork | 33 | 33 | 33 | 100.0% | 0 |
| grey_shirt | 34 | 26 | 26 | 76.5% | 0 |
| hand_towel | 32 | 31 | 31 | 96.9% | 0 |
| instant_noodles | 33 | 17 | 12 | 36.4% | 3 |
| knife | 34 | 34 | 34 | 100.0% | 0 |
| lemon | 34 | 34 | 0 | 0.0% | 0 |
| mangostane | 34 | 34 | 25 | 73.5% | 0 |
| milk | 32 | 32 | 32 | 100.0% | 0 |
| peach | 34 | 34 | 31 | 91.2% | 0 |
| pepsi | 34 | 34 | 33 | 97.1% | 0 |
| plate | 34 | 5 | 0 | 0.0% | 0 |
| pringles | 33 | 31 | 9 | 27.3% | 16 |
| red_bellpepper | 33 | 33 | 0 | 0.0% | 1 |
| red_bull | 33 | 33 | 4 | 12.1% | 29 |
| rubiks_cube | 34 | 34 | 34 | 100.0% | 0 |
| seaweed | 33 | 33 | 33 | 100.0% | 0 |
| soju | 33 | 33 | 29 | 87.9% | 0 |
| sponge | 32 | 32 | 32 | 100.0% | 0 |
| spoon | 34 | 34 | 34 | 100.0% | 0 |
| toothpaste | 33 | 33 | 33 | 100.0% | 0 |
| white_shirt | 34 | 22 | 22 | 64.7% | 0 |
| yellow_bellpepper | 33 | 33 | 0 | 0.0% | 0 |

## First failed check

- collision — 49
- lost grip — 3
- no lift — 83
- outside target — 93
- unstable placement — 93

The native trace matched every trial byte for byte. The open control verified zero placements.

[Raw trials and summary](history/49442203910-1/)
