# Why three objects fail while the arms are parked

**All three can rest in a diagnostic simulation.** The gelatin box and rigid sponge are sensitive to the collision algorithm. The spray bottle tips over with both collision algorithms until its modeled base changes. These experiments leave the [published benchmark](../lateral/) intact. They establish sensitivity to simulation choices. Hardware data would be needed to validate the alternative.

| Object and condition | Stable at source | Placed on earlier poses | Placed on new poses |
| --- | ---: | ---: | ---: |
| Gelatin box, original | 0/32 | 0/16 | 0/16 |
| Gelatin box, legacy contact | 32/32 | 16/16 | 16/16 |
| Sponge, original | 0/32 | 0/16 | 0/16 |
| Sponge, legacy contact | 32/32 | 0/16 | 0/16 |
| Sponge, original with gentle closure | 0/32 | 0/16 | 0/16 |
| Sponge, legacy contact with gentle closure | 32/32 | 16/16 | 16/16 |
| Spray bottle, either contact algorithm, original base | 0/32 each | 0/16 each | 0/16 each |
| Spray bottle, either algorithm, leveled base | 32/32 each | 7/16 each | 5/16 each |

Source stability is measured with the arms parked, independently of the chosen grasp. Rows with the same object and contact settings share that measurement. Each placement column uses one attempt per pose and a separate no-squeeze control. The two bottle algorithms have equal aggregate success counts. Their failure labels differ.

## What changed

- **Contact algorithm.** The original uses MuJoCo 3.3.7 native convex collision detection. The legacy run disables native CCD on a separate model. The finite box tabletop, friction, inertia, meshes, solver settings and timestep stay fixed for this comparison. This switch affects all contacts, including the fingers. A change in placement cannot be attributed solely to the tabletop.
- **Bottle geometry.** In the imported convex pieces, the projection of the center of mass lies 38.37 mm outside the hull of the lowest 1 mm of vertices. It lies 3.31 mm outside at 3 mm and 8.15 mm inside at 4 mm. We tested a flat base by projecting those 14 vertices to the lowest existing height, moving 13 vertices vertically by at most 4 mm. The visual mesh, XY coordinates, mass, center of mass, inertia and cached assets stay unchanged. This approximation tests a hypothesis about the scanned base. The physical bottle's support footprint has yet to be measured.
- **Sponge motion.** The reference lost grip on every original-physics attempt. The [gentle motion](sponge.csv) uses a 2 mm tip height, commands 1 mm of closure beyond the estimated width and delays release. It lifted the sponge on all 32 original-physics trials, but all failed the final rest check. The combination with legacy contact placed all 32. The rigid body cannot reproduce actual foam deformation.
- **Bottle misses.** With the leveled base and native contacts, 15 of the remaining 20 transfers ended outside the 35 mm target and five failed the final stability check. Investigate rotation during transport and release relative to the bottle body.

## Checks and limits

The [audit](trials.csv) contains 480 condition rows across 208 requests. It reuses the same stereo-derived reference motion across conditions for each request. The 160 earlier requests match the original reference controller in [the selective ledger](../graspgenx/selective/) after mapping blocked plans to rejections. The six original passive groups also reproduce all 96 prior stability measurements. The three affected models were repeated on 48 new poses. Seeds are 984211 and 985421. A numerical failure on one legacy sponge reference trial counts as a miss. All successful new trials pass the normal placement checks and have controls without sustained lift or placement.

Seven comparison models help expose side effects. With legacy contact the dice rested on 16/16 poses, up from 1/16, but the reference still placed none. Small colored blocks went from 8 to 13 placements with one regression. Baseball went from 9 to 12. Strawberry stayed at 9. Skillet, large wood blocks and peg board stayed at zero with the original reference motion. The later side-grasp policy for those three models is outside this experiment. A universal engine switch would require retesting the full suite.

[Condition summary and support distances](summary.json) · [Implementation](../../../train/gazebo/contact_audit.py)

## Reproduction

Use the [pinned CPU setup](../../../docs/gazebo.md#reproduce-on-a-cpu) and a fresh work directory if code or inputs change. From the repository root run

```bash
export OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1 MKL_NUM_THREADS=1
python -m train.gazebo.contact_audit --out local/contact-report
python -m train.gazebo.sponge_bench --out local/contact-report
python -m unittest train.gazebo.contact_checks train.gazebo.lateral_checks
```
