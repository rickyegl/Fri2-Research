# Grasp trials for the xArm 6

These are proposed trials. No row has been proven on your platform. Match the actual package, width, mass, support and destination before admitting a motion. A fallback is a different option to evaluate before committing. A failed closure still counts as a miss.

The first column uses the [30 Incheon names](https://github.com/RoboCupAtHome/Incheon2026/blob/main/objects/objects.md). The [separate test list](https://github.com/RoboCupAtHome/Incheon2026/blob/main/objects/test_objects.md) adds a bag and repeats the tablet. Event names can change.

| Object IDs | First grasp to test | Alternative or reason to stop |
|---|---|---|
| white_shirt, grey_shirt, blue_shirt, black_shirt | Pinch one raised fold, confirm a single garment, then find two separated shoulder points. | Change the viewing angle if folds overlap. Pick a different fold before lifting if two layers belong to different shirts. |
| hand_towel | Pinch a visible corner and locate an adjacent corner with the free hand. | If flat, use a soft fingertip to gather a fold before pinching. |
| rubiks_cube | Close parallel to opposing faces, centered across the middle row with broad pads. | Use the orthogonal face pair if the wrist cannot clear the shelf. Watch for layer rotation. |
| pringles | Side grasp with wide pads near the balance point. | Measure the tube diameter with approach margin. Skip a tight jaw fit and test the wider hand. |
| seaweed | Inspect the wrapper. Pinch a reinforced seam with soft pads. | Support a flexible packet from below if the seam starts to tear. |
| apple, peach, mangostane, lemon | Use compliant parallel pads across the widest stable band, avoiding stems. | Change yaw or cradle with the second arm. Set force limits on sacrificial samples before trials. |
| yellow_bellpepper, red_bellpepper | Fit the lobed outline and select two broad opposing patches. | Avoid the stem and gaps between lobes. Use the second view to check the far pad. |
| instant_noodles | For a cup, pinch below its lip. For a packet, use a seam. | Use a two-hand cradle if the package buckles. |
| cornflakes | Grip the narrow dimension below the open end. Check the pour axis before closing. | Support the base with the free hand. Keep the opening upright. |
| coke, red_bull, pepsi | For a can or bottle, grip the body and leave its base free to land. | Use a bottle shoulder if the body is too wide. Do not grip a loose cap. |
| milk | Pinch a stiff part of the body and leave the closure clear. | Brace the bottom when heavy. Test the actual closure and pouring separately. |
| soju | Use the visible outline and support plane if depth is missing. Check the body from a second viewpoint. | Require a stable two-pad contact or two-hand support before carrying glass. |
| dishwasher_tab | Pinch the short dimension near one end, leaving clearance to insert into the slot. | If flush, support the edge with a thin rounded lip. Verify slot clearance before pickup. |
| sponge | Use broad soft pads and monitor compression. | Check visual movement together with gap. Compression can mimic an empty grasp. |
| toothpaste | For a carton, pinch the narrow faces near the middle. | If supplied as a tube, use the sealed end with gentle pads. |
| cup | Grasp the outside wall with the handle clear and simulate rack insertion. | Use the handle if accessible and check the resulting wrist torque. |
| spoon, fork, knife | Find the handle in RGB, estimate its height from the support plane and pinch the exposed handle. | Use a soft stop and thin lip for a flush handle. Keep the working end clear and reject uncertain orientation. |
| plate | Capture the underside of a free rim with a rounded lip while the other arm steadies the opposite rim. | Use opposite rim contacts for carrying. Reject stacked lifts. Plan how to release both hands in the rack. |
| bowl | Pinch across one rim with compliant pads only if the moment is acceptable. | Use two opposing rim grasps. Check that both fingers can exit when the bowl lands. |
| bag | Capture the stiff handle in a recessed finger and close across the loop. | Use both handles when load distribution is uncertain. Verify ground clearance. |

## Stress cases beyond those names

Test a loaded laundry basket and tray with both grippers following a common object trajectory. Keep wrist separation consistent and monitor internal force. Test tiny, fragile, heavy (1.0–1.5 kg), deformable and previously unseen items. Use held-out shapes, clutter and different light levels. See [world rules, section 3.2.5](https://robocupathome.github.io/RuleBook/rulebook/master.pdf).

For each object, record the approach, required open gap including uncertainty, finger pose at contact, expected closed gap, permitted pad loads, observed slip, release clearance and time to verified placement. Check payload and center of mass with the entire tool fitted. Never infer allowable finger pressure from the arm payload or from wrist load alone.
