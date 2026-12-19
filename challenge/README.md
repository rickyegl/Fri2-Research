# Dual xArm 6 • World Championship field guide

The objective is to finish a full Pick and Place run in the least elapsed time, with all 12 deliveries verified on the first attempt and all seven bonus actions completed. The offline planner compares travel and action sequences. It sends no motor commands and needs only Python 3.8 or later. See [grasps.md](grasps.md) for the object trials.

## What counts as a win

The [2026 world rulebook, section 5.2](https://robocupathome.github.io/RuleBook/rulebook/master.pdf) gives 420 seconds and a maximum of 3,515 points before special awards. The [2027 draft](https://github.com/RoboCupAtHome/RuleBook) can change. Six main table items, the floor item, the tablet and four breakfast items account for the 12 transfers. Auxiliary common items incur deductions. A fast transport score cannot replace refereeing of perception, category, cleanliness, placement, assistance or spills.

| Full-score component | Points |
|---|---:|
| Navigate, recognize 12 objects and indicate two shelf placements | 195 |
| 12 pickups, first pick, floor pickup, two cutlery bonuses, plate and tablet | 1,030 |
| 12 placements, three rack placements, two category bonuses and tablet slot | 890 |
| Rack in and out, door open and shut | 600 |
| Open the milk and pour both milk and cereal | 800 |
| **Total** | **3,515** |

An engineering target of 360 seconds leaves 60 seconds of margin. A proposed budget is 25 seconds to enter and scan, 210 for the 12 transfers including travel and checks, 50 for the rack and door, and 75 for opening and pouring. Measure the whole run from the official start. Record the clean-run fraction alongside speed over all runs. A 10× increase in full-run throughput means completing the same tasks in one tenth of the baseline time.

## Run the examples

From the repository root run the following commands.

```sh
python3 -m unittest challenge.test_plan
python3 -m challenge.plan demo
python3 -m challenge.plan plan measured.json
python3 -m challenge.plan audit run.json
```

Only the first two commands use the included data directly. For the last two use your own copies as described below. The demo uses invented inputs. Its 487 s versus 421 s compares single-item versus paired trips on the same two-arm rig. It allows either hand on a single-item trip. It does not model removing one arm.

### Make measured.json from example.json

1. Use a fixed pose for each station. T is the dining table, D the dishwasher, C the cabinet, W the bin, P the prep surface and F the floor pickup. Replace the travel matrix with measured empty-handed times in seconds, including docking. Omit impossible connections. Change station names or add extra stations for different approach poses as needed.
2. Set entry_seconds to time spent reaching the first station and doing initial perception. For each route, time the whole action from its start station to its end station including loaded travel, object confirmation, placement, required announcements and return to a known empty-handed pose. Use conservative measured durations. Replace the two usable_jaw_mm limits in left, right order. Each jaw_mm entry is the required pre-opening with uncertainty margin for the corresponding letter in hands. A single task can use both hands. A paired trip must include all work for both objects.
3. Populate requires and blocked_after with task IDs for layout constraints such as an obstructing cup. The planner assumes the table is cleared before breakfast, the rack is out for tableware, the rack is in before the door closes, and cereal is poured first. The example also schedules the tablet after pushing in the rack. Adjust that dependency for your machine. Validate every unloaded transit in each relevant appliance state. If an open door changes access, restrict routes or remodel the stations.
4. Only mark a route validated after checking all motions, jaw limits, load, placement, collisions, transit and recovery on the actual layout. Set measured to true after replacing the example inputs. The planner trusts these flags. By default the exact search minimizes additive time across that finite set. The planner relies on the caller for geometry and route evidence. A missing full route is an explicit failure.
5. Compare the selected plan against a full timed replay. If the table moves, an item shifts, or another arm is in the way, recheck the affected paths. The default plan is fixed at entry. The optional timing adjustment below assumes each verified route ends at its declared station with both hands empty.

### Choose a route within a time budget

Set `"selection": "reliable"` at the top level of the timings file to enable reliability-based planning. For each eligible route supply `first_attempt_success`, an estimated probability greater than zero and at most one that the entire route finishes correctly on the first attempt. Measure paired routes as a unit and include a verified placement for each item. Include estimates for the bonus actions. Use comparable layouts and evidence for timing and reliability.

Set `planning_budget_s` to leave a reserve for variation. It defaults to 420 seconds and includes entry, station travel and every required action. The planner selects the complete itinerary with the largest product of route success probabilities within that budget. It breaks probability ties with the shortest total time. The search keeps faster routes available when a slower, more reliable route would miss the deadline. The offline planner and full-run dispatcher use the same selection. An infeasible budget yields no complete route.

The product is a planning estimate that assumes independent route outcomes. Shared factors such as layout or perception can make failures correlated. The estimate and the timed replay do not award referee points. Keep the existing attempt log and referee score for evaluation.

### Adjust the route when ahead or behind schedule

Set `"adaptive": true` alongside `"selection": "reliable"` to enable timing adjustments in the full-run dispatcher. Leave it off for a fixed itinerary. Before the clock starts, the planner caches alternatives by completed tasks and station. The driver must pass preflight for **every eligible route**, including alternatives outside the initial plan. All allowed empty-handed connections must be commissioned for the applicable appliance states. The dispatcher cannot detect a changed layout or choose a new grasp within a skill.

After entry and each fully verified route, the dispatcher uses actual elapsed time to choose the most reliable remaining sequence that fits the planning budget. A quicker entry can make a slower, more reliable route feasible. A delay can instead favor a faster alternative. If no sequence still fits the target, it follows the fastest remaining sequence, using the reserve as needed. The initial plan must still fit the target.

Before starting travel, the dispatcher checks that the next trip and its action are expected to finish by 420 seconds. It checks the action again after navigation. It stops if the next action cannot fit. Running late can still leave a partial course, and a missed or incomplete result still stops dispatch immediately. The planner does not retry tasks or optimize partial referee points. The log retains the initial `estimated_s`, records changes in `replans` with the station, elapsed time, old and new sequences and projected finish, and records executed routes in `history`.

Run `python3 -m unittest -v tests.test_run.AdaptiveItinerary` for scripted delay comparisons, early arrivals, reserve use, preflight and stop behavior. The matched sweep adds a delay of zero through nine whole seconds to each action in turn, once per synthetic run. Their success probabilities rank choices only. They do not sample physical grasp failures.

### Make run.json from run_template.json

Log every physical attempt in order, including failed closes, retries and repeated placements. A paired trip has two transfer entries. Set ok only for a successful attempt and destination_verified only when the correct item is stable in its intended location. Keep missed tasks false or remove them. Use incident_free only for a run without drops, spills, human intervention or other faults. Fill in elapsed_s and the actual referee_points if available. The audit trusts the log. It reports verified first-attempt transfers per elapsed minute, counting a task only when its first entry records a verified success with one attempt. It also reports eventual verified transfers, including successful retries. The stricter clean rate is zero for any failed, duplicate, missing, late or incident-affected run. A perfect score requires independent judging.

The aggregate includes elapsed time from every run, including stopped runs. Average referee points use only scored runs, and the summary reports how many runs had scores. An unscored run still contributes to throughput.

## Control stack to prototype

- Use a rigid mobile base and test lift heights for both wrist orientations at the floor, rack, table and shelf. Model the real shoulder offsets, tools, cables, payloads and base in one collision scene. [UFACTORY dual-arm examples](https://github.com/xArm-Developer/xarm_ros2/blob/humble/ReadMe.md) include simulation launches. The default second-arm offset is 1 m. Replace it with calibration.
- Keep a small TensorRT segmenter on [JetPack 5.1.8](https://developer.nvidia.com/embedded/jetpack-sdk-518). Use RGB-D geometry to generate grasp candidates. For unknown shapes, test [GPD](https://github.com/atenpas/gpd) on cropped point clouds. An optional workstation can label additional poses with [GraspGenX](https://github.com/NVlabs/GraspGenX). Validate any learned ranking using actual arm outcomes.
- Run ROS 2 Humble and MoveIt 2 in an ARM64 Ubuntu 22.04 environment separate from the Ubuntu 20.04 host. Pass timestamped object observations in a calibrated common frame. Benchmark camera latency and reject stale poses. Use the robot controllers for low-level joint tracking.
- Simulate approach, close, carry, place and retreat with the held object attached. Precompute paths in station coordinates, then revalidate them against the live scene. Overlap sensing and planning with motion. Only share a trip if the two complete paths and their simultaneous loads have been tested.
- Use wrist imagery to correct the final approach. Use tactile pads to check both contacts and slip. Use calibrated [wrist force and torque](https://docs.api.ufactory.cc/xarm_python_sdk_docs/7.-Force-Torque-Sensor.html) for guarded contact and bimanual load sharing. Validate controller transitions before switching between visual servo and contact modes. Keep a single source of motion commands per arm. If uncertain, acquire a second view before closing. If the test lift fails, set down safely and record the miss.
- Compare a single-item baseline, paired carries, and then tactile feedback on matched, shuffled layouts. Track incident count, missed first attempts, clean full runs, elapsed time and verified referee points. Hold out entire layouts and package variants. A perfect test run provides no guarantee on unseen objects.
