# Integration and commissioning

This is a research client for ROS 2 Humble. The ROS code has not been run on the target hardware. Start with mock controllers in an isolated ROS domain. Do not connect demo configurations to actuators. Physical deployment requires robot-specific validation, an independent stop circuit, and local controller supervision. Software checks at waypoint boundaries cannot stop an in-flight slip or replace interlocks.

## 1. Match the platform

Use the [UFACTORY ROS 2 stack](https://github.com/xArm-Developer/xarm_ros2/tree/humble) with a calibrated model of both arms, cables, tooling, torso, chassis and environment. Confirm all group names, frames and action namespaces against the running graph. For a mock scene begin with the manufacturer's dual xArm 6 simulation launch. Its default mount offsets are examples. The [Xavier host](https://developer.nvidia.com/embedded/jetpack-sdk-518) and Ubuntu 22.04 ROS Humble environment have different OS and Python versions. Verify camera, CUDA, TensorRT and DDS compatibility on the target. Keep heavy training offboard.

Dependencies include rclpy, control_msgs, moveit_msgs, sensor_msgs, geometry_msgs, shape_msgs, action_msgs, std_msgs, message_filters, cv_bridge and NumPy. Navigation also uses nav2_msgs and std_srvs. The camera requires a compatible Ultralytics runtime and a trained segmentation model. If using a separate perception process, publish the observation and placement topics below instead. Build engines on the target. Validate GPU memory, accuracy and latency under sustained simultaneous workloads.

## 2. Configure one stationary transfer

Copy config/station.example.json to local/station.json. All sample geometry is synthetic. Use a new run ID, commissioned hand limits and measured job values. Set TCP x along the closing axis and TCP z along the approaching tool direction. The target frame is z-up. Distances use metres, masses kg, angles radians and pad loads N. The separate challenge scheduler uses millimetres for jaw gaps.

- Set each arm's actual group, six joint names, TCP and collision touch links. Set the GripperCommand action, controller effort cap and jaw_curve pairs of physical opening and native controller position. A vendor-specific gripper may need a bridge. The example effort is zero so execution is rejected.
- Fit a fixed camera with homebot.vision.rigid_fit. Check held-out fiducials across the workspace. Supply aligned RGB and depth with matching optical frames, [height,width], [fx,fy,cx,cy], 4×4 transform, raw depth scale and disjoint source and destination rectangles [left,top,right,bottom]. Registration and depth calibration are mandatory. A part label must identify a unique target contact region where required.
- Choose mass and reach limits conservatively after accounting for tool mass, moments, center of gravity, payload curve and base stability. The spherical reach test only rejects outliers. MoveIt checks the actual arm model. Unknown geometry, stacked dishes, flexible packaging and transparent items need additional sensing.
- Populate the MoveIt scene before planning. Model the target and contact permissions appropriately. The adapter adds an approximate cylinder for loaded stages. It does not construct a complete collision scene, validate fingertip clearance during closure or solve moving obstacles. Validate jaw sweeps, table contact, retreat around the placed object and the entire path in simulation. Use independent in-motion protection. Revalidate after any layout change.

With the camera facing a single stationary fixture, run these commands in separate ROS terminals from the checkout root.

```bash
python3 -m homebot.camera local/station.json
python3 -m homebot.ros local/station.json
```

The second command requests plans only. A separate --execute flag requires commissioned and scene_verified true. The adapter chooses one arm per transfer. It aborts on detected change. It does not provide continuous visual servoing. Use mock hardware before any supervised test.

## 3. Topic contract

Evidence uses std_msgs/String JSON. Each packet contains run and timestamp in ROS clock seconds at acquisition. Stream updates continuously. Consumers wait for a sample captured after each request. Only trusted, synchronized publishers belong on the control network.

| Key | Required payload in addition to run and timestamp |
|---|---|
| observation | frame, label, confidence, points as Nx3 metric samples, optional patch |
| contact_L or contact_R | left_n, right_n, gap in metres and nonnegative slip in calibrated sensor units |
| placed | frame, label, xyz at footprint center on supporting surface, stable boolean |
| proof | checks dictionary keyed by task or named guard, based on current sensor evidence |

The camera bridge checks the target class and center over four frames on a known plane. It assumes an initially clear destination and a unique instance. For repeated classes, occlusions or dishwasher orientation, supply a tracked, task-specific verifier. Contact and proof publishers require your sensors. The stop topic carries the run ID as a plain string. Local controllers must independently supervise the robot and react to the stop signal, loss of communications, stale observations and payload instability. Trigger services cannot be cancelled by cancelling a ROS action.

## 4. Full-run dispatch

Use challenge/run.py with a measured station driver. The ROS entry point is `python3 -m challenge.ros_run local/run.json local/measured.json local/log.json --execute`. It has no built-in physical trajectories. A full-run config extends the station file with entry, nav_action, map_frame, stations (name to [x,y,yaw]), topics.proof, skills (name to std_srvs/Trigger endpoint) and recipes (route name to step list). The motion endpoint must preplan collision-checked paths, manage paired constraints, validate current sensor data and return success only after completion. Appliance handle motions, pouring limits and coordinated carries must be commissioned on the actual setup. Nav2 requires previously validated loaded and unloaded envelopes.

Recipes use these operations in order.

| op | Other fields | Meaning |
|---|---|---|
| check | sensor | Require current proof before continuing |
| motion | skill, approved=true, loaded | Call a measured, supervised routine with the expected held hands |
| close | hand, task, expected_gap | Close on the selected transfer and require contact feedback |
| open | hand, gap | Command the calibrated opening and mark the hand free |
| navigate | station, loaded | Run a measured navigation segment |
| verify | task | Require a fresh positive proof for this item or appliance action |

Use L, R or LR for loaded hands and an empty string for none. Keep approach, lift, carry, lower and retreat as separate guarded motions. Never replay a pose against an unobserved object. The validator checks state transitions, not physical feasibility. Set route validation flags only after checking geometry and evidence. The full-run job shares pad and gap tolerances. Use stricter local skill limits where object properties differ. Log every start, including stops. Timeouts are accounting checks and service deadlines, not safety-rated controller watchdogs.
