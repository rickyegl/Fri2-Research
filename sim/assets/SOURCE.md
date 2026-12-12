# UFACTORY arm data

Source [xarm_ros2 at 34f6b7667](https://github.com/xArm-Developer/xarm_ros2/tree/34f6b7667a47d8b2b934411701e85e76b6dab239/xarm_description) by UFACTORY. See LICENSE in this directory for redistribution terms.

- Meshes from meshes/xarm6_1305/collision/*.obj. Coordinates rounded to micrometres, normals omitted and face indices preserved. MuJoCo uses convex hulls for contacts.
- Joint ranges and axes from urdf/xarm6/xarm6.urdf.xacro. Offsets from config/kinematics/default/xarm6_default_kinematics.yaml with right angles restored to exact multiples of pi/2.
- Mass, center of mass and inertia tensors from config/link_inertial/xarm6_type6_HT_BR2.yaml. Torque limits from config/xarm6/joint_limits_1305.yaml. The actuators, grippers, scene and objects are separate modeling assumptions.
