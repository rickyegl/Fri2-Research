"""Run in a ROS 2 Humble environment with no robot or motion servers."""
import json
from pathlib import Path
import rclpy
from rclpy.serialization import serialize_message, deserialize_message
from moveit_msgs.action import MoveGroup
from homebot.control import Job, Waypoint
from homebot.ros import Station, goal, payload
from homebot.camera import Camera
from challenge.ros_run import Robot

cfg=json.loads(Path('config/station.example.json').read_text())
rclpy.init()
node=Station(cfg,Job(**cfg['job']),False)
try:
    for name,spec in cfg['arms'].items():
        req=MoveGroup.Goal()
        req.planning_options.plan_only=True
        req.request.group_name=spec['group']
        point=Waypoint('carry',(.1,.2,.15),.47,True)
        req.request.goal_constraints=[goal(cfg['frame'],spec['tcp'],point)]
        body={'offset':(.001,.002,.004),'height':.08,'radius':.055}
        req.request.start_state.attached_collision_objects=[payload(spec,body,point.yaw)]
        msg=deserialize_message(serialize_message(req),MoveGroup.Goal)
        assert msg.request.group_name==spec['group']
        assert msg.planning_options.plan_only
        assert msg.request.start_state.attached_collision_objects[0].link_name==spec['tcp']
        try:node.jaw(name,.04)
        except ValueError as exc:assert str(exc)=='planning only'
        else:raise AssertionError('plan-only mode accepted a jaw command')
finally:
    node.destroy_node()
    rclpy.shutdown()
print('ROS message construction, serialization and plan-only guard passed.')
