"""ROS 2 Humble station adapter. Plan only unless both execution gates are set."""
import argparse
import json
import math
import time
from pathlib import Path
import numpy as np

from .control import Job, Observation, transfer, path
from .grasp import Hand, Ranker, require, propose
import rclpy
from rclpy.action import ActionClient
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from action_msgs.msg import GoalStatus
from geometry_msgs.msg import Pose
from control_msgs.action import GripperCommand
from moveit_msgs.action import MoveGroup, ExecuteTrajectory
from moveit_msgs.msg import (Constraints, PositionConstraint, OrientationConstraint,
                             AttachedCollisionObject, CollisionObject, MoveItErrorCodes)
from sensor_msgs.msg import JointState
from std_msgs.msg import String
from shape_msgs.msg import SolidPrimitive

def payload(spec,body,yaw):
    a=AttachedCollisionObject()
    a.link_name=spec['tcp']
    a.touch_links=spec['touch_links']
    obj=a.object
    obj.header.frame_id=a.link_name
    obj.id='fri2_payload'
    obj.operation=CollisionObject.ADD
    obj.pose.orientation.w=1.
    s=SolidPrimitive()
    s.type=SolidPrimitive.CYLINDER
    s.dimensions=[body['height'],body['radius']]
    obj.primitives=[s]
    # The modeled TCP rotation is Rz(yaw) Rx(pi).
    x,y,z=body['offset']
    pose=Pose()
    pose.orientation.w=1.
    pose.position.x=float(math.cos(yaw)*x+math.sin(yaw)*y)
    pose.position.y=float(math.sin(yaw)*x-math.cos(yaw)*y)
    pose.position.z=float(-z)
    obj.primitive_poses=[pose]
    return a

def goal(frame,tcp,w):
    c=Constraints()
    pc=PositionConstraint()
    oc=OrientationConstraint()
    for item in (pc,oc):
        item.header.frame_id=frame
        item.link_name=tcp
        item.weight=1.
    sphere=SolidPrimitive()
    sphere.type=SolidPrimitive.SPHERE
    sphere.dimensions=[.002]
    p=Pose()
    p.orientation.w=1.
    p.position.x,p.position.y,p.position.z=map(float,w.xyz)
    pc.constraint_region.primitives=[sphere]
    pc.constraint_region.primitive_poses=[p]
    oc.orientation.x=math.cos(w.yaw/2)
    oc.orientation.y=math.sin(w.yaw/2)
    oc.absolute_x_axis_tolerance=.025
    oc.absolute_y_axis_tolerance=.025
    oc.absolute_z_axis_tolerance=.025
    c.position_constraints=[pc]
    c.orientation_constraints=[oc]
    return c

class Station(Node):
    def __init__(self,cfg,job,execute):
        super().__init__('fri2_station')
        self.cfg,self.job,self.execute=cfg,job,execute
        self.pending=None
        self.cache={}
        self.planner=ActionClient(self,MoveGroup,cfg['move_group'])
        self.motor=ActionClient(self,ExecuteTrajectory,cfg['execute_trajectory'])
        self.grippers={k:ActionClient(self,GripperCommand,v['action']) for k,v in cfg['arms'].items()}
        self.create_subscription(JointState,cfg['joints'],self.joints,qos_profile_sensor_data)
        for key in ['observation','placed']+['contact_'+k for k in self.grippers]:
            self.create_subscription(String,cfg['topics'][key],lambda m,k=key:self.update(k,m),1)
        self.stop_pub=self.create_publisher(String,cfg['topics']['stop'],1)

    def joints(self,m):
        if len(m.name)==len(m.position) and np.isfinite(m.position).all():
            self.cache['joints']=(m.header.stamp.sec+m.header.stamp.nanosec*1e-9,m)

    def update(self,key,m):
        obj=json.loads(m.data)
        if obj['run']!=self.cfg['run']:return
        self.cache[key]=(float(obj['timestamp']),obj)

    def now(self):
        return self.get_clock().now().nanoseconds*1e-9

    def next_sample(self,key):
        start=self.now()
        end=time.monotonic()+self.cfg['timeout']
        while rclpy.ok() and time.monotonic()<end:
            rclpy.spin_once(self,timeout_sec=.05)
            if key in self.cache:
                stamp,value=self.cache[key]
                age=self.now()-stamp
                if stamp>=start and 0<=age<=self.job.max_age:
                    return value,time.monotonic()-age
        raise TimeoutError('missing fresh '+key)

    def scan(self):
        obj,stamp=self.next_sample('observation')
        require(obj['label']==self.job.label and obj['frame']==self.cfg['frame'],'wrong observation')
        return Observation(np.asarray(obj['points']),obj['confidence'],stamp,obj.get('patch'))

    def verify(self):
        obj,stamp=self.next_sample('placed')
        require(obj['frame']==self.cfg['frame'],'wrong frame')
        return dict(obj,stamp=stamp)

    def contact(self,arm):
        obj,stamp=self.next_sample('contact_'+arm)
        return dict(obj,stamp=stamp)

    def wait(self,future):
        rclpy.spin_until_future_complete(self,future,timeout_sec=self.cfg['timeout'])
        require(future.done(),'action timed out')
        return future.result()

    def call(self,client,request):
        require(client.wait_for_server(timeout_sec=self.cfg['timeout']),'server unavailable')
        handle=self.wait(client.send_goal_async(request))
        require(handle.accepted,'goal rejected')
        self.pending=handle
        response=self.wait(handle.get_result_async())
        self.pending=None
        if client is self.planner and response.status==GoalStatus.STATUS_ABORTED:
            return None
        require(response.status==GoalStatus.STATUS_SUCCEEDED,'action unsuccessful')
        return response.result

    def plan(self,g,poses,body):
        spec=self.cfg['arms'][g.arm]
        joints,_=self.next_sample('joints')
        state=dict(zip(joints.name,joints.position))
        require(set(spec['joints'])<=set(state),'incomplete robot state')
        paths=[]
        for pose in poses:
            req=MoveGroup.Goal()
            req.planning_options.plan_only=True
            req.planning_options.planning_scene_diff.is_diff=True
            req.planning_options.planning_scene_diff.robot_state.is_diff=True
            q=req.request
            q.group_name=spec['group']
            q.allowed_planning_time=1.5
            q.num_planning_attempts=2
            q.max_velocity_scaling_factor=.08
            q.max_acceleration_scaling_factor=.08
            q.start_state.is_diff=True
            q.start_state.joint_state.name=list(state)
            q.start_state.joint_state.position=list(state.values())
            if pose.loaded:
                q.start_state.attached_collision_objects=[payload(spec,body,pose.yaw)]
            target=goal(self.cfg['frame'],spec['tcp'],pose)
            q.goal_constraints=[target]
            if pose.stage!='approach':
                q.path_constraints.orientation_constraints=target.orientation_constraints
            result=self.call(self.planner,req)
            if result is None or result.error_code.val!=MoveItErrorCodes.SUCCESS:return None
            trajectory=result.planned_trajectory
            j=trajectory.joint_trajectory
            if not j.points or set(j.joint_names)!=set(spec['joints']):return None
            require(all(len(p.positions)==len(j.joint_names) and np.isfinite(p.positions).all()
                        for p in j.points),'invalid trajectory')
            state.update(zip(j.joint_names,j.points[-1].positions))
            paths.append(trajectory)
        return paths

    def move(self,t):
        require(self.execute,'planning only')
        actual,_=self.next_sample('joints')
        states=dict(zip(actual.name,actual.position))
        j=t.joint_trajectory
        require(all(abs(states[k]-p)<.01 for k,p in zip(j.joint_names,j.points[0].positions)),
                'trajectory start mismatch')
        request=ExecuteTrajectory.Goal()
        request.trajectory=t
        result=self.call(self.motor,request)
        require(result.error_code.val==MoveItErrorCodes.SUCCESS,'execution rejected')

    def jaw(self,arm,gap):
        require(self.execute,'planning only')
        spec=self.cfg['arms'][arm]
        # Map physical gap to controller-native position via measured lookup table.
        gaps,values=np.asarray(spec['jaw_curve'],float).T
        require(np.isfinite([gaps,values]).all() and (np.diff(gaps)>0).all()
                and gaps[0]<=gap<=gaps[-1],'jaw calibration missing')
        request=GripperCommand.Goal()
        request.command.position=float(np.interp(gap,gaps,values))
        request.command.max_effort=float(spec['effort'])
        require(0<request.command.max_effort<math.inf,'missing effort limit')
        result=self.call(self.grippers[arm],request)
        require(result.reached_goal or (gap==0 and result.stalled),'gripper fault')

    def halt(self):
        if self.execute:
            self.stop_pub.publish(String(data=self.cfg['run']))
        if self.pending:
            rclpy.spin_until_future_complete(self,self.pending.cancel_goal_async(),timeout_sec=1.)

def main():
    p=argparse.ArgumentParser()
    p.add_argument('config')
    p.add_argument('--execute',action='store_true')
    a=p.parse_args()
    cfg=json.loads(Path(a.config).read_text())
    require(1<=len(cfg['arms'])<=2 and 0<cfg['timeout']<=60 and cfg['run'],'invalid station')
    require(not a.execute or (cfg['commissioned'] is True and cfg['scene_verified'] is True),
            'execution requires a commissioned station and verified planning scene')
    if a.execute:
        require(cfg['run']!='demo-only' and all(0<float(v['effort'])<math.inf
                for v in cfg['arms'].values()),'replace example configuration')
    job=Job(**cfg['job'])
    hands={k:Hand(**v['limits']) for k,v in cfg['arms'].items()}
    model=Ranker(cfg['ranker']) if cfg.get('ranker') else None
    rclpy.init(args=[])
    node=Station(cfg,job,a.execute)
    try:
        if a.execute:
            result=transfer(job,hands,node,model)
            print(json.dumps(result))
            return 0 if result['ok'] else 1
        obs=node.scan()
        for g in propose(obs.cloud,job.label,job.surface,hands,job.mass,obs.confidence,
                         part=obs.patch,ranker=model):
            if node.plan(g,*path(job,obs,g)):
                print('Plan only. Feasible arm',g.arm)
                return 0
        print('No complete motion plan')
        return 1
    except BaseException:
        node.halt()
        raise
    finally:
        node.destroy_node()
        rclpy.shutdown()

if __name__=='__main__':raise SystemExit(main())
