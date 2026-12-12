"""ROS 2 full-run client for locally commissioned station skills and Nav2."""
import argparse,json,math,time
from pathlib import Path
import rclpy
from nav2_msgs.action import NavigateToPose
from rclpy.action import ActionClient
from std_msgs.msg import String
from std_srvs.srv import Trigger
from homebot.ros import Station
from homebot.control import Job
from homebot.grasp import require
from .recipes import Recipes
from .run import run
from .plan import audit

class Robot(Station):
    """Loaded motions are commissioned by the integrator in the same dual-arm planning scene."""
    clock=staticmethod(time.monotonic)
    def __init__(self,cfg):
        super().__init__(cfg,Job(**cfg['job']),True)
        self.nav=ActionClient(self,NavigateToPose,cfg['nav_action'])
        self.services={name:self.create_client(Trigger,path) for name,path in cfg['skills'].items()}
        self.create_subscription(String,cfg['topics']['proof'],lambda m:self.update('proof',m),1)
        self.default_timeout=cfg['timeout']
    def validate_station(self,key):
        pose=self.cfg['stations'][key]
        require(len(pose)==3 and all(math.isfinite(x) for x in pose),'invalid station pose')
        require(self.nav.wait_for_server(timeout_sec=2.),'Nav2 unavailable')
    def validate_motion(self,key):
        require(self.services[key].wait_for_service(timeout_sec=2.),'missing skill '+key)
    def goto(self,key,budget):
        x,y,yaw=self.cfg['stations'][key]
        req=NavigateToPose.Goal()
        req.pose.header.frame_id=self.cfg['map_frame']
        req.pose.header.stamp=self.get_clock().now().to_msg()
        req.pose.pose.position.x=float(x)
        req.pose.pose.position.y=float(y)
        req.pose.pose.orientation.z=math.sin(yaw/2)
        req.pose.pose.orientation.w=math.cos(yaw/2)
        self.cfg['timeout']=min(budget,self.default_timeout)
        self.call(self.nav,req)
    def motion(self,key,budget):
        self.cfg['timeout']=min(budget,self.default_timeout)
        result=self.wait(self.services[key].call_async(Trigger.Request()))
        require(result.success,'skill failed '+key)
    def gripper(self,h,gap,budget):
        self.cfg['timeout']=min(budget,self.default_timeout)
        self.jaw(h,gap)
    def guard(self,h,width,budget):
        self.cfg['timeout']=min(budget,self.default_timeout)
        v=self.contact(h)
        require(0<v['left_n']<=self.job.pad_limit and 0<v['right_n']<=self.job.pad_limit
                and 0<=v['slip']<=self.job.slip_limit and v['gap']>0
                and abs(v['gap']-width)<=self.job.tolerance,'unstable object')
    def confirm(self,key,budget):
        self.cfg['timeout']=min(budget,self.default_timeout)
        v,_=self.next_sample('proof')
        require(v['checks'].get(key) is True,'missing confirmation '+key)

def main():
    p=argparse.ArgumentParser()
    p.add_argument('config')
    p.add_argument('timings')
    p.add_argument('log')
    p.add_argument('--execute',action='store_true',required=True)
    args=p.parse_args()
    cfg=json.loads(Path(args.config).read_text())
    data=json.loads(Path(args.timings).read_text())
    require(cfg['run'] and cfg['run']!='demo-only' and cfg['commissioned'] is True
            and cfg['scene_verified'] is True and 0<cfg['timeout']<=60 and 1<=len(cfg['arms'])<=2,
            'invalid station')
    require(all(0<float(a['effort'])<math.inf for a in cfg['arms'].values()),'no effort limits')
    rclpy.init(args=[])
    robot=Robot(cfg)
    try:
        with open(args.log,'x') as f:
            log=run(data,Recipes(cfg,robot),limit=len(cfg['arms']))
            json.dump(log,f,indent=2)
        print(json.dumps(audit(log),indent=2))
        return 0 if log['incident_free'] else 1
    except BaseException:
        robot.halt()
        raise
    finally:
        robot.destroy_node()
        rclpy.shutdown()

if __name__=='__main__':raise SystemExit(main())
