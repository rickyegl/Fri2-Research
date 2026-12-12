"""Camera bridge for a registered depth stream in the color optical frame."""
import argparse,json
from pathlib import Path
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Image
from std_msgs.msg import String
from cv_bridge import CvBridge
from message_filters import Subscriber,ApproximateTimeSynchronizer
from .vision import Segmenter
from .evidence import Evidence
from .grasp import require,Reject

class Camera(Node):
    def __init__(self,cfg):
        super().__init__('fri2_evidence')
        self.cfg=cfg
        self.bridge=CvBridge()
        self.track=Evidence(cfg)
        cam=cfg['camera']
        self.model=Segmenter(cam['model'],cam.get('device',0))
        self.pubs={k:self.create_publisher(String,cfg['topics'][k],1)
                   for k in ('observation','placed')}
        self.streams=[Subscriber(self,Image,cam[key],qos_profile=qos_profile_sensor_data)
                      for key in ('color','depth')]
        self.sync=ApproximateTimeSynchronizer(self.streams,4,.025)
        self.sync.registerCallback(self.cb)
    def cb(self,color,depth):
        try:
            stamp=min(m.header.stamp.sec+m.header.stamp.nanosec*1e-9 for m in (color,depth))
            require(color.header.frame_id==depth.header.frame_id==self.cfg['camera']['optical_frame'],
                    'optical frame mismatch')
            require(depth.encoding in ('16UC1','32FC1'),'unsupported depth encoding')
            require(0<=self.get_clock().now().nanoseconds*1e-9-stamp<=self.cfg['job']['max_age'],
                    'stale input')
            bgr=self.bridge.imgmsg_to_cv2(color,'bgr8')
            d=self.bridge.imgmsg_to_cv2(depth,'passthrough').astype(float)
            require(d.shape==bgr.shape[:2] and list(d.shape)==self.cfg['camera']['shape'],
                    'resolution mismatch')
            if depth.encoding=='16UC1':d*=self.cfg['camera']['depth_unit']
            result=self.track.frame(self.model.masks(bgr),d,stamp)
            for k,v in result.items():self.pubs[k].publish(String(data=json.dumps(v,allow_nan=False)))
        except Reject as exc:
            self.track.history.clear()
            self.get_logger().warning(str(exc),throttle_duration_sec=3.)

def main():
    p=argparse.ArgumentParser()
    p.add_argument('config')
    cfg=json.loads(Path(p.parse_args().config).read_text())
    rclpy.init(args=[])
    node=Camera(cfg)
    try:rclpy.spin(node)
    finally:
        node.destroy_node()
        rclpy.shutdown()
if __name__=='__main__':main()
