"""Replay a scene on screen or write a video and RGB-D snapshots without changing the policy."""
import argparse
import json
from pathlib import Path
import shutil
import subprocess
import time
import numpy as np
import mujoco as mj
from .benchmark import DEFAULT_SEED
from .scene import DT, SIDES, sample, scene, ASSETS
from .trial import episode


def main():
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('--seed',type=int,default=DEFAULT_SEED)
    p.add_argument('--scene',type=int,default=0)
    p.add_argument('--camera',choices=['front','top'],default='front')
    p.add_argument('--video',type=Path,help='MP4, 25 fps, requires ffmpeg')
    p.add_argument('--rgbd',type=Path,help='directory for calibrated RGB, depth and geom segmentation')
    p.add_argument('--export',type=Path,help='save a portable MJCF directory and exit')
    p.add_argument('--open-control',action='store_true')
    args=p.parse_args()
    if args.export:
        args.export.mkdir(parents=True,exist_ok=False)
        shutil.copytree(ASSETS,args.export/'assets')
        xml=scene([sample(args.seed,args.scene,s) for s in SIDES],meshdir='assets')
        from .trial import initial
        items=[sample(args.seed,args.scene,s) for s in SIDES]
        _,d,_=initial(items,args.open_control)
        key='<keyframe><key name="start" qpos="{}" ctrl="{}"/></keyframe>'.format(
            ' '.join(map(str,d.qpos)), ' '.join(map(str,d.ctrl)))
        (args.export/'scene.xml').write_text(xml.replace('</mujoco>',key+'</mujoco>'))
        return
    if args.rgbd:args.rgbd.mkdir(parents=True,exist_ok=False)
    renderer=writer=viewer=None
    prev=None
    start=0.
    def tick(m,d,n,phase):
        nonlocal renderer,writer,viewer,prev,start
        if not args.video and not args.rgbd:
            if viewer is None:
                from mujoco.viewer import launch_passive
                viewer=launch_passive(m,d)
                viewer.cam.type=mj.mjtCamera.mjCAMERA_FIXED
                viewer.cam.fixedcamid=m.camera(args.camera).id
                start=time.monotonic()
            if not viewer.is_running():raise KeyboardInterrupt
            if n%8==0:
                viewer.sync()
                time.sleep(max(0,start+n*DT-time.monotonic()))
            return
        snapshot=args.rgbd and phase!=prev
        prev=phase
        frame=args.video and n%20==0
        if not snapshot and not frame:return
        if renderer is None:renderer=mj.Renderer(m,height=720,width=1280)
        renderer.update_scene(d,camera=args.camera)
        rgb=renderer.render().copy()
        if frame:
            if writer is None:
                writer=subprocess.Popen(['ffmpeg','-v','error','-n','-f','rawvideo','-s','1280x720',
                    '-pix_fmt','rgb24','-r','25','-i','-','-an','-c:v','libx264',
                    '-pix_fmt','yuv420p','-crf','18','-movflags','+faststart',str(args.video)],
                    stdin=subprocess.PIPE)
            writer.stdin.write(rgb.tobytes())
        if snapshot:
            renderer.enable_depth_rendering()
            depth=renderer.render().copy()
            renderer.disable_depth_rendering()
            renderer.enable_segmentation_rendering()
            seg=renderer.render().copy()
            renderer.disable_segmentation_rendering()
            cam=m.camera(args.camera).id
            f=360/np.tan(np.deg2rad(m.cam_fovy[cam])/2)
            T=np.eye(4)
            T[:3,:3]=d.cam_xmat[cam].reshape(3,3)@np.diag([1,-1,-1])
            T[:3,3]=d.cam_xpos[cam]
            masks=np.stack([np.isin(seg[:,:,0],np.where(m.geom_bodyid==m.body(s+'item').id)[0])
                        & (seg[:,:,1]==int(mj.mjtObj.mjOBJ_GEOM)) for s in SIDES])
            np.savez_compressed(args.rgbd/f'{n:04d}-{phase}.npz',rgb=rgb,depth_m=depth,
                segmentation=seg,object_masks=masks,intrinsics=[f,f,639.5,359.5],
                world_from_camera=T,time_s=n*DT)
    try:
        rows=episode(args.seed,args.scene,disable=args.open_control,callback=tick)
        print(json.dumps(rows,indent=2))
    finally:
        if viewer is not None:viewer.close()
        if renderer is not None:renderer.close()
        if writer is not None:
            writer.stdin.close()
            if writer.wait():raise RuntimeError('video encoding failed')

if __name__=='__main__':main()
