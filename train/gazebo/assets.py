"""Read the collision STLs and inertial data pinned by the official simulation."""
import argparse
from concurrent.futures import ProcessPoolExecutor
from functools import partial
from hashlib import sha256
import json
from pathlib import Path
import subprocess
from xml.etree import ElementTree as ET

import numpy as np
from scipy.spatial import ConvexHull
import vhacdx

PARENT = '04edfdf29624e846a70b79671d43abd254a4b5e5'
PIN = '777adea0028bb302f058f72911313ff61a1c2395'
UPSTREAM = 'https://github.com/hsr-project/tmc_wrs_gazebo.git'
ROOT = Path('local/upstream/wrs')
CACHE = Path('local/gazebo-shapes')
SUB = 'tmc_wrs_gazebo_worlds/models'


def get_source(root):
    def git(*args):
        return subprocess.check_output(['git','-C',str(root),*args],text=True).strip()
    if not root.exists():
        root.mkdir(parents=True)
        git('init','-q')
        git('remote','add','origin',UPSTREAM)
        git('config','remote.origin.promisor','true')
        git('config','remote.origin.partialclonefilter','blob:none')
        git('fetch','--filter=blob:none','--depth=1','origin',PIN)
        git('sparse-checkout','set','--no-cone',f'/{SUB}/ycb_*/*.sdf',
            f'/{SUB}/ycb_*/meshes/*.stl','/tmc_wrs_gazebo_worlds/README.md')
        git('checkout','--detach',PIN)
    if git('rev-parse','HEAD')!=PIN or git('status','--porcelain','--',SUB):
        raise ValueError('use an unmodified checkout of '+PIN)
    inputs = sorted((root/SUB).glob('ycb_*/*.sdf'))
    if len(inputs)!=79:
        raise ValueError('expected 79 original Gazebo assets')
    return inputs


def load_stl(raw):
    count = int.from_bytes(raw[80:84],'little')
    if len(raw)!=84+50*count:
        raise ValueError('invalid binary STL')
    binary = np.dtype([('normal','<f4',3),('pts','<f4',(3,3)),('flags','<u2')])
    faces = np.frombuffer(raw,dtype=binary,offset=84)['pts'].reshape(-1,3)
    v,ix = np.unique(faces,return_inverse=True,axis=0)
    return v.astype(float),ix.reshape(-1,3)


def hulls(v,f,name):
    # Deep recesses need separate convex pieces. Do not turn a cup into a solid.
    planes = ConvexHull(v).equations
    depth = -(v@planes[:,:3].T+planes[:,3]).max(1)
    vessel = name[4:7] in ('019','024','025','027','029','065')
    if not vessel and depth.max()<=.003:
        return [v],float(depth.max())
    faces = np.column_stack((np.full(len(f),3),f)).astype(np.uint32).ravel()
    parts = vhacdx.compute_vhacd(v,faces,asyncACD=False,maxConvexHulls=32 if vessel else 16,
                                  fillMode='flood',resolution=300000 if vessel else 120000)
    pieces = [p for p,_ in parts if len(p)>=4 and np.linalg.matrix_rank(p-p[0])==3]
    if not pieces:
        raise ValueError(name)
    return pieces,float(depth.max())


def convert(path,cache):
    original = path.read_bytes()
    name = path.parent.name
    link = ET.fromstring(original).find('model/link')
    inertial = link.find('inertial')
    mesh = link.find('collision/geometry/mesh')
    if (mesh.findtext('uri')!=f'model://{name}/meshes/nontextured.stl'
            or mesh.find('scale') is not None
            or any(map(float,link.findtext('collision/pose').split()))):
        raise ValueError('unsupported collision transform '+name)
    src = (path.parent/'meshes/nontextured.stl').read_bytes()
    v,f = load_stl(src)
    pos = np.array(inertial.findtext('pose').split(),float)
    if pos[3:].any():
        raise ValueError('unsupported inertial rotation')
    inertia = [float(inertial.findtext('inertia/i'+a)) for a in ('xx','yy','zz','xy','xz','yz')]
    pieces,recess = hulls(v,f,name)
    center = (v.min(0)+v.max(0))/2
    v = v-center
    pieces = [p-center for p in pieces]
    points = np.vstack(pieces)
    delta = np.max(abs(np.stack((points.min(0)-v.min(0),points.max(0)-v.max(0)))))
    meta = dict(name=name,kg=float(inertial.findtext('mass')),com=(pos[:3]-center).tolist(),
                inertia=inertia,stl_sha256=sha256(src).hexdigest(),sdf_sha256=sha256(original).hexdigest(),
                size=np.ptp(v,axis=0).tolist(),triangles=len(f),parts=len(pieces),
                max_bound_change_mm=round(1000*float(delta),3),recess_mm=round(1000*recess,3))
    np.savez(cache/(name+'.npz'),v=v,f=f,meta=json.dumps(meta),
             **{f'part{i}':p for i,p in enumerate(pieces)})
    return meta


def main():
    p = argparse.ArgumentParser()
    p.add_argument('--root',type=Path,default=ROOT)
    p.add_argument('--cache',type=Path,default=CACHE)
    p.add_argument('--workers',type=int,default=5)
    a = p.parse_args()
    paths = get_source(a.root)
    a.cache.mkdir(parents=True,exist_ok=True)
    rows = []
    with ProcessPoolExecutor(a.workers) as pool:
        for meta in pool.map(partial(convert,cache=a.cache),paths):
            print(meta['name'],meta['parts'],meta['max_bound_change_mm'],flush=True)
            rows.append(meta)
    (a.cache/'assets.json').write_text(json.dumps(dict(parent=PARENT,source=PIN,assets=rows),indent=2)+'\n')


if __name__=='__main__':
    main()
