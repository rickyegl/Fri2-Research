"""Closed-form vertical IK and position-servo targets. No access to dynamic object states."""
import numpy as np
from math import atan2, hypot
from .scene import SIDES,Y,TIP,GAP,LIMITS,DT

def ik(s,xyz,yaw):
    """Downward wrist solution with joint 4 fixed at zero. xyz is finger bottom center."""
    x,y,z=np.asarray(xyz,dtype=float).T
    y=y-Y[s]
    q1=np.arctan2(y,x)
    r=np.hypot(x,y)-.076
    h=z+TIP+.097-.267
    l1,l2=hypot(.0535,.2845),hypot(.0775,.3425)
    c=(r*r+h*h-l1*l1-l2*l2)/(2*l1*l2)
    if np.any(abs(c)>1):
        raise ValueError('outside vertical workspace')
    delta=-np.arccos(c)
    a=np.arctan2(h,r)-np.arctan2(l2*np.sin(delta),l1+l2*c)
    b=atan2(.2845,.0535)-a
    t=atan2(-.3425,.0775)-a-delta
    q=np.stack([q1,b,t-b,q1*0,-t,q1-yaw],axis=-1)
    lo,hi=np.asarray(LIMITS).T
    if not np.isfinite(q).all() or (q<lo).any() or (q>hi).any():
        raise ValueError('joint range')
    return q

# phase name, seconds. Both arms follow the same timing in a shared world.
PHASES=[('settle',.18),('descend',.6),('close',.32),('lift',.62),('hold',.18),
        ('carry',.8),('lower',.62),('release',.28),('retreat',.56),('rest',.5)]

def targets(s,item,disable=False):
    width,_,h=item.size
    yaw=item.yaw+item.yaw_error
    offset=0.
    bottom=max(.002,min(h*.2,.012),h-.074)
    if item.kind in ('cup','dish'):
        offset=(width/2-.003)
        width=.006
        bottom=max(.007,h-.075)
    if item.kind=='utensil':bottom=.0017
    if item.kind=='fruit':bottom=.004
    if item.kind=='bottle':
        width*=.48
        bottom=h*.716
    # For open vessels, grasp one wall. The wall is located along the estimated local x-axis.
    dx=np.array([np.cos(yaw),np.sin(yaw)])*offset
    start=np.asarray(item.xy)+item.error+dx
    goal=np.asarray(item.goal)+dx
    return vertical_path(s,start,goal,yaw,width,bottom,disable)

def vertical_path(s,start,goal,yaw,width,bottom,disable=False):
    """Vertical pinch through explicit pad midpoints at a given tip height."""
    pre=min(GAP[s],width+.023)
    pinch=max(.0005,width-.023)
    if disable:pinch=pre
    top=bottom+.145
    states=[(*start,top,pre),(*start,bottom,pre),(*start,bottom,pinch),
            (*start,top,pinch),(*start,top,pinch),(*goal,top,pinch),
            (*goal,bottom+.0015,pinch),(*goal,bottom+.0015,pre),(*goal,top,pre),(*goal,top,pre)]
    path=[]
    for i,(_,duration) in enumerate(PHASES):
        t=np.linspace(0,1,round(duration/DT)+1)[1:,None]
        f=t**3*(10+t*(-15+6*t))
        path.append(np.asarray(states[max(i-1,0)])*(1-f)+np.asarray(states[i])*f)
    cart=np.concatenate(path)
    q=ik(s,cart[:,:3],yaw)
    return np.column_stack([q,cart[:,3]/2,cart[:,3]/2])

def plan(items,disable=False):
    return np.column_stack([targets(s,o,disable) for s,o in zip(SIDES,items)])
