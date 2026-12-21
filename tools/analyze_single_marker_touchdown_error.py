#!/usr/bin/env python3
"""Estimate marker-relative horizontal error at touchdown for a single-marker landing.

Usage (ROS 2 sourced, pyulog available):
  analyze_single_marker_touchdown_error.py <landing_XXXX_0.db3> <matching ULog>

The last ID 0 pose before each ground contact gives the marker offset in the body
frame; the ground-truth UAV drift in the ULog between that pose and the contact is
subtracted. Bag and ULog clocks differ, so times are aligned piecewise-linearly on
shared PX4 nav_state transitions.
"""
import math
import sqlite3
import sys

import numpy as np
from rclpy.serialization import deserialize_message
from rosidl_runtime_py.utilities import get_message
from pyulog import ULog
db, ulg = sys.argv[1], sys.argv[2]
c=sqlite3.connect(db)
types={n:t for n,t in c.execute('select name,type from topics')}
def rows(topic):
    q='select m.timestamp,m.data from messages m join topics t on t.id=m.topic_id where t.name=? order by m.timestamp'
    cls=get_message(types[topic])
    for ts,d in c.execute(q,(topic,)): yield ts/1e9, deserialize_message(d,cls)
t0=next(rows('/fmu/out/vehicle_status_v1'))[0]
nav=[(t-t0,m.nav_state) for t,m in rows('/fmu/out/vehicle_status_v1')]
bag_anchor=[]; last=None
for t,n in nav:
    if n!=last: bag_anchor.append((t,n)); last=n
u=ULog(ulg); us=u.start_timestamp
d={x.name:x.data for x in u.data_list}
vs=d['vehicle_status']; ut=(vs['timestamp']-us)/1e6
ul_anchor=[]; last=None
for t,n in zip(ut,vs['nav_state']):
    if n!=last and t>0: ul_anchor.append((float(t),int(n))); last=n
b=[t for t,n in bag_anchor if t>100]; ul=[t for t,n in ul_anchor if 100<t<1000]
k=min(len(b),len(ul)); b=np.array(b[:k]); ul=np.array(ul[:k])
print('anchors bag',b.round(2),'ulog',ul.round(2))
bag2ul=lambda t: np.interp(t,b,ul)
ul2bag=lambda t: np.interp(t,ul,b)
g=d['vehicle_local_position_groundtruth']; gt=(g['timestamp']-us)/1e6
ok=(gt>0)&(gt<1e5)
gt,gx,gy,galt=gt[ok],g['x'][ok],g['y'][ok],-g['z'][ok]
lp=list(rows('/fmu/out/vehicle_local_position_v1'))
lp_t=np.array([t-t0 for t,_ in lp]); head=np.array([m.heading for _,m in lp])
poses=[(t-t0,m) for t,m in rows('/uav/aruco/target_pose')]
pt=np.array([t for t,_ in poses])
states=[]; last=None
for t,m in rows('/uav/aruco/landing_state'):
    if m.data!=last: states.append((t-t0,m.data)); last=m.data
# contacts from ULog (alt <0.03 crossing) after offboard
off_ul=ul[0]
cont=[gt[i] for i in range(1,len(gt)) if gt[i]>off_ul and galt[i]<0.03<=galt[i-1]]
print('ulog contacts',[round(float(x),2) for x in cont])
def marker_ned(m,t):
    p=m.pose.position
    f,l=-p.y,-p.x            # camera optical -> body FLU (camera at body centre)
    psi=float(np.interp(t,lp_t,head))
    vec=np.array([f*math.cos(psi)+l*math.sin(psi), f*math.sin(psi)-l*math.cos(psi)])
    return vec,(f,l),p.z
res=[]
for ci,tc_ul in enumerate(cont):
    tc_bag=float(ul2bag(tc_ul))
    prior=[(t,m) for t,m in poses if t<=tc_bag]
    if not prior: continue
    tl,ml=prior[-1]
    vec,(f,l),z=marker_ned(ml,tl)
    # UAV displacement from last pose to contact (ground truth)
    tl_ul=float(bag2ul(tl))
    dx=np.interp(tc_ul,gt,gx)-np.interp(tl_ul,gt,gx); dy=np.interp(tc_ul,gt,gy)-np.interp(tl_ul,gt,gy)
    at_contact=vec-np.array([dx,dy])
    state=[s for t,s in states if t<=tc_bag]
    print(f'contact{ci+1}: ulog {tc_ul:.2f}s bag {tc_bag:.2f}s state={state[-1] if state else None}')
    print(f'   last marker pose {tc_bag-tl:.2f}s before contact: cam z={z:.3f} m, body forward={f:+.3f} left={l:+.3f}  |e|={math.hypot(f,l):.3f} m')
    print(f'   gt xy at contact=({np.interp(tc_ul,gt,gx):.3f},{np.interp(tc_ul,gt,gy):.3f})')
    print(f'   UAV drift since then (GT NED) = ({dx:+.3f},{dy:+.3f}) m -> est. marker-relative error at contact = {np.linalg.norm(at_contact):.3f} m')
    res.append((tc_ul,tc_bag,tc_bag-tl,z,math.hypot(f,l),float(np.linalg.norm(at_contact)),state[-1] if state else None))
# also error at blind latch time
for t,s in states:
    if s in('blind_final_descent',):
        prior=[(tt,m) for tt,m in poses if tt<=t]
        if prior:
            tt,m=prior[-1]; vec,(f,l),z=marker_ned(m,tt)
            print(f'at latch {s} t={t:.2f}: last pose {t-tt:.2f}s earlier, camz={z:.3f} fwd={f:+.3f} left={l:+.3f} |e|={math.hypot(f,l):.3f}')
