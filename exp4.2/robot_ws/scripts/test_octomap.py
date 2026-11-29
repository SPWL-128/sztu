#!/usr/bin/env python3
"""Integration: import PCD -> actual jie OctoMap -> grounded A* across stairs.
Synthetic map lives in /tmp. Optional --map-path --start/--goal tests a user map.
"""
import argparse
import json
from pathlib import Path
import signal
import subprocess
import tempfile
import time
import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, DurabilityPolicy
from nav_msgs.msg import Path as NavPath
from geometry_msgs.msg import PointStamped, PoseStamped
from octomap_msgs.msg import Octomap
from jie_map_msgs.srv import GetNavigationMapMeta


def make_scene(path):
    points=[]
    # A measured floor, a staircase with eight risers, then an upper platform.
    for x in np.arange(.02,8.0,.04):
        height=0 if x<2. else min(1.2,(int((x-2.)/.4)+1)*.15)
        for y in np.arange(-1.2,1.2,.04):points.append((x,y,height))
    for x in np.arange(2.,5.01,.4):
        height=min(1.2,(round((x-2.)/.4)+1)*.15)
        for y in np.arange(-1.2,1.2,.04):
            for z in np.arange(height-.15,height,.04):points.append((x,y,z))
    for x in np.arange(9.,10.,.04):
        for y in np.arange(-1.,1.,.04):points.append((x,y,1.2))
    # Vertical column forces a genuine detour on the lower floor.
    for x in np.arange(.85,1.25,.04):
        for y in np.arange(-.25,.25,.04):
            for z in np.arange(.0,1.1,.04):points.append((x,y,z))
    a=np.asarray(points,np.float32)
    with path.open('wb') as f:
        f.write(('VERSION .7\nFIELDS x y z\nSIZE 4 4 4\nTYPE F F F\nCOUNT 1 1 1\n'
                 f'WIDTH {len(a)}\nHEIGHT 1\nPOINTS {len(a)}\nDATA binary\n').encode());f.write(a.tobytes())


def main():
    p=argparse.ArgumentParser();p.add_argument('--map-path',type=Path)
    p.add_argument('--path-topic',default='/planned_path',help='Also test replacement of the /pct_path publisher')
    p.add_argument('--start',type=float,nargs=3,default=[.4,0,.35]);p.add_argument('--goal',type=float,nargs=3,default=[7.4,0,1.55])
    args=p.parse_args();tmp=Path(tempfile.mkdtemp(prefix='unitree_octomap_'))
    path=args.map_path.resolve() if args.map_path else tmp/'stairs.pcd'
    if not args.map_path:make_scene(path)
    log=(tmp/'nodes.log').open('w')
    proc=subprocess.Popen(['ros2','launch','jie_octomap','import_pcd_map.launch.py',f'map_path:={path}',
                           f'path_topic:={args.path_topic}','use_sim_time:=false','gui:=false'],stdout=log,stderr=log,start_new_session=True)
    rclpy.init();n=Node('octomap_integration_test');state={'map':False,'path':None}
    qos=QoSProfile(depth=1,durability=DurabilityPolicy.TRANSIENT_LOCAL)
    subs=[n.create_subscription(Octomap,'/octomap',lambda m:state.update(map=len(m.data)>0),qos),
          n.create_subscription(NavPath,args.path_topic,lambda m:state.update(path=m),qos)]
    meta_client=n.create_client(GetNavigationMapMeta,'/jie_path_node/get_meta')
    start=n.create_publisher(PointStamped,'/start_point',10);goal=n.create_publisher(PoseStamped,'/goal_pose',10)
    def spin(duration):
        end=time.monotonic()+duration
        while time.monotonic()<end:rclpy.spin_once(n,timeout_sec=.1)
    def send_goal(xyz):
        state['path']=None
        a=PointStamped();a.header.frame_id='map';a.header.stamp=n.get_clock().now().to_msg()
        a.point.x,a.point.y,a.point.z=map(float,args.start);start.publish(a);spin(.3)
        b=PoseStamped();b.header=a.header;b.pose.position.x,b.pose.position.y,b.pose.position.z=map(float,xyz);b.pose.orientation.w=1.;goal.publish(b)
        end=time.monotonic()+90
        while time.monotonic()<end and state['path'] is None:rclpy.spin_once(n,timeout_sec=.1)
        assert state['path'] is not None,'No planner response: '+(tmp/'nodes.log').read_text()
        return state['path']
    try:
        end=time.monotonic()+60
        while time.monotonic()<end and not state['map']:rclpy.spin_once(n,timeout_sec=.1)
        assert state['map'],'Map import failed: '+(tmp/'nodes.log').read_text()
        end=time.monotonic()+10
        while time.monotonic()<end and not meta_client.wait_for_service(timeout_sec=.1):
            rclpy.spin_once(n,timeout_sec=.1)
        assert meta_client.service_is_ready(),'Planner metadata service unavailable'
        meta_future=meta_client.call_async(GetNavigationMapMeta.Request())
        while time.monotonic()<end and not meta_future.done():rclpy.spin_once(n,timeout_sec=.1)
        assert meta_future.done(),'Planner metadata service timed out'
        meta=meta_future.result();assert meta.success,meta.message
        assert abs(meta.planning_radius-.40)<1.e-6,meta.planning_radius
        assert abs(meta.robot_radius-.22)<1.e-6,meta.robot_radius
        spin(1)
        plan=send_goal(args.goal)
        assert plan.header.frame_id=='map','Global path must retain the map frame'
        assert len(plan.poses)>2,'No connected stair route: '+(tmp/'nodes.log').read_text()
        a=np.array([[v.pose.position.x,v.pose.position.y,v.pose.position.z] for v in plan.poses])
        assert np.linalg.norm(a[-1]-args.goal)<.55
        assert np.max(np.abs(np.diff(a[:,2])))<=.20001,'Step height exceeded'
        step_mask=np.abs(np.diff(a[:,2]))>.05
        if np.any(step_mask):
            step_xy=np.linalg.norm(np.diff(a[:,:2],axis=0)[step_mask],axis=1)
            assert np.all(step_xy<=.50001),'A stair transition exceeded its certified 0.5 m span'
        if not args.map_path:
            assert a[:,2].max()-a[:,2].min()>1.0,'Planner stayed on the wrong floor'
            # The lower floor is flat. A height tolerance must not let A*
            # climb through free air while going around the vertical column.
            lower=a[a[:,0]<1.95,2]
            assert np.ptp(lower)<.06,'Planner used a false vertical detour before the stairs'
            assert np.max(np.abs(a[:,1]))>.45,'Obstacle detour missing'
            # Can't snap a floating target several metres down onto another floor.
            bad=send_goal([7.,0,4.]);assert len(bad.poses)==0,'Stale path retained for invalid goal'
            bad=send_goal([9.5,0,1.55]);assert len(bad.poses)==0,'Planner crossed a missing-floor gap'
        np.savetxt(tmp/'path.csv',a,delimiter=',',header='x,y,z')
        print(json.dumps({'result':'PASS','path_topic':args.path_topic,'planning_radius':meta.planning_radius,
                          'waypoints':len(a),'height_change':float(a[-1,2]-a[0,2]),
                          'length_m':float(np.linalg.norm(np.diff(a,axis=0),axis=1).sum()),'logs':str(tmp)},indent=2))
    finally:
        import os
        os.killpg(proc.pid,signal.SIGINT)
        try:proc.wait(timeout=8)
        except subprocess.TimeoutExpired:os.killpg(proc.pid,signal.SIGKILL);proc.wait()
        log.close();n.destroy_node();rclpy.shutdown()

if __name__=='__main__':main()
