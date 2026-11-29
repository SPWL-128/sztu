#!/usr/bin/env python3
"""Exercise the README's actual EGO launch with jie-generated 3D global paths.
Synthetic odometry / cloud / clock; no robot or RL controller is launched.
"""
import json
import copy
import os
from pathlib import Path
import signal
import subprocess
import tempfile
import time

import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, DurabilityPolicy
from geometry_msgs.msg import PointStamped, PoseStamped
from nav_msgs.msg import Odometry, Path as NavPath
from octomap_msgs.msg import Octomap
from quadrotor_msgs.msg import PositionCommand
from rosgraph_msgs.msg import Clock
from sensor_msgs.msg import PointCloud2, PointField
from sensor_msgs_py.point_cloud2 import create_cloud
from std_msgs.msg import Bool, Header
from traj_utils.msg import Bspline
from test_octomap import make_scene


def main():
    tmp=Path(tempfile.mkdtemp(prefix='unitree_ego_reference_'));pcd=tmp/'stairs.pcd';make_scene(pcd)
    with pcd.open('rb') as f:
        while not f.readline().startswith(b'DATA'):pass
        scene=np.fromfile(f,np.float32).reshape(-1,3)
    rclpy.init();n=Node('ego_reference_test')
    processes=[];logs=[]
    def launch(args,name):
        log=(tmp/name).open('w');logs.append(log)
        processes.append(subprocess.Popen(['ros2','launch']+args,stdout=log,stderr=log,start_new_session=True))
    pubs={key:n.create_publisher(kind,topic,10) for key,kind,topic in [
        ('odom',Odometry,'/test/odom'),('cloud',PointCloud2,'/test/cloud'),('clock',Clock,'/clock'),
        ('start',PointStamped,'/start_point'),('goal',PoseStamped,'/goal_pose')]}
    latched=QoSProfile(depth=1,durability=DurabilityPolicy.TRANSIENT_LOCAL)
    path_pub=n.create_publisher(NavPath,'/planned_path',latched)
    state={'map':False,'path':None,'local_path':None,'local_paths':0,'spline':None,'ready':False,
           'trajectory_valid':False,'commands':0,'command':None,'splines':0,'invalid_events':0,'empty_events':0}
    def spline(m):state.update(spline=m,splines=state['splines']+1)
    def command(m):state.update(command=m,commands=state['commands']+1)
    def local_path(m):
        state.update(local_path=m,local_paths=state['local_paths']+1)
        if not m.poses:state['empty_events']+=1
    def ready(m):
        state['ready']=m.data
        if not m.data:state['invalid_events']+=1
    subs=[n.create_subscription(Octomap,'/octomap',lambda m:state.update(map=True),latched),
          n.create_subscription(NavPath,'/planned_path',lambda m:state.update(path=m),latched),
          n.create_subscription(NavPath,'/navigation/local_trajectory',local_path,10),
          n.create_subscription(Bspline,'/planning/bspline',spline,10),
          n.create_subscription(Bool,'/navigation/planner_ready',ready,10),
          n.create_subscription(Bool,'/planning/trajectory_valid',lambda m:state.update(trajectory_valid=m.data),10),
          n.create_subscription(PositionCommand,'/planning/pos_cmd',command,10)]
    fields=[PointField(name=k,offset=i*4,datatype=PointField.FLOAT32,count=1) for i,k in enumerate('xyz')]
    sim=100.;position=np.array([.4,0.,.35]);ticks=0;block_current_position=False
    def step(cloud=True,advance=True):
        nonlocal sim,ticks
        if advance:sim+=.05
        stamp=Clock();stamp.clock.sec=int(sim);stamp.clock.nanosec=int((sim-int(sim))*1.e9)
        pubs['clock'].publish(stamp)
        odom=Odometry();odom.header=Header(stamp=stamp.clock,frame_id='map');odom.child_frame_id='base'
        odom.pose.pose.position.x,odom.pose.pose.position.y,odom.pose.pose.position.z=map(float,position)
        odom.pose.pose.orientation.w=1.;pubs['odom'].publish(odom)
        if cloud and ticks%2==0:
            a=scene[np.linalg.norm(scene[:,:2]-position[:2],axis=1)<4.]
            if block_current_position:
                cube=np.array(np.meshgrid(*([np.arange(-.16,.17,.04)]*3))).reshape(3,-1).T
                a=np.vstack((a,cube+position))
            pubs['cloud'].publish(create_cloud(Header(stamp=stamp.clock,frame_id='map'),fields,a))
        ticks+=1;end=time.monotonic()+.05
        while time.monotonic()<end:rclpy.spin_once(n,timeout_sec=.005)
        for p in processes:
            if p.poll() is not None:raise AssertionError(f'Launch exited: {tmp}')
    def wait_for(predicate,timeout=20,**kwargs):
        end=time.monotonic()+timeout
        while time.monotonic()<end:
            step(**kwargs)
            if predicate():return
        raise AssertionError(f'Timed out: {tmp}, state ready={state["ready"]}, splines={state["splines"]}')
    def spin(duration,**kwargs):
        end=time.monotonic()+duration
        while time.monotonic()<end:step(**kwargs)
    def stopped():
        spin(.5);count=state['commands'];splines=state['splines'];spin(.6)
        assert not state['ready'] and state['commands']==count and state['splines']==splines, 'Old trajectory still executing'
    checks={};smoothness={}
    try:
        launch(['jie_octomap','import_pcd_map.launch.py',f'map_path:={pcd}','use_sim_time:=true','gui:=false'],'jie.log')
        wait_for(lambda:state['map'])
        start=PointStamped();start.header.frame_id='map';start.point.x=.4;start.point.z=.35
        pubs['start'].publish(start);spin(.4)
        goal=PoseStamped();goal.header.frame_id='map';goal.pose.position.x=7.4;goal.pose.position.z=1.55;goal.pose.orientation.w=1.
        pubs['goal'].publish(goal);wait_for(lambda:state['path'] is not None and len(state['path'].poses)>2)
        route=state['path'];assert len(route.poses)>10 and route.poses[-1].pose.position.z>1.4
        route_xyz=np.array([[p.pose.position.x,p.pose.position.y,p.pose.position.z] for p in route.poses])
        rise_edges=np.flatnonzero(np.diff(route_xyz[:,2])>.05)
        assert len(rise_edges),'Canonical global route contains no upward stair edge'
        first_rise=int(rise_edges[0])
        assert np.ptp(route_xyz[:first_rise+1,2])<.06, \
            'Canonical route rose above the lower floor before the first stair edge'
        first_step=route_xyz[first_rise+1]-route_xyz[first_rise]
        assert first_step[2]<=.20001 and np.linalg.norm(first_step[:2])<=.50001, \
            f'Uncertified first stair edge: {first_step}'
        def back_index(end,distance):
            i,length=int(end),0.
            while i>0 and length<distance:
                length+=np.linalg.norm(route_xyz[i]-route_xyz[i-1]);i-=1
            assert length>=distance,f'Route has less than {distance} m before its first stair'
            return i
        # Start well before the first riser so this phase verifies ordinary
        # flat-ground EGO B-spline behavior independently of stair fallback.
        flat_idx=back_index(first_rise,1.05)
        position[:]=route_xyz[flat_idx]
        # Start the actual README launch after the global route is published:
        # tests transient-local late join as well as the executable selection.
        launch(['ego_planner','run_with_liwo.launch.py','flight_type:=3','path_topic:=/planned_path',
                'odom_topic:=/test/odom','cloud_topic:=/test/cloud','frame_id:=map',
                'use_sim_time:=true','rviz:=false'],'ego.log')
        # Before the stair enters the local horizon, normal ground must still
        # use EGO's B-spline and publish its trajectory to traj_server.
        wait_for(lambda:state['ready'] and state['trajectory_valid'] and
                 state['spline'] is not None and state['commands']>2)
        assert max(p.z for p in state['spline'].pos_pts)<.5
        checks['native_launch_and_latched_path']=True
        checks['lower_flat_bspline']=True

        # ICP corrections slightly move every reference point. These refreshes
        # must not emit an empty local path or a transient invalidity message.
        spin(.4)
        invalid_before=state['invalid_events'];empty_before=state['empty_events']
        splines_before=state['splines']
        for i in range(12):
            refreshed=copy.deepcopy(route)
            for p in refreshed.poses:p.pose.position.y+=.002 if i%2 else -.002
            path_pub.publish(refreshed);spin(.25)
        assert state['invalid_events']==invalid_before, 'Reference refresh invalidated planner'
        assert state['empty_events']==empty_before, 'Reference refresh cleared local trajectory'
        assert state['splines']>splines_before+10, 'Reference refresh stopped spline output'
        path_pub.publish(route);spin(.4)
        checks['reference_refresh_without_stop']=True

        # Every phase, including stairs, must produce an optimized cubic spline.
        # Check the published geometry rather than accepting a raw global Path.
        def assert_smooth_path(label):
            a=np.array([[p.pose.position.x,p.pose.position.y,p.pose.position.z]
                        for p in state['local_path'].poses])
            d=np.diff(a,axis=0);length=np.linalg.norm(d,axis=1)
            assert np.max(length)<.025, 'Local curve contains a discrete global edge'
            d=d[length>.002]
            if len(d)>1:
                cosine=np.sum(d[1:]*d[:-1],axis=1)/(np.linalg.norm(d[1:],axis=1)*np.linalg.norm(d[:-1],axis=1))
                angle=float(np.max(np.arccos(np.clip(cosine,-1.,1.))))
                assert angle<.4, 'Sharp local tangent discontinuity'
                smoothness[label]={'max_sample_spacing_m':float(np.max(length)),
                                   'max_adjacent_tangent_angle_rad':angle}
        assert_smooth_path('lower_floor')
        for label,index in [('stair_entry',first_rise),
                            ('stair_middle',int(rise_edges[len(rise_edges)//2]))]:
            position[:]=route_xyz[index]
            before=state['splines'];spin(.4)
            wait_for(lambda:state['ready'] and state['trajectory_valid'] and state['splines']>before+2)
            assert_smooth_path(label)
            assert np.ptp([p.pose.position.z for p in state['local_path'].poses])>.05
            checks[label+'_continuous_bspline']=True
        # Relocate only this synthetic sensor fixture onto the upper platform.
        upper_candidates=np.flatnonzero(route_xyz[:,2]>1.4)
        assert len(upper_candidates),'Route never reaches the upper platform'
        upper_idx=min(int(upper_candidates[0])+1,len(route_xyz)-1)
        position[:]=route_xyz[upper_idx]
        splines_before,commands_before=state['splines'],state['commands']
        wait_for(lambda:state['trajectory_valid'] and state['splines']>splines_before and
                 state['commands']>commands_before+2 and state['spline'] is not None and
                 min(p.z for p in state['spline'].pos_pts)>1.3)
        assert state['command'].header.frame_id=='map'
        assert abs(state['command'].header.stamp.sec-sim)<2, 'traj_server used wall time'
        checks['sim_time_and_map_frame']=True
        checks['upper_floor_height_preserved']=True
        # Reverse the same global route: descending uses exactly the same pipeline.
        reverse=NavPath();reverse.header.frame_id='map';reverse.poses=list(reversed(route.poses))
        position[:]=route_xyz[int(rise_edges[-2])+1]
        path_pub.publish(reverse);spin(.4);before=state['splines']
        wait_for(lambda:state['ready'] and state['trajectory_valid'] and state['splines']>before+2)
        assert_smooth_path('descending')
        assert state['local_path'].poses[-1].pose.position.z<position[2]-.05
        checks['descending_continuous_bspline']=True
        position[:]=route_xyz[upper_idx];path_pub.publish(route);spin(.5)
        empty=NavPath();empty.header.frame_id='map';path_pub.publish(empty);stopped();checks['empty_path_cancels']=True
        path_pub.publish(route);wait_for(lambda:state['ready'])
        wrong=NavPath();wrong.header.frame_id='odom';wrong.poses=route.poses;path_pub.publish(wrong)
        stopped();checks['wrong_frame_cancels']=True
        path_pub.publish(route);wait_for(lambda:state['ready'])
        spin(1.6,cloud=False);assert not state['ready'];checks['cloud_dropout_stops']=True
        wait_for(lambda:state['ready'])
        spin(.5,advance=False);count=state['commands'];spin(.5,advance=False)
        assert state['commands']==count;checks['paused_clock_stops_commands']=True
        # A new live obstacle covering the robot must invalidate all trajectories.
        block_current_position=True;spin(1.5);stopped()
        checks['live_obstacle_stops']=True
        sim=10.;spin(.6);stopped();checks['clock_reset_cancels']=True
        print(json.dumps({'result':'PASS','checks':checks,'smoothness':smoothness,
                          'bsplines':state['splines'],'logs':str(tmp)},indent=2))
    finally:
        for p in processes:
            if p.poll() is None:os.killpg(p.pid,signal.SIGINT)
        for p in processes:
            try:p.wait(timeout=8)
            except subprocess.TimeoutExpired:os.killpg(p.pid,signal.SIGKILL);p.wait()
        for log in logs:log.close()
        n.destroy_node();rclpy.shutdown()


if __name__=='__main__':main()
