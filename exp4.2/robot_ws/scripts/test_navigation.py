#!/usr/bin/env python3
"""Actual OctoPlanner + EGO + velocity bridge, with a deterministic kinematic
plant and synthetic localized sensors. This is NOT an RL / Gazebo dynamics test.
Requires an unused ROS_DOMAIN_ID and the navigation overlay.
"""
import json
import math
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
from geometry_msgs.msg import PoseStamped, Twist
from nav_msgs.msg import Odometry
from sensor_msgs.msg import PointCloud2, PointField
from sensor_msgs_py.point_cloud2 import create_cloud
from std_msgs.msg import Header, Bool, String
from rosgraph_msgs.msg import Clock
from octomap_msgs.msg import Octomap
from traj_utils.msg import Bspline
from test_octomap import make_scene


def main():
    tmp=Path(tempfile.mkdtemp(prefix='unitree_navigation_'));pcd=tmp/'stairs.pcd';make_scene(pcd)
    with pcd.open('rb') as f:
        while not f.readline().startswith(b'DATA'):pass
        scene=np.fromfile(f,np.float32).reshape(-1,3)
    log=(tmp/'nodes.log').open('w')
    proc=subprocess.Popen(['ros2','launch','quadruped_navigation','navigation.launch.py',f'map_path:={pcd}',
                           'localization:=false','use_sim_time:=true','cmd_vel_topic:=/navigation/test_cmd_vel'],
                           stdout=log,stderr=log,start_new_session=True)
    rclpy.init();n=Node('navigation_integration_test',parameter_overrides=[rclpy.parameter.Parameter('use_sim_time',value=True)])
    pubs={key:n.create_publisher(kind,topic,10) for key,kind,topic in [
        ('odom',Odometry,'/navigation/odometry'),('pose',Odometry,'/baselink2map'),('correction',Odometry,'/odom2map'),
        ('ready',Bool,'/localization_ready'),('cloud',PointCloud2,'/cloud_registered'),('clock',Clock,'/clock'),
        ('goal',PoseStamped,'/navigation/goal')]}
    state={'cmd':Twist(),'map':False,'splines':0,'status':'','statuses':set(),'max_v':0.,'max_w':0.}
    def command(m):
        state['cmd']=m;state['max_v']=max(state['max_v'],abs(m.linear.x));state['max_w']=max(state['max_w'],abs(m.angular.z))
        assert m.linear.z==0 and m.angular.x==0 and m.angular.y==0,'3D flight command leaked to quadruped'
    def status(m):state.update(status=m.data);state['statuses'].add(m.data)
    subscriptions=[n.create_subscription(Twist,'/navigation/test_cmd_vel',command,10),
        n.create_subscription(Octomap,'/octomap',lambda m:state.update(map=True),QoSProfile(depth=1,durability=DurabilityPolicy.TRANSIENT_LOCAL)),
        n.create_subscription(Bspline,'/navigation/bspline',lambda m:state.update(splines=state['splines']+1),10),
        n.create_subscription(String,'/navigation/status',status,10)]
    fields=[PointField(name=k,offset=i*4,datatype=PointField.FLOAT32,count=1) for i,k in enumerate('xyz')]
    # Begin facing away from the first global segment.  The coordinator must
    # rotate in place by itself before it may command forward travel.
    x,y,yaw=.4,0.,math.pi;sim=100.;ticks=0;trace=[]
    def step(ready=True,cloud=True,advance=True,move=True):
        nonlocal x,y,yaw,sim,ticks
        dt=.05
        if advance:sim+=dt
        clock=Clock();clock.clock.sec=int(sim);clock.clock.nanosec=int((sim-int(sim))*1.e9);pubs['clock'].publish(clock)
        if move and advance:
            cmd=state['cmd'];yaw+=cmd.angular.z*dt;x+=cmd.linear.x*math.cos(yaw)*dt;y+=cmd.linear.x*math.sin(yaw)*dt
        # Smooth body height anticipates the known step edge; no planned path is
        # used by the plant. This models horizontal command tracking only.
        z=.35+sum(.15/(1+math.exp(float(np.clip(-(x-(2+.4*i-.08))/.055,-60,60)))) for i in range(8))
        stamp=clock.clock
        for key,frame,child in [('odom','camera_init','nav_base'),('pose','map','nav_base'),('correction','map','camera_init')]:
            m=Odometry();m.header=Header(stamp=stamp,frame_id=frame);m.child_frame_id=child
            m.pose.pose.orientation.w=1.
            if key!='correction':
                m.pose.pose.position.x=x;m.pose.pose.position.y=y;m.pose.pose.position.z=z
                m.pose.pose.orientation.z=math.sin(yaw/2);m.pose.pose.orientation.w=math.cos(yaw/2)
            pubs[key].publish(m)
        pubs['ready'].publish(Bool(data=ready))
        if cloud and ticks%2==0:
            a=scene[np.linalg.norm(scene[:,:2]-[x,y],axis=1)<4.]
            pubs['cloud'].publish(create_cloud(Header(stamp=stamp,frame_id='camera_init'),fields,a))
        ticks+=1
        end=time.monotonic()+.05
        while time.monotonic()<end:rclpy.spin_once(n,timeout_sec=.005)
        if ticks%10==0:trace.append([sim,x,y,z,state['cmd'].linear.x,state['cmd'].angular.z])
        if proc.poll() is not None:raise RuntimeError((tmp/'nodes.log').read_text()[-6000:])
    def send_goal(xg,yg,zg):
        m=PoseStamped();m.header.frame_id='map';m.header.stamp=n.get_clock().now().to_msg()
        m.pose.position.x=xg;m.pose.position.y=yg;m.pose.position.z=zg;m.pose.orientation.w=1.;pubs['goal'].publish(m)
    def zero():return abs(state['cmd'].linear.x)+abs(state['cmd'].angular.z)<1.e-6
    checks={}
    try:
        for _ in range(60):step(move=False)
        assert state['map'],'OctoMap not received'
        send_goal(7.4,0.,1.55)
        deadline=time.monotonic()+160;injected=False
        while time.monotonic()<deadline and state['status']!='goal reached':
            step()
            if state['splines']>4 and not injected:
                for _ in range(16):step(ready=False,move=False)
                assert zero(),'Localization failure did not stop velocity';checks['localization_stop']=True
                for _ in range(45):step()
                for _ in range(30):step(cloud=False,move=False)
                assert zero(),'Cloud dropout did not stop velocity';checks['cloud_stop']=True
                for _ in range(45):step()
                for _ in range(22):step(advance=False,move=False)
                assert zero(),'Paused clock did not stop velocity';checks['pause_stop']=True
                injected=True
            if ticks%200==0:print(json.dumps({'x':x,'y':y,'status':state['status'],'splines':state['splines']}),flush=True)
        assert state['status']=='goal reached',f'Failed to reach upper platform, x={x:.3f}, y={y:.3f}, status={state["status"]}; log={tmp}'
        assert state['splines']>10,'No real EGO B-splines produced'
        assert state['max_v']<=.350001 and state['max_w']<=.900001
        checks['upper_floor_goal']=True
        send_goal(7.4,0.,4.)
        for _ in range(60):step()
        assert zero(),'Invalid goal retained previous motion';checks['invalid_goal_stop']=True
        sim=10.
        for _ in range(10):step(move=False)
        assert zero() and 'simulation time reset' in state['statuses'];checks['time_reset_stop']=True
        print(json.dumps({'result':'PASS','checks':checks,'bsplines':state['splines'],'max_speed':state['max_v'],
                          'max_yaw_rate':state['max_w'],'end':[x,y],'logs':str(tmp)},indent=2),flush=True)
    finally:
        np.savetxt(tmp/'trace.csv',np.asarray(trace),delimiter=',',header='sim,x,y,z,vx,wz')
        os.killpg(proc.pid,signal.SIGINT)
        try:proc.wait(timeout=8)
        except subprocess.TimeoutExpired:os.killpg(proc.pid,signal.SIGKILL);proc.wait()
        log.close();n.destroy_node();rclpy.shutdown()

if __name__=='__main__':main()
