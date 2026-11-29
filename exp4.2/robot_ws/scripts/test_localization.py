#!/usr/bin/env python3
"""CPU integration test; generates its PCD in /tmp and starts only the localizer.
Run with navigation overlay sourced and an unused ROS_DOMAIN_ID.
"""
import json
import argparse
import os
from pathlib import Path
import signal
import subprocess
import tempfile
import time
import numpy as np
import rclpy
from rclpy.node import Node
from nav_msgs.msg import Odometry
from std_msgs.msg import Bool
from sensor_msgs.msg import PointCloud2, PointField
from geometry_msgs.msg import PoseWithCovarianceStamped
from sensor_msgs_py.point_cloud2 import create_cloud
from std_msgs.msg import Header
from ament_index_python.packages import get_package_prefix


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('--map-path', type=Path)
    args = parser.parse_args()
    rng = np.random.default_rng(18)
    # Asymmetric room: horizontal surfaces plus three differently sized walls.
    points = []
    for axis, value, lo, hi in [(0, -3., [-3,-2,0],[-3,4,2.6]),
                               (1, -2.,[-3,-2,0],[5,-2,2.6]),
                               (1,4.,[-3,4,0],[1,4,2.1]),
                               (2,0.,[-3,-2,0],[5,4,0]),
                               (0,1.5,[1.5,.3,0],[1.5,1.4,1.2])]:
        a = rng.uniform(lo, hi, (2400,3)); a[:,axis] = value; points.append(a)
    target = np.vstack(points).astype(np.float32)
    if args.map_path:
        with args.map_path.open('rb') as f:
            while not f.readline().startswith(b'DATA binary'):
                if f.tell() > 8192: raise ValueError('Expected binary XYZI PCD from FAST-LIO')
            target = np.fromfile(f, np.float32).reshape(-1, 4)[:, :3]
        target = target[(target[:,0]>-3)&(target[:,0]<6)&(target[:,1]>-7)&(target[:,1]<2)]
        target = target[::max(1, len(target)//12000)]
    yaw = .23
    rot = np.array([[np.cos(yaw),-np.sin(yaw),0],[np.sin(yaw),np.cos(yaw),0],[0,0,1]])
    translation = np.array([.7,-.4,.12])
    source = ((target-translation)@rot).astype(np.float32)
    tmp = Path(tempfile.mkdtemp(prefix='unitree_localization_'))
    map_file = tmp/'scene.pcd'
    with map_file.open('wb') as f:
        f.write(('VERSION .7\nFIELDS x y z\nSIZE 4 4 4\nTYPE F F F\nCOUNT 1 1 1\n'
                 f'WIDTH {len(target)}\nHEIGHT 1\nPOINTS {len(target)}\nDATA binary\n').encode())
        f.write(target.tobytes())
    if args.map_path:
        map_file = args.map_path.resolve()
    config = tmp/'config.yaml'
    config.write_text('''open3d_global_localization:
  ros__parameters:
    base_frame: nav_base
    odom_child_frame: body
    odom_child_to_base: [-0.0739316393450107, 0.02329, -0.24207609775444916, 0.0, -44.97718691776963, 0.0]
    pcd_queue_size: 2
    minimum_scan_frames: 2
    localization_interval: 0.3
    minimum_source_points: 100
    minimum_target_points: 100
    freshness_timeout: 1.5
    publish_debug_clouds: false
    initial_pose_is_map_to_odom: true
''')
    log=(tmp/'node.log').open('w')
    exe=Path(get_package_prefix('open3d_loc'))/'lib/open3d_loc/global_localization_node'
    proc=subprocess.Popen([str(exe),'--ros-args','--params-file',str(config),'-p',f'map_path:={map_file}'],stdout=log,stderr=log)
    rclpy.init(); n=Node('localization_integration_test')
    odom_pub=n.create_publisher(Odometry,'/Odometry',10)
    scan_pub=n.create_publisher(PointCloud2,'/cloud_registered',10)
    state={'ready':False,'map':None,'local':None}
    subs=[n.create_subscription(Bool,'/localization_ready',lambda m:state.update(ready=m.data),10),
          n.create_subscription(Odometry,'/odom2map',lambda m:state.update(map=m),10),
          n.create_subscription(Odometry,'/navigation/odometry',lambda m:state.update(local=m),10)]
    fields=[PointField(name=k,offset=4*i,datatype=PointField.FLOAT32,count=1) for i,k in enumerate('xyz')]
    def tick(scans=True):
        stamp=n.get_clock().now().to_msg()
        o=Odometry();o.header.frame_id='camera_init';o.child_frame_id='body';o.header.stamp=stamp
        o.pose.pose.orientation.y=np.sin(.785/2);o.pose.pose.orientation.w=np.cos(.785/2)
        odom_pub.publish(o)
        if scans: scan_pub.publish(create_cloud(Header(stamp=stamp,frame_id='camera_init'),fields,source))
        rclpy.spin_once(n,timeout_sec=.04)
        if proc.poll() is not None: raise RuntimeError((tmp/'node.log').read_text())
    try:
        deadline=time.monotonic()+60
        while time.monotonic()<deadline and not state['ready']: tick()
        assert state['ready'], 'ICP did not initialize: '+(tmp/'node.log').read_text()
        for _ in range(10):tick()
        pose=state['map'].pose.pose
        error=float(np.linalg.norm(np.array([pose.position.x,pose.position.y,pose.position.z])-translation))
        assert error<.05, error
        q=pose.orientation
        yaw_error=abs(2*np.arctan2(q.z,q.w)-yaw)
        assert yaw_error<.02, yaw_error
        base=state['local'].pose.pose
        assert abs(base.orientation.y)<1.e-6,'IMU tilt not removed from base orientation'
        assert abs(base.position.y-.02329)<1.e-6,'extrinsic translation missing'
        deadline=time.monotonic()+2.8
        while time.monotonic()<deadline: tick(False)
        assert not state['ready'],'old scans kept localization valid'
        deadline=time.monotonic()+8
        while time.monotonic()<deadline and not state['ready']:tick()
        assert state['ready'],'fresh scan recovery failed'
        source += 1000.0
        deadline=time.monotonic()+3
        while time.monotonic()<deadline:tick()
        assert not state['ready'],'non-overlapping scans accepted'
        print(json.dumps({'result':'PASS','translation_error_m':error,'yaw_error_rad':float(yaw_error),
                          'extrinsic':True,'scan_dropout':True,'recovery':True,'wrong_scan':True,'logs':str(tmp)},indent=2))
    finally:
        proc.send_signal(signal.SIGINT)
        try:proc.wait(timeout=5)
        except subprocess.TimeoutExpired:proc.kill();proc.wait()
        log.close(); n.destroy_node();rclpy.shutdown()

if __name__=='__main__':main()
