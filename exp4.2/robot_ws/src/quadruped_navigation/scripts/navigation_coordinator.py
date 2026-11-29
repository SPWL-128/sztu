#!/usr/bin/env python3
"""Map goal -> OctoPlanner -> LIO-frame EGO route -> body-frame RL Twist.
The velocity controller follows the validated EGO spline geometry, not the global
route. Vertical reference is used to retain the correct floor, never as vz.
"""
import math
import time
import numpy as np
import rclpy
from rclpy.clock import Clock, ClockType
from rclpy.node import Node
from rclpy.qos import QoSProfile, DurabilityPolicy, qos_profile_sensor_data
from std_msgs.msg import Bool, String
from std_srvs.srv import Trigger
from geometry_msgs.msg import PoseStamped, PointStamped, Twist
from std_msgs.msg import Float32MultiArray
from nav_msgs.msg import Odometry, Path


def xyz(p):
    return np.array([p.x,p.y,p.z],dtype=float)


def rotation(q):
    a=np.array([q.x,q.y,q.z,q.w]);n=np.linalg.norm(a)
    if not np.isfinite(n) or n<1.e-8:raise ValueError('Invalid quaternion')
    x,y,z,w=a/n
    return np.array([[1-2*(y*y+z*z),2*(x*y-z*w),2*(x*z+y*w)],
                     [2*(x*y+z*w),1-2*(x*x+z*z),2*(y*z-x*w)],
                     [2*(x*z-y*w),2*(y*z+x*w),1-2*(x*x+y*y)]])


def project(path,p):
    if len(path)==1:return 0,path[0].copy(),float(np.linalg.norm(path[0]-p))
    a=path[:-1];d=path[1:]-a
    u=np.clip(np.sum((p-a)*d,axis=1)/np.maximum(np.sum(d*d,axis=1),1.e-12),0.,1.)
    q=a+u[:,None]*d;j=int(np.argmin(np.sum((q-p)**2,axis=1)))
    return j+1,q[j],float(np.linalg.norm(q[j]-p))


class Coordinator(Node):
    def __init__(self):
        super().__init__('navigation_coordinator')
        def param(n,d):return self.declare_parameter(n,d).value
        self.frame=param('local_frame','camera_init')
        self.speed=param('max_speed',.35)
        self.max_yaw=param('max_yaw_rate',.6);self.accel=param('max_acceleration',.5)
        self.lookahead=param('lookahead',.35);self.goal_xy=param('goal_xy_tolerance',.18)
        self.goal_z=param('goal_z_tolerance',.20);self.timeout=param('input_timeout',1.0)
        self.output_enabled=param('publish_cmd_vel',True)
        self.alignment_yaw_rate=param('alignment_yaw_rate',.9)
        self.local_failure_timeout=param('local_failure_timeout',5.0)
        self.global_response_timeout=param('global_response_timeout',120.0)
        self.goal_yaw_tolerance=param('goal_yaw_tolerance',.12)
        self.reach_radius=param('goal_reach_radius',.30)
        self.arrival_mode=param('arrival_mode','improved')
        self.brake_decel=param('brake_decel',.50)
        self.final_align=param('final_align',True)
        self.final_align_timeout=param('final_align_timeout',30.0)
        self.align_since=None;self.arrival_latched=False
        self.local_failure_since=None
        self.cmd=self.create_publisher(Twist,param('cmd_vel_topic','/cmd_vel'),10)
        self.status=self.create_publisher(String,'/navigation/status',10)
        self.route_pub=self.create_publisher(Path,'/navigation/global_path_local',QoSProfile(depth=1,durability=DurabilityPolicy.TRANSIENT_LOCAL))
        self.start_pub=self.create_publisher(PointStamped,'/start_point',10)
        self.goal_pub=self.create_publisher(PoseStamped,'/goal_pose',10)
        self.arrived_pub=self.create_publisher(Bool,'/navigation/arrived',10)
        self.goal_error_pub=self.create_publisher(Float32MultiArray,'/navigation/goal_error',10)
        self.inputs={};self.received={};self.goal=None;self.global_path=None;self.local_path=None
        self.request_stamp=0.;self.local_wall=0.;self.path_wall=0.;self.planner_ready=False;self.planner_wall=0.
        self.planner_rejection_text='';self.planner_rejection_wall=0.
        self.awaiting_global=False
        self.last_command=np.zeros(2);self.last_status='';self.last_route_pub=0.;self.last_replan=0.
        self.last_safety_hold_log=0.;self.safety_hold_vx=None
        self.last_ros=None;self.clock_wall=time.monotonic();self.was_healthy=False
        self.subs=[]
        for name,topic,kind in [('odom','/navigation/odometry',Odometry),('pose','/baselink2map',Odometry),
                                ('correction','/odom2map',Odometry),('ready','/localization_ready',Bool)]:
            self.subs.append(self.create_subscription(kind,topic,lambda m,n=name:self.input(n,m),qos_profile_sensor_data))
        self.subs.extend([
            self.create_subscription(PoseStamped,'/navigation/goal',self.new_goal,10),
            self.create_subscription(Path,'/planned_path',self.global_result,QoSProfile(depth=1,durability=DurabilityPolicy.TRANSIENT_LOCAL)),
            self.create_subscription(Path,'/navigation/local_trajectory',self.local_result,10),
            self.create_subscription(Bool,'/navigation/planner_ready',self.planner_state,10),
            self.create_subscription(String,'/navigation/planner_rejection',self.planner_rejection,10)])
        self.cancel_service=self.create_service(Trigger,'/navigation/cancel',self.cancel)
        self.timer=self.create_timer(.05,self.tick,clock=Clock(clock_type=ClockType.STEADY_TIME))

    def input(self,name,m):
        if name!='ready':
            expected='map' if name in ('pose','correction') else self.frame
            if m.header.frame_id!=expected:return
            stamp=m.header.stamp.sec+m.header.stamp.nanosec*1.e-9
            if abs(self.get_clock().now().nanoseconds*1.e-9-stamp)>self.timeout:return
            if not np.isfinite(xyz(m.pose.pose.position)).all():return
            try:rotation(m.pose.pose.orientation)
            except ValueError:return
        self.inputs[name]=m;self.received[name]=time.monotonic()

    def healthy(self):
        return all(time.monotonic()-self.received.get(k,0)<self.timeout for k in ('odom','pose','correction','ready')) and self.inputs['ready'].data

    def state(self,value):
        if value!=self.last_status:self.get_logger().info(value);self.last_status=value
        self.status.publish(String(data=value))

    def clear_route(self):
        self.global_path=None;self.local_path=None;self.planner_ready=False;self.safety_hold_vx=None
        self.local_failure_since=None
        out=Path();out.header.frame_id=self.frame;out.header.stamp=self.get_clock().now().to_msg();self.route_pub.publish(out)

    def stop(self,reason):
        if self.output_enabled:self.cmd.publish(Twist())
        self.last_command[:]=0.;self.state(reason)

    def report_safety_hold(self,wall):
        """Explain the EGO validity gate before this tick publishes a zero Twist."""
        if self.safety_hold_vx is None:self.safety_hold_vx=float(self.last_command[0])
        if wall-self.last_safety_hold_log<1.:return
        local_age=wall-self.local_wall if self.local_wall else float('inf')
        planner_age=wall-self.planner_wall if self.planner_wall else float('inf')
        self.get_logger().warn(
            'EGO safety/validity gate is holding motion: planner_ready=%s, '
            'local_path=%s, local_age=%.2fs, planner_age=%.2fs, '
            'last vx at hold=%+.2f m/s; publishing zero /cmd_vel. '
            'See ego_planner_node safety-gate log for the rejection reason.' % (
                self.planner_ready,
                'available' if self.local_path is not None else 'empty',
                local_age, planner_age, self.safety_hold_vx))
        self.last_safety_hold_log=wall

    def cancel(self,request,response):
        self.goal=None;self.align_since=None;self.arrival_latched=False;self.clear_route();self.stop('cancelled')
        self.arrived_pub.publish(Bool(data=False))
        response.success=True;response.message='Navigation cancelled; zero velocity published';return response

    def new_goal(self,m):
        self.goal=None;self.align_since=None;self.arrival_latched=False;self.clear_route();self.stop('new goal: waiting for global path')
        self.arrived_pub.publish(Bool(data=False))
        if m.header.frame_id!='map' or not np.isfinite(xyz(m.pose.position)).all() or not self.healthy():
            self.state('goal rejected: require map frame, finite XYZ and valid localization');return
        try:rotation(m.pose.orientation)
        except ValueError:self.state('goal rejected: invalid orientation');return
        self.goal=m;self.request_global()

    def request_global(self):
        if not self.healthy() or self.goal is None:return
        self.clear_route()
        stamp=self.get_clock().now().to_msg();self.request_stamp=stamp.sec+stamp.nanosec*1.e-9
        start=PointStamped();start.header.frame_id='map';start.header.stamp=stamp
        start.point=self.inputs['pose'].pose.pose.position;self.start_pub.publish(start)
        self.goal.header.stamp=stamp
        # Start and goal topics have no cross-topic ordering guarantee. Re-sending
        # the goal after the start publisher has delivered is handled by tick.
        self.pending_goal_wall=time.monotonic()+.15;self.last_replan=time.monotonic();self.awaiting_global=True

    def global_result(self,m):
        if self.goal is None or m.header.frame_id!='map':return
        stamp=m.header.stamp.sec+m.header.stamp.nanosec*1.e-9
        if stamp+1.e-6<self.request_stamp:return
        self.awaiting_global=False;self.last_replan=time.monotonic()
        if not m.poses:
            self.clear_route();self.stop('global planner: no route');return
        a=np.array([xyz(p.pose.position) for p in m.poses])
        if not np.isfinite(a).all() or np.linalg.norm(a[-1,:2]-xyz(self.goal.pose.position)[:2])>.7 or abs(a[-1,2]-self.goal.pose.position.z)>.3:
            return
        self.global_path=m;self.path_wall=time.monotonic();self.publish_route()

    def publish_route(self):
        if self.global_path is None or not self.healthy():return
        correction=self.inputs['correction'].pose.pose;r=rotation(correction.orientation);t=xyz(correction.position)
        out=Path();out.header.frame_id=self.frame;out.header.stamp=self.get_clock().now().to_msg()
        for v in self.global_path.poses:
            p=PoseStamped();p.header=out.header;q=r.T@(xyz(v.pose.position)-t)
            p.pose.position.x,p.pose.position.y,p.pose.position.z=map(float,q);p.pose.orientation.w=1.;out.poses.append(p)
        self.route_pub.publish(out);self.last_route_pub=time.monotonic()

    def local_result(self,m):
        if m.header.frame_id!=self.frame or self.global_path is None:return
        stamp=m.header.stamp.sec+m.header.stamp.nanosec*1.e-9
        if stamp<self.request_stamp or abs(self.get_clock().now().nanoseconds*1.e-9-stamp)>self.timeout:return
        a=np.array([xyz(v.pose.position) for v in m.poses])
        self.local_path=a if len(a) and np.isfinite(a).all() else None
        self.local_wall=time.monotonic()

    def planner_state(self,m):self.planner_ready=m.data;self.planner_wall=time.monotonic()

    def planner_rejection(self,m):
        self.planner_rejection_text=m.data;self.planner_rejection_wall=time.monotonic()

    def needs_global_retry(self,wall,local_valid):
        # Measure a continuous failure, not the age of the last global result.
        # While A* is running, never enqueue another request at the local rate.
        if local_valid:
            self.local_failure_since=None
            return False
        if self.local_failure_since is None:self.local_failure_since=wall
        if self.awaiting_global:return wall-self.last_replan>=self.global_response_timeout
        return (wall-self.local_failure_since>=self.local_failure_timeout and
                wall-self.last_replan>=self.local_failure_timeout)

    def finish_goal(self,err):
        delta=xyz(self.goal.pose.position)-xyz(self.inputs['pose'].pose.pose.position)
        self.goal_error_pub.publish(Float32MultiArray(data=[float(np.linalg.norm(delta[:2])),float(delta[2]),float(err)]))
        self.goal=None;self.align_since=None;self.arrival_latched=False;self.clear_route();self.stop('goal reached')
        self.arrived_pub.publish(Bool(data=True))

    def check_arrival(self,wall,pose):
        """Return True when the arrival branch handled this tick."""
        delta=xyz(self.goal.pose.position)-xyz(pose.position)
        d_xy=float(np.linalg.norm(delta[:2]));d_z=abs(float(delta[2]))
        R=rotation(self.goal.pose.orientation)
        target_yaw=math.atan2(R[1,0],R[0,0])
        yaw=math.atan2(rotation(pose.orientation)[1,0],rotation(pose.orientation)[0,0])
        err=math.atan2(math.sin(target_yaw-yaw),math.cos(target_yaw-yaw))
        if self.arrival_mode=='legacy':
            inside=d_xy<=self.goal_xy and d_z<=self.goal_z
            yaw_tol=.12;require_ready=True
        else:
            radius=self.reach_radius+(0.10 if self.arrival_latched else 0.0)
            inside=d_xy<=radius and d_z<=self.goal_z
            yaw_tol=self.goal_yaw_tolerance;require_ready=False
        if not inside:
            self.align_since=None
            self.arrival_latched=False
            return False
        if self.arrival_mode!='legacy':
            self.arrival_latched=True
        if not self.final_align or abs(err)<=yaw_tol:
            self.finish_goal(err);return True
        if require_ready and (not self.planner_ready or wall-self.planner_wall>self.timeout):
            self.stop('waiting for safe final heading');return True
        if self.align_since is None:self.align_since=wall
        if wall-self.align_since>self.final_align_timeout:
            self.get_logger().warn('Final heading timeout (%.1f rad left); reporting arrival.'%err)
            self.finish_goal(err);return True
        cmd=Twist()
        rate=min(self.max_yaw,max(.50,1.2*abs(err)))
        cmd.angular.z=float(math.copysign(rate,err))
        if self.output_enabled:self.cmd.publish(cmd)
        self.state('aligning final heading');return True

    def tick(self):
        wall=time.monotonic();ros=self.get_clock().now().nanoseconds*1.e-9
        if self.last_ros is not None and ros<self.last_ros-.01:
            self.goal=None;self.clear_route();self.stop('simulation time reset');self.last_ros=ros;return
        if self.last_ros is None or ros>self.last_ros+1.e-6:self.clock_wall=wall
        self.last_ros=ros
        healthy=self.healthy() and wall-self.clock_wall<.7
        if not healthy:
            if self.was_healthy:self.clear_route()
            self.was_healthy=False;self.stop('waiting for fresh localization / clock');return
        if not self.was_healthy and self.goal is not None:self.request_global()
        self.was_healthy=True
        if self.goal is None:self.stop('idle');return
        if self.check_arrival(wall,pose_ref:=self.inputs['pose'].pose.pose):return
        if getattr(self,'pending_goal_wall',0)>0 and wall>=self.pending_goal_wall:
            self.goal_pub.publish(self.goal);self.pending_goal_wall=0
        pose=self.inputs['pose'].pose.pose
        if self.global_path is not None and wall-self.last_route_pub>.5:self.publish_route()
        if self.local_path is None or wall-self.local_wall>self.timeout or not self.planner_ready or wall-self.planner_wall>self.timeout:
            # Once a global route exists, planner_ready=false normally comes
            # from ReferencePathAdapter's optimization / live obstacle check. Log
            # the final gate at one hertz so a positive route-following speed
            # cannot look like a silent motor/RL failure.
            if self.global_path is not None and not self.planner_ready:
                self.report_safety_hold(wall)
            self.stop('waiting for valid EGO trajectory')
            if self.needs_global_retry(wall,False):self.request_global()
            return
        self.needs_global_retry(wall,True)
        self.safety_hold_vx=None
        odom=self.inputs['odom'].pose.pose;p=xyz(odom.position);i,q,distance=project(self.local_path,p)
        if distance>.5:self.stop('trajectory tracking error');return
        target=q.copy();length=0.
        for v in self.local_path[i:]:
            d=v-target;step=np.linalg.norm(d)
            if length+step>=self.lookahead:
                target=target+(self.lookahead-length)/max(step,1.e-9)*d;break
            length+=step;target=v
        d=target-p;yaw=math.atan2(rotation(odom.orientation)[1,0],rotation(odom.orientation)[0,0])
        heading=math.atan2(d[1],d[0]);error=math.atan2(math.sin(heading-yaw),math.cos(heading-yaw))
        horizontal=np.linalg.norm(d[:2])
        # The same geometric tracking law applies to every continuous XYZ path.
        # Z participates in projection / goal matching, never in a vertical command.
        turning_in_place=abs(error)>.30
        vx=0. if turning_in_place else min(self.speed,2.0*horizontal)*max(0.,math.cos(error))
        turn_gain=max(1.6,2.0*self.speed/max(.1,horizontal))
        yaw_limit=self.alignment_yaw_rate if turning_in_place else self.max_yaw
        yaw_rate=float(np.clip(turn_gain*error,-yaw_limit,yaw_limit))
        if self.arrival_mode=='improved':
            goal_xy=xyz(self.goal.pose.position)[:2]-xyz(pose.position)[:2]
            remaining=float(np.linalg.norm(goal_xy))
            v_limit=float(np.sqrt(max(0.,2.*self.brake_decel*max(0.,remaining-.5*self.reach_radius))))
            vx=min(vx,v_limit)
        command=np.array([vx,yaw_rate])
        if not turning_in_place:
            command[0]=np.clip(command[0],self.last_command[0]-self.accel*.05,self.last_command[0]+self.accel*.05)
        self.last_command=command;msg=Twist();msg.linear.x=float(command[0]);msg.angular.z=float(command[1])
        if self.output_enabled:self.cmd.publish(msg)
        self.state('aligning to local trajectory' if turning_in_place else 'following EGO trajectory')


def main():
    rclpy.init();node=Coordinator()
    try:rclpy.spin(node)
    except KeyboardInterrupt:pass
    finally:
        if rclpy.ok():node.cmd.publish(Twist());node.destroy_node();rclpy.shutdown()

if __name__=='__main__':main()
