#!/usr/bin/env python3
"""Deterministic fixed-grid corrected wheel producer for v2.

The grid is event-time driven.  Each output uses zero-order hold from the
latest sample at or before the grid stamp, with explicit age/skew rejection;
no channel is allowed to contribute a future sample.
"""
from __future__ import annotations
import math
from collections import deque
import rclpy
from nav_msgs.msg import Odometry
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, HistoryPolicy, QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import JointState
from std_srvs.srv import Trigger

TOPICS={"right0":"/device1/get_joint_state","right1":"/device3/get_joint_state","left0":"/device4/get_joint_state","left1":"/device6/get_joint_state"}
WHEEL_RADIUS_M=.145; INNER_WHEEL_WIDTH_M=.2125; WHEEL_CENTER_MASS_DISTANCE_M=.171; PLANETARY_GEAR_REDUCTION=111.; WHEEL_REDUCTION=1.9230769236; RPM_TO_RAD_S=.10471975512

class CorrectedWheelOdometry(Node):
    def __init__(self)->None:
        super().__init__("corrected_wheel_odometry")
        self.declare_parameter("output_topic","/corrected_wheel/odom");self.declare_parameter("frame_id","chassis_init");self.declare_parameter("child_frame_id","wheel_odom")
        self.declare_parameter("vx_variance",.01);self.declare_parameter("vy_variance",1.);self.declare_parameter("wz_variance",.1);self.declare_parameter("sync_period_sec",.05);self.declare_parameter("max_channel_skew_sec",.01);self.declare_parameter("max_channel_age_sec",.06)
        self.frame_id=str(self.get_parameter("frame_id").value);self.child_frame_id=str(self.get_parameter("child_frame_id").value);self.vx_variance=float(self.get_parameter("vx_variance").value);self.vy_variance=float(self.get_parameter("vy_variance").value);self.wz_variance=float(self.get_parameter("wz_variance").value)
        period=float(self.get_parameter("sync_period_sec").value);skew=float(self.get_parameter("max_channel_skew_sec").value);age=float(self.get_parameter("max_channel_age_sec").value)
        if not all(math.isfinite(v) and v>0 for v in (period,age)) or not math.isfinite(skew) or skew<0:raise ValueError("wheel timing parameters must be finite and positive/nonnegative")
        if not all(math.isfinite(v) and v>=0 for v in (self.vx_variance,self.vy_variance,self.wz_variance)):raise ValueError("wheel variances must be finite and nonnegative")
        self.sync_period_ns=int(round(period*1e9));self.max_channel_skew_ns=int(round(skew*1e9));self.max_channel_age_ns=int(round(age*1e9));input_qos=QoSProfile(history=HistoryPolicy.KEEP_LAST,depth=4096,reliability=ReliabilityPolicy.RELIABLE,durability=DurabilityPolicy.VOLATILE);output_qos=QoSProfile(history=HistoryPolicy.KEEP_LAST,depth=4096,reliability=ReliabilityPolicy.RELIABLE,durability=DurabilityPolicy.VOLATILE);self.publisher=self.create_publisher(Odometry,str(self.get_parameter("output_topic").value),output_qos)
        self.history={k:deque(maxlen=128) for k in TOPICS};self.last_stamp={k:None for k in TOPICS};self.first_valid_stamp={k:None for k in TOPICS};self.latest_stamp={k:None for k in TOPICS};self.next_grid_ns=None;self.last_published_stamp_ns=None;self.pose_stamp_ns=None;self.x=self.y=self.yaw=0.;self.accepted=self.rejected=0;self.incomplete=self.stale=self.skew=self.duplicates=0;self.finished=False
        for key,topic in TOPICS.items():self.create_subscription(JointState,topic,lambda msg,channel=key:self._joint_state_callback(channel,msg),input_qos)
        self.finish_service=self.create_service(Trigger,"/corrected_wheel_odometry/finish_stream",self._finish_service)
        self.get_logger().info("fixed-grid wheel producer period_ns=%d max_age_ns=%d max_skew_ns=%d"%(self.sync_period_ns,self.max_channel_age_ns,self.max_channel_skew_ns))
    @staticmethod
    def _stamp_ns(msg:JointState)->int:return int(msg.header.stamp.sec)*1000000000+int(msg.header.stamp.nanosec)
    def _joint_state_callback(self,channel:str,msg:JointState)->None:
        if self.finished:self.rejected+=1;return
        stamp=self._stamp_ns(msg)
        if stamp<0 or not msg.velocity or not math.isfinite(float(msg.velocity[0])):self.rejected+=1;return
        if self.last_stamp[channel] is not None and stamp<=self.last_stamp[channel]:self.duplicates+=1;self.rejected+=1;return
        self.last_stamp[channel]=stamp;self.latest_stamp[channel]=stamp;self.first_valid_stamp[channel]=self.first_valid_stamp[channel] if self.first_valid_stamp[channel] is not None else stamp;self.history[channel].append((stamp,float(msg.velocity[0])))
        if self.next_grid_ns is None and all(self.first_valid_stamp[k] is not None for k in TOPICS):
            first_supported=max(self.first_valid_stamp.values());self.next_grid_ns=((first_supported+self.sync_period_ns-1)//self.sync_period_ns)*self.sync_period_ns
        watermark=self._watermark_ns()
        if self.next_grid_ns is not None and watermark is not None:self._emit_ready_grids(watermark)
    def _watermark_ns(self):
        if not all(self.latest_stamp[k] is not None for k in TOPICS):return None
        return min(self.latest_stamp.values())
    def _at_or_before(self,channel:str,grid:int):
        candidates=[item for item in self.history[channel] if item[0]<=grid]
        return candidates[-1] if candidates else None
    def _emit_ready_grids(self,watermark:int)->None:
        while self.next_grid_ns is not None and self.next_grid_ns<=watermark:
            grid=self.next_grid_ns;selected={k:self._at_or_before(k,grid) for k in TOPICS};self.next_grid_ns+=self.sync_period_ns
            if any(v is None for v in selected.values()):self.incomplete+=1;self.rejected+=1;continue
            ages=[grid-v[0] for v in selected.values()]
            if any(age<0 for age in ages):self.incomplete+=1;self.rejected+=1;continue
            if any(age>self.max_channel_age_ns for age in ages):self.stale+=1;self.rejected+=1;continue
            stamps=[v[0] for v in selected.values()]
            if max(stamps)-min(stamps)>self.max_channel_skew_ns:self.skew+=1;self.rejected+=1;continue
            self._publish(grid,{k:v[1] for k,v in selected.items()})
    def finish_stream(self)->None:
        if self.finished:return
        watermark=self._watermark_ns()
        if watermark is not None and self.next_grid_ns is not None:self._emit_ready_grids(watermark)
        self.finished=True
    def _finish_service(self,_request,response):
        self.finish_stream();response.success=True;response.message="wheel_stream_finished";return response
    def _wheel_velocity(self,values:dict[str,float])->tuple[float,float]:
        gain=RPM_TO_RAD_S/(PLANETARY_GEAR_REDUCTION*WHEEL_REDUCTION);left_rpm=min((values["left0"],values["left1"]),key=abs);right_rpm=min((values["right0"],values["right1"]),key=abs);left=left_rpm*gain;right=-right_rpm*gain;coefficient=WHEEL_CENTER_MASS_DISTANCE_M/(2.*(INNER_WHEEL_WIDTH_M**2+WHEEL_CENTER_MASS_DISTANCE_M**2));return WHEEL_RADIUS_M*.5*(right+left),WHEEL_RADIUS_M*coefficient*(right-left)
    def _integrate(self,stamp:int,vx:float,wz:float)->None:
        if self.pose_stamp_ns is None:self.pose_stamp_ns=stamp;return
        dt=(stamp-self.pose_stamp_ns)*1e-9
        if dt<=0 or not math.isfinite(dt):return
        dtheta=wz*dt;local_x=vx*dt if abs(dtheta)<1e-9 else vx*math.sin(dtheta)/wz;local_y=0. if abs(dtheta)<1e-9 else vx*(1-math.cos(dtheta))/wz;c,s=math.cos(self.yaw),math.sin(self.yaw);self.x+=c*local_x-s*local_y;self.y+=s*local_x+c*local_y;self.yaw=math.atan2(math.sin(self.yaw+dtheta),math.cos(self.yaw+dtheta));self.pose_stamp_ns=stamp
    def _publish(self,stamp:int,values:dict[str,float])->None:
        if self.last_published_stamp_ns is not None and stamp<=self.last_published_stamp_ns:self.duplicates+=1;self.rejected+=1;return
        vx,wz=self._wheel_velocity(values);self._integrate(stamp,vx,wz);m=Odometry();m.header.stamp.sec=stamp//1000000000;m.header.stamp.nanosec=stamp%1000000000;m.header.frame_id=self.frame_id;m.child_frame_id=self.child_frame_id;m.pose.pose.position.x=self.x;m.pose.pose.position.y=self.y;m.pose.pose.orientation.z=math.sin(self.yaw*.5);m.pose.pose.orientation.w=math.cos(self.yaw*.5);m.twist.twist.linear.x=vx;m.twist.twist.angular.z=wz;m.twist.covariance[0]=self.vx_variance;m.twist.covariance[7]=self.vy_variance;m.twist.covariance[35]=self.wz_variance;self.publisher.publish(m);self.last_published_stamp_ns=stamp;self.accepted+=1

def main()->None:
    rclpy.init();node=CorrectedWheelOdometry()
    try:rclpy.spin(node)
    except KeyboardInterrupt:pass
    finally:
        try:
            node.finish_stream()
        except Exception:
            pass
        try:
            if rclpy.ok():
                node.get_logger().info("wheel replay stopped: accepted=%d rejected=%d incomplete=%d stale=%d skew=%d duplicates=%d"%(node.accepted,node.rejected,node.incomplete,node.stale,node.skew,node.duplicates))
        except Exception:
            pass
        try:
            node.destroy_node()
        finally:
            if rclpy.ok():
                rclpy.shutdown()
if __name__=="__main__":main()
