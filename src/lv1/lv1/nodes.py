#! /usr/bin/python3
import rclpy
from rclpy.node import Node
from mavros_msgs.msg import State, AttitudeTarget, PositionTarget, ParamValue
from mavros_msgs.srv import CommandBool, SetMode, ParamSet
from geometry_msgs.msg import PoseStamped
from sensor_msgs.msg import BatteryState
from nav_msgs.msg import Odometry
from mavros_msgs.msg import RCIn
from sensor_msgs.msg import PointCloud
from rclpy.qos import ReliabilityPolicy, QoSProfile
from rclpy.node import Node

import numpy as np
import math
import time
from lv1.utils import *

class ROSNode(Node):
    def __init__(self, name):
        super().__init__(name)

        self.dt = 0.01
        self.pos = np.zeros(3)
        self.vel = np.zeros(3)
        self.att = np.zeros(3)
        self.pqr = np.zeros(3)
        self.quad = np.zeros(4)
        self.input_pos = np.zeros(3)

        self.n = 0
        self.time = 0.
        self.last_vio_time = 0.

        self.voltage = 0.00
        self.global_flag = 0

        self.acc_t = 0.

        self.path_points = []
        self.knots = []
        
        self.current_state = State()
        self.pose = PoseStamped()
        self.setpoint = PositionTarget()
        self.uav_odom = Odometry()

        self.create_subscription(State, "/mavros/state", self.state_cb, QoSProfile(depth=10, reliability=ReliabilityPolicy.BEST_EFFORT))
        self.create_subscription(Odometry, "/mavros/local_position/odom", self.uav_odom_cb, QoSProfile(depth=10, reliability=ReliabilityPolicy.BEST_EFFORT))
        self.create_subscription(BatteryState, "/mavros/battery", self.uav_battery_cb, QoSProfile(depth=10, reliability=ReliabilityPolicy.BEST_EFFORT))
        
        self.create_subscription(PointCloud, "/paths_msg", self.path_points_callback, QoSProfile(depth=10))
        self.create_subscription(RCIn, "/mavros/rc/in", self.rc_callback, QoSProfile(depth=10))
        self.create_subscription(Odometry, "/odometry", self.vio_callback, QoSProfile(depth=10))

        self.local_pos_pub = self.create_publisher(PoseStamped, "/mavros/setpoint_position/local", 10)
        self.local_setpoint_pub = self.create_publisher(PositionTarget, "/mavros/setpoint_raw/local", 10)

        self.arming_client = self.create_client(CommandBool, "/mavros/cmd/arming")
        self.set_mode_client = self.create_client(SetMode, "/mavros/set_mode")
        self.set_param_client = self.create_client(ParamSet, "/mavros/param/set")

        self.rate = self.create_rate(1 / self.dt)
        self.offb_set_mode = SetMode.Request()
        self.arm_cmd = CommandBool.Request()

    def get_current_time(self):
        return self.get_clock().now().seconds_nanoseconds()[0] + self.get_clock().now().seconds_nanoseconds()[1] * 1e-9
    
    def set_state(self, xx: np.ndarray):
        self.pos[:] = xx[0:3]
        self.vel[:] = xx[3:6]
        self.att[:] = xx[6:9]
        self.pqr[:] = xx[9:12]
        self.quad[:] = xx[12:16]
    
    def path_points_callback(self, data: PointCloud):
        _path_points = []
        _knots = []
        for point in data.points:
            x = point.y
            y = -point.x
            z = point.z
            p = np.array([x, y, z])
            _path_points.append(p)
        for i, value in enumerate(data.channels[0].values):
            _knots.append(value)
        for i, value in enumerate(data.channels[1].values):
            _knots[i] += value
        self.path_points = np.array(_path_points)
        self.knots = np.array(_knots)
        print("PATH CALLBACK")

    def vio_callback(self, data: Odometry):
        vx = data.twist.twist.linear.x
        vy = data.twist.twist.linear.y
        vz = data.twist.twist.linear.z
        self.last_vio_time = time.time()
        if (vx * vx + vy * vy + vz * vz > 10.0 * 10.0):
            self.global_flag = -1

    def rc_callback(self, data: RCIn):
        channel6 = data.channels[5]
        if channel6 < 1500:
            #print("CH6")
            self.global_flag = -1

    def state_cb(self, msg: State):
        self.current_state = msg

    def uav_battery_cb(self, msg: BatteryState):
        self.voltage = msg.voltage

    def uav_odom_cb(self, msg: Odometry):
        self.uav_odom.pose.pose.position.x = msg.pose.pose.position.x
        self.uav_odom.pose.pose.position.y = msg.pose.pose.position.y
        self.uav_odom.pose.pose.position.z = msg.pose.pose.position.z
        self.uav_odom.pose.pose.orientation.x = msg.pose.pose.orientation.x
        self.uav_odom.pose.pose.orientation.y = msg.pose.pose.orientation.y
        self.uav_odom.pose.pose.orientation.z = msg.pose.pose.orientation.z
        self.uav_odom.pose.pose.orientation.w = msg.pose.pose.orientation.w

        self.uav_odom.twist.twist.linear.x = msg.twist.twist.linear.x
        self.uav_odom.twist.twist.linear.y = msg.twist.twist.linear.y
        self.uav_odom.twist.twist.linear.z = msg.twist.twist.linear.z
        self.uav_odom.twist.twist.angular.x = msg.twist.twist.angular.x
        self.uav_odom.twist.twist.angular.y = msg.twist.twist.angular.y
        self.uav_odom.twist.twist.angular.z = msg.twist.twist.angular.z

    def connect(self):
        while (not self.current_state.connected):# and rclpy.ok():
            self.rate.sleep()

        self.pose.pose.position.x = self.uav_odom.pose.pose.position.x
        self.pose.pose.position.y = self.uav_odom.pose.pose.position.y
        self.pose.pose.position.z = self.uav_odom.pose.pose.position.z

        for i in range(100):
            self.local_pos_pub.publish(self.pose)
            self.rate.sleep()

    def offboard_arm(self):
        self.offb_set_mode.custom_mode = 'OFFBOARD'
        while (self.current_state.mode != "OFFBOARD") and rclpy.ok():
            future = self.set_mode_client.call_async(self.offb_set_mode)
            rclpy.spin_until_future_complete(self, future)
            if future.result().mode_sent:
                print('Switching to OFFBOARD mode is available...waiting for 1 seconds')
                break
            self.local_pos_pub.publish(self.pose)
            self.rate.sleep()

        print('offboard in')

        self.arm_cmd.value = True
        while (not self.current_state.armed) and rclpy.ok():
            future = self.arming_client.call_async(self.arm_cmd)
            rclpy.spin_until_future_complete(self, future)
            if future.result().success:
                print('UAV is armed now.')
                break
            self.local_pos_pub.publish(self.pose)
            self.rate.sleep()

    def switch_stabilized(self):
        self.offb_set_mode.custom_mode = 'STABILIZED'
        while (self.current_state.mode != "STABILIZED") and rclpy.ok():
            future = self.set_mode_client.call_async(SetMode.Request(custom_mode='STABILIZED'))
            rclpy.spin_until_future_complete(self, future)
            if future.result().mode_sent:
                break

    def path_tracking(self, control_points, knots, current_time):
        current_position, current_derivative, current_acceleration = calculate_bspline_and_derivative2(control_points, knots, min(current_time, knots[-1]))
        next_position, next_derivative, _ = calculate_bspline_and_derivative2(control_points, knots, min(current_time, knots[-1]+0.01))
        self.input_pos = np.array([current_position[0], current_position[1], current_position[2]])
        self.set_state(uav_odom_2_uav_state(self.uav_odom))

        self.setpoint.header.stamp = self.get_clock().now().to_msg()
        self.setpoint.type_mask = PositionTarget.IGNORE_YAW_RATE
        self.setpoint.position.x = current_position[0]
        self.setpoint.position.y = current_position[1]
        self.setpoint.position.z = current_position[2]

        self.setpoint.velocity.x = current_derivative[0]
        self.setpoint.velocity.y = current_derivative[1]
        self.setpoint.velocity.z = current_derivative[2]

        self.setpoint.acceleration_or_force.x = current_acceleration[0]
        self.setpoint.acceleration_or_force.y = current_acceleration[1]
        self.setpoint.acceleration_or_force.z = current_acceleration[2]

        self.setpoint.yaw = math.atan2(next_position[1] - current_position[1], next_position[0] - current_position[0])

        self.setpoint.coordinate_frame = PositionTarget.FRAME_LOCAL_NED

        self.local_setpoint_pub.publish(self.setpoint)

        if (current_time >= knots[-1]):
            return 1
        return 0

    
