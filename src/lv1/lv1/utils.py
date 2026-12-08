import numpy as np
from typing import Union
import pandas as pd
import math
import random
import tf2_ros  # Changed from tf to tf2_ros for ROS2

from nav_msgs.msg import Odometry

from scipy.spatial.transform import Rotation as R
from scipy.interpolate import BSpline

def normalize_angle(angle):
    if angle > np.pi:
        angle -= np.pi * 2.0
    if angle < -np.pi:
        angle += np.pi * 2.0
    return angle

def deg2rad(deg: Union[np.ndarray, float]):
    """
    :brief:         omit
    :param deg:     degree
    :return:       radian
    """
    return deg * np.pi / 180.0

def rad2deg(rad: Union[np.ndarray, float]):
    """
    :brief:         omit
    :param rad:     radian
    :return:       degree
    """
    return rad * 180.0 / np.pi

def euler2quaternion(euler):
    r = R.from_euler('xyz', euler, degrees=False)
    quaternion = r.as_quat()
    return quaternion

def quaternion2euler(quaternion):
    r = R.from_quat(quaternion)
    euler = r.as_euler('xyz', degrees=False)
    return euler

def C(x: Union[np.ndarray, float, list]):
    return np.cos(x)

def S(x: Union[np.ndarray, float, list]):
    return np.sin(x)

def dist(p1, p2):
    return ((p1[0] - p2[0])**2 + (p1[1] - p2[1])**2 + (p1[2] - p2[2])**2)**0.5

def thrust_2_throttle(thrust: float, use_gazebo: bool):
    """线性模型"""
    if use_gazebo:
        k = 0.56 / 1.5 / 9.8
    else:
        k = 0.31 / 0.715 / 9.8
    _throttle = max(min(k * thrust, 0.9), 0.10)
    '''线性模型'''
    return _throttle

def uo_2_ref_angle_throttle(control: np.ndarray,
                            attitude: np.ndarray,
                            psi_d: float,
                            m: float,
                            g: float,
                            limit=None,
                            att_limitation: bool = False):
    # [phi, theta, psi] = attitude
    ux = control[0]
    uy = control[1]
    uz = control[2]
    
    uf = m * np.sqrt(ux ** 2 + uy ** 2 + (uz + g) ** 2)
    phi_d = np.arcsin(m * (ux * np.sin(attitude[2]) - uy * np.cos(attitude[2])) / uf)
    theta_d = np.arctan((ux * np.cos(attitude[2]) + uy * np.sin(attitude[2])) / (uz + g))
    
    if att_limitation and (limit is not None):
        phi_d = max(min(phi_d, limit[0]), -limit[0])
        theta_d = max(min(theta_d, limit[1]), -limit[1])
    return phi_d, theta_d, uf

def euler_2_quaternion(phi, theta, psi):
    w = C(phi / 2) * C(theta / 2) * C(psi / 2) + S(phi / 2) * S(theta / 2) * S(psi / 2)
    x = S(phi / 2) * C(theta / 2) * C(psi / 2) - C(phi / 2) * S(theta / 2) * S(psi / 2)
    y = C(phi / 2) * S(theta / 2) * C(psi / 2) + S(phi / 2) * C(theta / 2) * S(psi / 2)
    z = C(phi / 2) * C(theta / 2) * S(psi / 2) - S(phi / 2) * S(theta / 2) * C(psi / 2)
    return [x, y, z, w]

def body_to_world_velocity(body_velocity, quaternion):
    body_velocity = np.asarray(body_velocity)
    quaternion = np.asarray(quaternion)

    x, y, z, w = quaternion

    R = np.array([
        [1 - 2*(y**2 + z**2), 2*(x*y - z*w), 2*(x*z + y*w)],
        [2*(x*y + z*w), 1 - 2*(x**2 + z**2), 2*(y*z - x*w)],
        [2*(x*z - y*w), 2*(y*z + x*w), 1 - 2*(x**2 + y**2)]
    ])

    world_velocity = R.dot(body_velocity)

    return world_velocity

def uav_odom_2_uav_state(odom: Odometry) -> np.ndarray:
    _orientation = odom.pose.pose.orientation
    _w = _orientation.w
    _x = _orientation.x
    _y = _orientation.y
    _z = _orientation.z
    rpy = quaternion2euler([_x, _y, _z, _w])
    _uav_state = np.array([
        odom.pose.pose.position.x,  # x
        odom.pose.pose.position.y,  # y
        odom.pose.pose.position.z,  # z
        odom.twist.twist.linear.x,  # vx
        odom.twist.twist.linear.y,  # vy
        odom.twist.twist.linear.z,  # vz
        rpy[0],  # phi
        rpy[1],  # theta
        rpy[2],  # psi
        odom.twist.twist.angular.x,  # p
        odom.twist.twist.angular.y,  # q
        odom.twist.twist.angular.z,  # r
        odom.pose.pose.orientation.x,
        odom.pose.pose.orientation.y,
        odom.pose.pose.orientation.z,
        odom.pose.pose.orientation.w,
    ])
    return _uav_state

def calculate_bspline_and_derivative(control_points, knots, current_time):
    k = 3  
    spline = BSpline(knots, control_points, k)
    current_position = spline(current_time)
    spline_derivative = spline.derivative()
    current_derivative = spline_derivative(current_time)
    return current_position, current_derivative

def calculate_bspline_and_derivative2(control_points, knots, current_time):
    k = 3  
    spline = BSpline(knots, control_points, k)
    current_position = spline(current_time)
    spline_derivative = spline.derivative(nu=1)
    current_derivative = spline_derivative(current_time)
    spline_acceleration = spline.derivative(nu=2)
    current_acceleration = spline_acceleration(current_time)
    return current_position, current_derivative, current_acceleration