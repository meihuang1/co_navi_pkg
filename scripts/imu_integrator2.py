#! /usr/bin/env python3

import rospy
import numpy as np
from sensor_msgs.msg import Imu
from nav_msgs.msg import Odometry
from geometry_msgs.msg import Pose, Point, Quaternion, Twist, TwistStamped

from utils import GRAVITY_Z, integrate_lin_acc, integrate_vel, integrate_ang_acc, integrate_ang_vel

pos_est = np.array([-300,-0,6])
vel_est = np.zeros(3)
ang_vel_est = np.zeros(3)
ang_quat_est = np.array([1,0,0,0])  # [w,x,y,z]

# 添加噪声速度相关变量
noisy_vel = np.zeros(3)
has_noisy_vel = False

prev_lin_acc = np.zeros(3)
prev_ang_acc = np.zeros(3)
last_t = None

def vel_noisy_callback(msg):
    """噪声速度回调函数"""
    global noisy_vel, has_noisy_vel
    
    noisy_vel = np.array([msg.twist.linear.x,
                         msg.twist.linear.y,
                         msg.twist.linear.z])
    has_noisy_vel = True
    # print(f"Received noisy velocity: {noisy_vel}")

def imu_callback(msg):
    global pos_est, vel_est, ang_vel_est, ang_quat_est
    global prev_lin_acc, prev_ang_acc, last_t, noisy_vel, has_noisy_vel

    t = msg.header.stamp.to_sec()
    if last_t is not None:
        # dt = t - last_t
        dt = 0.01
        if dt > 0:
            # --- 获取线加速度并补偿重力 ---
            lin_acc = np.array([msg.linear_acceleration.x,
                                msg.linear_acceleration.y,
                                msg.linear_acceleration.z])
            lin_acc[2] -= GRAVITY_Z

            # --- 获取角加速度 ---
            ang_acc = np.array([msg.angular_velocity.x,
                                msg.angular_velocity.y,
                                msg.angular_velocity.z])

            # --- 线速度积分 ---
            vel_est = integrate_lin_acc(vel_est, lin_acc, prev_lin_acc, dt)
            
            # --- 位置积分：优先使用噪声速度，否则使用积分速度 ---
            if has_noisy_vel:
                pos_est = integrate_vel(pos_est, noisy_vel, dt)
                # print(f"Using noisy velocity for position: {noisy_vel}")
            else:
                pos_est = integrate_vel(pos_est, vel_est, dt)
                # print(f"Using integrated velocity for position: {vel_est}")
            
            prev_lin_acc = lin_acc

            # --- 角速度积分 ---
            ang_vel_est = integrate_ang_acc(ang_vel_est, ang_acc, prev_ang_acc, dt)
            prev_ang_acc = ang_acc

            # --- 姿态积分 ---
            ang_quat_est = integrate_ang_vel(ang_quat_est, ang_vel_est, dt)

            # --- 发布 Odometry ---
            odom_msg = Odometry()
            odom_msg.header.stamp = msg.header.stamp
            odom_msg.header.frame_id = "world"
            odom_msg.pose.pose = Pose(
                Point(*pos_est),
                Quaternion(*ang_quat_est[1:], ang_quat_est[0])
            )
            odom_msg.twist.twist.linear.x = vel_est[0]
            odom_msg.twist.twist.linear.y = vel_est[1]
            odom_msg.twist.twist.linear.z = vel_est[2]
            odom_msg.twist.twist.angular.x = ang_vel_est[0]
            odom_msg.twist.twist.angular.y = ang_vel_est[1]
            odom_msg.twist.twist.angular.z = ang_vel_est[2]
            odom_pub.publish(odom_msg)
            print(f"Position: {pos_est}")
    last_t = t

if __name__ == "__main__":
    rospy.init_node("imu_to_odom")
    
    # 订阅IMU数据
    rospy.Subscriber("/drone_0/imu", Imu, imu_callback)
    
    # 订阅噪声速度数据
    rospy.Subscriber("/drone_0/vel_noisy", TwistStamped, vel_noisy_callback)
    
    # 发布积分结果
    odom_pub = rospy.Publisher("integrated_odom", Odometry, queue_size=10)
    
    rospy.loginfo("IMU integrator with noisy velocity started")
    rospy.spin()
