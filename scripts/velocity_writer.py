#!/usr/bin/env python3
import rospy
from nav_msgs.msg import Odometry
from sensor_msgs.msg import Imu, NavSatFix, MagneticField
from std_msgs.msg import Float64
import math
import numpy as np

speed_file = "/home/adminn/ros_ws/Fast_Lab/ego-planner-swarm/src/co_navi_pkg/control_ui/data/latest_speed.txt"
gps_file = "/home/adminn/ros_ws/Fast_Lab/ego-planner-swarm/src/co_navi_pkg/control_ui/data/latest_gps.txt"
imu_file = "/home/adminn/ros_ws/Fast_Lab/ego-planner-swarm/src/co_navi_pkg/control_ui/data/latest_imu.txt"
mag_file = "/home/adminn/ros_ws/Fast_Lab/ego-planner-swarm/src/co_navi_pkg/control_ui/data/latest_mag.txt"
distances_file = "/home/adminn/ros_ws/Fast_Lab/ego-planner-swarm/src/co_navi_pkg/control_ui/data/latest_distances.txt"

# 距离数据存储
distances_data = {}

def odom_callback(msg):
    vx = msg.twist.twist.linear.x
    vy = msg.twist.twist.linear.y
    vz = msg.twist.twist.linear.z
    speed = math.sqrt(vx**2 + vy**2 + vz**2)
    # speed += np.random.randn() * 0.02
    with open(speed_file, "w") as f:
        f.write(f"{speed:.4f}")

def gps_callback(msg):
    lat = msg.latitude
    lon = msg.longitude
    alt = msg.altitude
    status = msg.status.status
    
    gps_data = f"Lat: {lat:.6f}\nLon: {lon:.6f}\nAlt: {alt:.2f}m\nStatus: {status}"
    with open(gps_file, "w") as f:
        f.write(gps_data)

def imu_callback(msg):
    # 加速度
    acc_x = msg.linear_acceleration.x
    acc_y = msg.linear_acceleration.y
    acc_z = msg.linear_acceleration.z
    
    # 角速度
    ang_x = msg.angular_velocity.x
    ang_y = msg.angular_velocity.y
    ang_z = msg.angular_velocity.z
    
    # 四元数
    qx = msg.orientation.x
    qy = msg.orientation.y
    qz = msg.orientation.z
    qw = msg.orientation.w
    
    imu_data = f"Acc: [{acc_x:.3f}, {acc_y:.3f}, {acc_z:.3f}] m/s²\n"
    imu_data += f"Ang: [{ang_x:.3f}, {ang_y:.3f}, {ang_z:.3f}] rad/s\n"
    imu_data += f"Quat: [{qw:.3f}, {qx:.3f}, {qy:.3f}, {qz:.3f}]"
    
    with open(imu_file, "w") as f:
        f.write(imu_data)

def mag_callback(msg):
    # 磁场强度 (Tesla 转换为 μT)
    mag_x = msg.magnetic_field.x * 1e6  # Tesla to μT
    mag_y = msg.magnetic_field.y * 1e6
    mag_z = msg.magnetic_field.z * 1e6
    
    # 计算总磁场强度
    mag_total = math.sqrt(mag_x**2 + mag_y**2 + mag_z**2)
    
    mag_data = f"Mag: [{mag_x:.2f}, {mag_y:.2f}, {mag_z:.2f}] μT\n"
    mag_data += f"Total: {mag_total:.2f} μT"
    
    with open(mag_file, "w") as f:
        f.write(mag_data)

def distance_callback(msg, agent_id):
    """距离数据回调函数"""
    global distances_data
    distances_data[agent_id] = msg.data
    
    # 写入距离数据到文件
    distance_text = "智能体0到其他智能体的距离:\n"
    for agent, distance in distances_data.items():
        distance_text += f"到智能体{agent}: {distance:.3f}m\n"
    
    with open(distances_file, "w") as f:
        f.write(distance_text)

if __name__ == "__main__":
    rospy.init_node('sensor_data_writer', anonymous=True)
    rospy.Subscriber("/drone_0_visual_slam/odom", Odometry, odom_callback)
    rospy.Subscriber("/drone_0/gps", NavSatFix, gps_callback)
    rospy.Subscriber("/drone_0/imu", Imu, imu_callback)
    rospy.Subscriber("/drone_0/mag", MagneticField, mag_callback)
    
    # 订阅距离话题 - 集群协同定位算法 (4个智能体)
    rospy.Subscriber("/dist3d_0_1", Float64, lambda msg: distance_callback(msg, 1))
    rospy.Subscriber("/dist3d_0_2", Float64, lambda msg: distance_callback(msg, 2))
    rospy.Subscriber("/dist3d_0_3", Float64, lambda msg: distance_callback(msg, 3))
    rospy.Subscriber("/dist3d_0_4", Float64, lambda msg: distance_callback(msg, 4))
    
    # 订阅距离话题 - 空地异构协同定位算法 (6个智能体)
    rospy.Subscriber("/dist3d_0_5", Float64, lambda msg: distance_callback(msg, 5))
    rospy.Subscriber("/dist3d_0_6", Float64, lambda msg: distance_callback(msg, 6))
    
    rospy.spin()
