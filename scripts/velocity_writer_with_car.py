#!/usr/bin/env python3
import rospy
from nav_msgs.msg import Odometry
from sensor_msgs.msg import Imu, NavSatFix
from std_msgs.msg import Float64
import math
import numpy as np

# 全局变量
data_dir = "/home/adminn/ros_ws/Fast_Lab/ego-planner-swarm/src/co_navi_pkg/control_ui/data"
speed_file = ""
gps_file = ""
imu_file = ""
distances_file = ""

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
    # imu_data += f"Quat: [{qw:.3f}, {qx:.3f}, {qy:.3f}, {qz:.3f}]"
    
    with open(imu_file, "w") as f:
        f.write(imu_data)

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
    
    # 从参数服务器获取 drone_id
    drone_id = rospy.get_param('~drone_id', 0)
    
    # 根据 drone_id 确定前缀
    prefix = "drone" if drone_id == 0 else "car"
    
    # 设置文件路径
    speed_file = f"{data_dir}/{prefix}_latest_speed.txt"
    gps_file = f"{data_dir}/{prefix}_latest_gps.txt"
    imu_file = f"{data_dir}/{prefix}_latest_imu.txt"
    distances_file = f"{data_dir}/{prefix}_latest_distances.txt"
    
    rospy.loginfo(f"VelocityWriter initialized for drone_id={drone_id} ({prefix})")
    rospy.loginfo(f"Speed file: {speed_file}")
    
    # 订阅对应 drone_id 的话题
    rospy.Subscriber(f"/drone_{drone_id}_visual_slam/odom", Odometry, odom_callback)
    rospy.Subscriber(f"/drone_{drone_id}/gps", NavSatFix, gps_callback)
    rospy.Subscriber(f"/drone_{drone_id}/imu", Imu, imu_callback)

    
    rospy.spin()
