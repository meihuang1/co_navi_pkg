#!/usr/bin/env python3
"""
多智能体速度记录脚本
根据drone_id将对应的速度信息实时写入对应的txt文件
"""
import rospy
from nav_msgs.msg import Odometry
from sensor_msgs.msg import Imu, NavSatFix, MagneticField
from std_msgs.msg import Float64
import math
import os

# 数据文件目录
data_dir = "/home/adminn/ros_ws/Fast_Lab/ego-planner-swarm/src/co_navi_pkg/control_ui/data"

class MultiAgentVelocityWriter:
    def __init__(self, drone_id, agent_type="drone"):
        """
        初始化多智能体速度记录器
        :param drone_id: 智能体ID
        :param agent_type: 智能体类型 ("drone" 或 "car")
        """
        self.drone_id = drone_id
        self.agent_type = agent_type
        
        # 为每个智能体创建独立的数据文件
        self.speed_file = os.path.join(data_dir, f"drone_{drone_id}_speed.txt")
        self.gps_file = os.path.join(data_dir, f"drone_{drone_id}_gps.txt")
        self.imu_file = os.path.join(data_dir, f"drone_{drone_id}_imu.txt")
        self.type_file = os.path.join(data_dir, f"drone_{drone_id}_type.txt")
        
        # 确保数据目录存在
        os.makedirs(data_dir, exist_ok=True)
        
        # 写入智能体类型
        with open(self.type_file, "w") as f:
            f.write(agent_type)
        
        # 初始化文件
        self.init_files()
        
        rospy.loginfo(f"MultiAgentVelocityWriter initialized for {agent_type} {drone_id}")
        
    def init_files(self):
        """初始化数据文件"""
        with open(self.speed_file, "w") as f:
            f.write("0.0")
        with open(self.gps_file, "w") as f:
            f.write("GPS数据不可用")
        with open(self.imu_file, "w") as f:
            f.write("IMU数据不可用")
    
    def odom_callback(self, msg):
        """里程计回调函数 - 计算并记录速度"""
        try:
            vx = msg.twist.twist.linear.x
            vy = msg.twist.twist.linear.y
            vz = msg.twist.twist.linear.z
            speed = math.sqrt(vx**2 + vy**2 + vz**2)
            
            # 写入速度文件
            with open(self.speed_file, "w") as f:
                f.write(f"{speed:.4f}")
        except Exception as e:
            rospy.logwarn(f"Error in odom_callback for drone_{self.drone_id}: {e}")
    
    def gps_callback(self, msg):
        """GPS回调函数"""
        try:
            lat = msg.latitude
            lon = msg.longitude
            alt = msg.altitude
            status = msg.status.status
            
            gps_data = f"Lat: {lat:.6f}\nLon: {lon:.6f}\nAlt: {alt:.2f}m\nStatus: {status}"
            with open(self.gps_file, "w") as f:
                f.write(gps_data)
        except Exception as e:
            rospy.logwarn(f"Error in gps_callback for drone_{self.drone_id}: {e}")
    
    def imu_callback(self, msg):
        """IMU回调函数"""
        try:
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
            
            with open(self.imu_file, "w") as f:
                f.write(imu_data)
        except Exception as e:
            rospy.logwarn(f"Error in imu_callback for drone_{self.drone_id}: {e}")
    
    def start(self):
        """启动订阅"""
        # 订阅里程计话题
        rospy.Subscriber(f"/drone_{self.drone_id}_visual_slam/odom", Odometry, self.odom_callback)
        
        # 订阅GPS话题
        rospy.Subscriber(f"/drone_{self.drone_id}/gps", NavSatFix, self.gps_callback)
        
        # 订阅IMU话题
        rospy.Subscriber(f"/drone_{self.drone_id}/imu", Imu, self.imu_callback)
        
        rospy.loginfo(f"Started subscriptions for {self.agent_type} {self.drone_id}")

if __name__ == "__main__":
    # 初始化节点
    rospy.init_node('multi_agent_velocity_writer', anonymous=False)
    
    # 从参数服务器获取drone_id和agent_type
    drone_id = rospy.get_param('~drone_id', 0)
    agent_type = rospy.get_param('~agent_type', 'drone')
    
    rospy.loginfo(f"Starting MultiAgentVelocityWriter for {agent_type} {drone_id}")
    
    # 创建并启动记录器
    writer = MultiAgentVelocityWriter(drone_id, agent_type)
    writer.start()
    
    # 保持节点运行
    rospy.spin()



