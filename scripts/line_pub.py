#!/usr/bin/env python3
import rospy
from nav_msgs.msg import Odometry
from std_msgs.msg import Int32
import numpy as np
import tf.transformations as tf_trans

class SmoothLineTrajectory:
    def __init__(self):
        # ==== 从 ROS 参数读取 ====
        self.drone_id  = rospy.get_param("~drone_id", 0)
        self.v_final   = rospy.get_param("~v_final", 40.0)
        self.a_max     = rospy.get_param("~a_max", 5.0)
        self.x_init    = rospy.get_param("~init_x", 0.0)
        self.y_init    = rospy.get_param("~init_y", 0.0)
        self.x_target  = rospy.get_param("~x_target", 200.0)
        self.y_target  = rospy.get_param("~y_target", 0.0)
        self.z_height  = rospy.get_param("~init_z", 5.0)
        
        self.rate_hz   = 100.0

        self.dt = 1.0 / self.rate_hz
        self.t = 0.0

        # ==== 状态量 ====
        self.pos_x = self.x_init
        self.pos_y = self.y_init
        self.vel   = 0.0
        self.acc   = 0.0
        self.running = False

        self.pos_noise = 0.002
        self.vel_noise = 0.005
        # ==== 预计算轨迹参数 ====
        self.prepare_profile()

        # ==== ROS pub/sub ====
        topic_name = f"/drone_{self.drone_id}_visual_slam/odom"
        self.pub = rospy.Publisher(topic_name, Odometry, queue_size=10)
        rospy.Subscriber('/run_cmd', Int32, self.run_cmd_callback)

        rospy.loginfo(f"[Trajectory Node] drone_id={self.drone_id}, publishing on {topic_name}")
        
        # ==== 一次性初始化多重正弦噪声分量 ====
        self.sin_components_x = self._init_sin_components()
        self.sin_components_y = self._init_sin_components()
        self.sin_components_z = self._init_sin_components()

    def _init_sin_components(self):
        """生成一组随机的正弦分量"""
        num_components = 3
        freq_low, freq_high = 0.02, 0.001   # Hz, 周期 10s ~ 20s
        sum_amp = 0.1                   # 总振幅

        rnd = np.random.rand(num_components)
        amps = rnd / rnd.sum() * sum_amp
        freqs = np.random.uniform(freq_low, freq_high, num_components)
        phases = np.random.uniform(0, 2 * np.pi, num_components)

        return list(zip(freqs, phases, amps))

    def _eval_sin_with_derivatives(self, comps):
        """
        计算多重正弦噪声的值、导数、二阶导数
        返回 (n, n_dot, n_ddot)
        """
        n = 0.0
        n_dot = 0.0
        n_ddot = 0.0
        for f, ph, a in comps:
            w = 2.0 * np.pi * f
            arg = w * self.t + ph
            n     += a * np.sin(arg)
            n_dot += a * w * np.cos(arg)
            n_ddot+= -a * (w**2) * np.sin(arg)
        return n, n_dot, n_ddot

    def prepare_profile(self):
        """ 根据 v_final, a_max, x_target-x_init 计算轨迹参数 """
        v_max = self.v_final
        a_max = self.a_max
        dist = np.hypot(self.x_target - self.x_init, self.y_target - self.y_init)

        # 最小需求距离（加速到v_max再减速到0）
        s_need = 2.0 * (v_max**2) / a_max
        if dist >= s_need:
            self.v_peak = v_max
        else:
            self.v_peak = np.sqrt(0.5 * a_max * dist)

        self.T_ramp = 2.0 * self.v_peak / a_max
        self.s_ramp = self.v_peak**2 / a_max
        if dist >= 2 * self.s_ramp:
            self.s_cruise = dist - 2 * self.s_ramp
            self.T_cruise = self.s_cruise / self.v_peak
        else:
            self.s_cruise = 0.0
            self.T_cruise = 0.0

        self.T_total = 2 * self.T_ramp + self.T_cruise

        rospy.loginfo(f"[Trajectory] v_peak={self.v_peak:.3f}, T_ramp={self.T_ramp:.3f}, "
                      f"T_cruise={self.T_cruise:.3f}, T_total={self.T_total:.3f}")

    def run_cmd_callback(self, msg):
        self.running = (msg.data == 1)
        if self.running:
            self.t = 0.0
            self.pos_x = self.x_init
            self.pos_y = self.y_init
            self.vel = 0.0
            self.acc = 0.0

    def compute_state(self):
        """ 根据 t 计算 pos, vel, acc """
        T_ramp = self.T_ramp
        T_cruise = self.T_cruise
        T_total = self.T_total
        a_max = self.a_max
        dist = np.hypot(self.x_target - self.x_init, self.y_target - self.y_init)

        ti = self.t

        if ti < T_ramp:
            tau = ti
            self.acc = a_max * (np.sin(np.pi * tau / T_ramp))**2
        elif ti < T_ramp + T_cruise:
            self.acc = 0.0
        elif ti < T_total:
            tau = ti - (T_ramp + T_cruise)
            self.acc = - a_max * (np.sin(np.pi * tau / T_ramp))**2
        else:
            self.acc = 0.0
        # self.acc += np.random.randn() * 0.05
        # 积分更新速度和位置
        self.vel += self.acc * self.dt
        if self.vel < 0:
            self.vel = 0.0

        # 按比例更新 x, y 位置
        ratio = (self.vel * self.dt) / dist if dist > 0 else 0.0
        self.pos_x += (self.x_target - self.x_init) * ratio
        self.pos_y += (self.y_target - self.y_init) * ratio

    def compute_quaternion_from_acceleration(self, acc_x, acc_y):
        """
        根据水平加速度计算四旋翼的姿态四元数
        
        原理：四旋翼通过倾斜机体产生水平加速度
        - 推力方向 = 重力 + 所需加速度
        - 从推力方向可以反推出 roll 和 pitch 角
        
        参数:
            acc_x: x方向加速度 (m/s^2)
            acc_y: y方向加速度 (m/s^2)
            
        返回:
            四元数 [x, y, z, w]
        """
        GRAVITY = 9.81  # 重力加速度
        
        # 计算所需的总推力方向（在世界坐标系中）
        # 推力需要抵消重力并产生水平加速度
        thrust_x = acc_x
        thrust_y = acc_y
        thrust_z = GRAVITY  # 抵消重力
        
        # 推力向量模长
        thrust_mag = np.sqrt(thrust_x**2 + thrust_y**2 + thrust_z**2)
        
        # 归一化推力方向
        if thrust_mag > 0.001:
            thrust_dir = np.array([thrust_x, thrust_y, thrust_z]) / thrust_mag
        else:
            thrust_dir = np.array([0.0, 0.0, 1.0])
        
        # 计算 pitch 和 roll
        # pitch: 绕 y 轴旋转（前后倾斜）
        # roll: 绕 x 轴旋转（左右倾斜）
        pitch = np.arctan2(thrust_dir[0], thrust_dir[2])  # 前倾为正
        roll = np.arctan2(-thrust_dir[1], thrust_dir[2])  # 右倾为正
        
        # yaw 保持为 0（或可以根据速度方向计算）
        yaw = 0.0
        
        # 将欧拉角转换为四元数 (roll, pitch, yaw)
        quaternion = tf_trans.quaternion_from_euler(roll, pitch, yaw)
        
        return quaternion

    def publish_odom(self):
        odom = Odometry()
        odom.header.stamp = rospy.Time.now()
        odom.header.frame_id = "map"

        # === 使用平滑正弦噪声及其导数 ===
        noise_x, noise_x_dot, _ = self._eval_sin_with_derivatives(self.sin_components_x)
        noise_y, noise_y_dot, _ = self._eval_sin_with_derivatives(self.sin_components_y)
        noise_z, noise_z_dot, _ = self._eval_sin_with_derivatives(self.sin_components_z)

        # === 位置 ===
        odom.pose.pose.position.x = self.pos_x + noise_x
        odom.pose.pose.position.y = self.pos_y + noise_y
        odom.pose.pose.position.z = self.z_height + noise_z

        # === 计算加速度方向（沿轨迹方向）===
        dist = np.hypot(self.x_target - self.x_init, self.y_target - self.y_init)
        if dist > 0:
            # 单位方向向量
            dir_x = (self.x_target - self.x_init) / dist
            dir_y = (self.y_target - self.y_init) / dist
            # 加速度分解到 x, y 方向
            acc_x = self.acc * dir_x
            acc_y = self.acc * dir_y
        else:
            acc_x = 0.0
            acc_y = 0.0

        # === 根据加速度计算四旋翼姿态 ===
        quaternion = self.compute_quaternion_from_acceleration(acc_x, acc_y)
        odom.pose.pose.orientation.x = quaternion[0]
        odom.pose.pose.orientation.y = quaternion[1]
        odom.pose.pose.orientation.z = quaternion[2]
        odom.pose.pose.orientation.w = quaternion[3]

        # === 速度 (轨迹速度 + 噪声的一阶导数) ===
        odom.twist.twist.linear.x = self.vel + np.random.randn() * self.vel_noise + noise_x_dot
        odom.twist.twist.linear.y = 0.0 + np.random.randn() * self.vel_noise + noise_y_dot
        odom.twist.twist.linear.z = 0.0 + np.random.randn() * self.vel_noise + noise_z_dot

        # twist.covariance 用作输出加速度
        odom.twist.covariance[0] = self.acc

        self.pub.publish(odom)

    def run(self):
        rate = rospy.Rate(self.rate_hz)
        while not rospy.is_shutdown():
            if self.running:
                self.compute_state()
                self.t += self.dt
            self.publish_odom()
            rate.sleep()

if __name__ == "__main__":
    rospy.init_node("smooth_line_trajectory")
    traj = SmoothLineTrajectory()
    traj.run()
