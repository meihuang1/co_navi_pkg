#!/usr/bin/env python3
import rospy
import numpy as np
from nav_msgs.msg import Odometry
from sensor_msgs.msg import Imu, NavSatFix, MagneticField
from geometry_msgs.msg import TwistStamped, Vector3, Quaternion
from utils import quat_mult, quat_to_ang_vel, GRAVITY_Z
import tf.transformations as tf_trans
from pyproj import Transformer


prev_pos = None
prev_vel = np.zeros(3)
prev_quat = None
prev_ang_vel = np.zeros(3)
last_t = None

# IMU 噪声参数
ang_acc_noise_std = 0.001
ori_noise_std = 0.001


# 噪声缓存，用于生成零均值积分噪声 
noise_buffer_size = 100

# GPS 噪声
GPS_NOISE_STD = 0.05
GPS_VEL_STD = 0.2
gps_var = GPS_NOISE_STD**2

OUTPUT_POS_STD = 0.05
OUTPUT_VEL_STD = 0.02

# 磁力计参数 (中国地区典型值)
MAG_FIELD_STRENGTH = 0.00005  # 地磁场强度 Tesla (50 μT)
MAG_DECLINATION = 0.0  # 磁偏角 (弧度)
MAG_INCLINATION = np.radians(55.0)  # 磁倾角 (中国地区约55度)
MAG_NOISE_STD = 0.000001  # 磁力计噪声 (1 μT)

def generate_zero_mean_integral_noise(length, amplitude):
    """
    生成均值为0且积分为0的随机噪声
    通过确保序列的和为0来实现积分为0
    """
    # 生成随机数
    noise = np.random.normal(0, amplitude, length)
    
    # 调整使得和为0（积分为0）
    noise_sum = np.sum(noise)
    noise -= noise_sum / length
    
    return noise

def get_noise_sample(noise_buffer, amplitude, buffer_size=100):
    """
    从噪声缓存中获取一个噪声样本，如果缓存为空则重新生成
    """
    if len(noise_buffer) == 0:
        # 重新生成噪声缓存
        noise_buffer.extend(generate_zero_mean_integral_noise(buffer_size, amplitude))
    
    return noise_buffer.pop(0)

class PublisherImuGps:
    def __init__(self):
        rospy.init_node("publisher_imu_gps")

        # 参数（你可以改成从参数服务器加载）
        self.drone_id = rospy.get_param("~drone_id", 0)
        
        self.init_x = rospy.get_param("~init_x", 0.0)
        self.init_y = rospy.get_param("~init_y", 0.0)
        self.init_z = rospy.get_param("~init_z", 0.0)
        
        self.lat0 = rospy.get_param('~origin_lat', 30.0)
        self.lon0 = rospy.get_param('~origin_lon', 120.0)
        self.alt0 = rospy.get_param('~origin_alt', 0.0)
        
        self.mode = rospy.get_param("~mode", "low")
        
        self.prev_pos = None
        self.prev_vel = np.zeros(3)
        self.prev_quat = None
        self.prev_ang_vel = np.zeros(3)
        self.last_t = None

        self.acc_bias = np.zeros(3)
        self.gyro_bias = np.zeros(3)
        self.gps_bias = np.zeros(3)
        self.mag_bias = np.zeros(3)  # 磁力计硬铁偏置

        self.acc_tau = 300.0   # 加速度偏置时间常数 (s)
        self.gyro_tau = 500.0  # 陀螺偏置时间常数
        self.gps_tau = 200.0   # GPS 漂移时间常数
        self.mag_tau = 600.0   # 磁力计偏置时间常数 (s)

        self.acc_rw = 0.002    # 加速度随机游走 (m/s^2/√Hz)
        self.gyro_rw = 0.0002  # 角速度随机游走
        self.gps_rw = 0.05     # GPS 随机游走 (m)
        self.mag_rw = 0.000002 # 磁力计随机游走 (Tesla)


        if self.mode == "low":
            self.lin_acc_noise_std = 0.05
            self.lin_acc_noise_std_hp = 0.005
            self.lin_vel_noise_std = 0.1
            self.lin_vel_noise_std_hp = 0.025
        elif self.mode == "mid":
            self.lin_acc_noise_std = 0.3
            self.lin_acc_noise_std_hp = 0.15
            self.lin_vel_noise_std = 1
            self.lin_vel_noise_std_hp = 0.5
        elif self.mode == "high":
            self.lin_acc_noise_std = 0.5
            self.lin_acc_noise_std_hp = 0.25
            self.lin_vel_noise_std = 2
            self.lin_vel_noise_std_hp = 1
        else:
            raise ValueError(f"Invalid mode: {self.mode}")

        # pyproj转换器：ENU <-> WGS84
        enu_crs = (
            f"+proj=tmerc +lat_0={self.lat0} +lon_0={self.lon0} "
            "+k=1 +x_0=0 +y_0=0 +ellps=WGS84"
        )
        # 修复：正确的转换方向
        self.trans_lla2enu = Transformer.from_crs("epsg:4326", enu_crs, always_xy=True)
        self.trans_enu2lla = Transformer.from_crs(enu_crs, "epsg:4326", always_xy=True)

        # 发布器
        self.pub_imu = rospy.Publisher(f"/drone_{self.drone_id}/imu", Imu, queue_size=10)
        self.pub_imu_hp = rospy.Publisher(f"/drone_{self.drone_id}/imu_hp", Imu, queue_size=10)
        
        self.pub_vel = rospy.Publisher(f"/drone_{self.drone_id}/vel_noisy", TwistStamped, queue_size=10)
        self.pub_vel_hp = rospy.Publisher(f"/drone_{self.drone_id}/vel_noisy_hp", TwistStamped, queue_size=10)
        
        self.pub_gps = rospy.Publisher(f"/drone_{self.drone_id}/gps", NavSatFix, queue_size=10)
        self.pub_gps_vel = rospy.Publisher(f"/drone_{self.drone_id}/gps_vel", TwistStamped, queue_size=10)
        
        self.pub_mag = rospy.Publisher(f"/drone_{self.drone_id}/mag", MagneticField, queue_size=10)

        self.pub_noisy_gt = rospy.Publisher(f"/drone_{self.drone_id}_visual_slam/odom_n", Odometry, queue_size=10)
        
        # 订阅视觉里程计
        rospy.Subscriber(f"/drone_{self.drone_id}_visual_slam/odom", Odometry, self.odom_callback)

        rospy.loginfo("[imu_publisher_with_gps] Node started.")
        rospy.spin()
       
    
    def update_bias(self, dt):
        """更新随机游走偏置"""
        self.acc_bias += -(self.acc_bias / self.acc_tau) * dt + np.sqrt(2 * dt / self.acc_tau) * self.acc_rw * np.random.randn(3)
        self.gyro_bias += -(self.gyro_bias / self.gyro_tau) * dt + np.sqrt(2 * dt / self.gyro_tau) * self.gyro_rw * np.random.randn(3)
        self.gps_bias += -(self.gps_bias / self.gps_tau) * dt + np.sqrt(2 * dt / self.gps_tau) * self.gps_rw * np.random.randn(3)
        self.mag_bias += -(self.mag_bias / self.mag_tau) * dt + np.sqrt(2 * dt / self.mag_tau) * self.mag_rw * np.random.randn(3)
   
        
    def imu_publisher(self, msg, lin_acc, ang_acc, acc_noise_std, ang_noise_std, quat, publisher_imu):     
        
        dt = 0.01
        
        self.update_bias(dt)
        
        lin_acc_noisy = lin_acc + self.acc_bias + np.random.normal(0, acc_noise_std, 3)
        ang_acc_noisy = ang_acc + self.gyro_bias + np.random.normal(0, ang_noise_std, 3)

        lin_acc_noisy = lin_acc + np.random.normal(0, acc_noise_std, 3)
        # --- 角加速度 ---
        # ang_acc_noisy = ang_acc + get_noise_sample(ang_acc_noise_buffer, ang_acc_noise_std, noise_buffer_size)
        ang_acc_noisy = ang_acc + np.random.normal(0, ang_noise_std, 3)
        
        # --- 给 orientation 加噪声 ---
        # 1. 转成欧拉角
        euler = np.array(tf_trans.euler_from_quaternion(quat))
        # 2. 每个欧拉角加高斯噪声
        euler_noisy = euler + np.random.normal(0, ori_noise_std, 3)
        # 3. 转回四元数
        quat_noisy = tf_trans.quaternion_from_euler(*euler_noisy)
        
        # --- 打包 IMU 消息 ---
        imu_msg = Imu()
        imu_msg.header.stamp = msg.header.stamp
        imu_msg.header.frame_id = "base_link"
        imu_msg.orientation.x = quat_noisy[1]
        imu_msg.orientation.y = quat_noisy[2]
        imu_msg.orientation.z = quat_noisy[3]
        imu_msg.orientation.w = quat_noisy[0]

        imu_msg.linear_acceleration.x = lin_acc_noisy[0]
        imu_msg.linear_acceleration.y = lin_acc_noisy[1]
        imu_msg.linear_acceleration.z = lin_acc_noisy[2]
        imu_msg.angular_velocity.x = ang_acc_noisy[0]
        imu_msg.angular_velocity.y = ang_acc_noisy[1]
        imu_msg.angular_velocity.z = ang_acc_noisy[2]

        # 协方差矩阵
        imu_msg.orientation_covariance = [ori_noise_std**2, 0, 0,
                                        0, ori_noise_std**2, 0,
                                        0, 0, ori_noise_std**2]
        imu_msg.angular_velocity_covariance = [ang_noise_std**2, 0, 0,
                                            0, ang_noise_std**2, 0,
                                            0, 0, ang_noise_std**2]
        imu_msg.linear_acceleration_covariance = [acc_noise_std**2, 0, 0,
                                                0, acc_noise_std**2, 0,
                                                0, 0, acc_noise_std**2]
        publisher_imu.publish(imu_msg)
    
    def vel_publisher(self, msg, vel, vel_noise_std, publisher_vel):
        noisy_vel = vel + vel_noise_std * np.sin(np.random.normal(0, vel_noise_std, 3))
        
        vel_msg = TwistStamped()
        vel_msg.header.stamp = msg.header.stamp
        vel_msg.header.frame_id = "base_link"
        vel_msg.twist.linear.x = noisy_vel[0]
        vel_msg.twist.linear.y = noisy_vel[1]
        vel_msg.twist.linear.z = noisy_vel[2]
        publisher_vel.publish(vel_msg)
    
    def mag_publisher(self, msg, quat):
        """
        发布磁力计数据
        将地磁场从ENU坐标系转换到机体坐标系，并添加噪声
        """
        # ENU坐标系下的地磁场向量
        # 北（x）、东（y）、上（z）
        mag_north = MAG_FIELD_STRENGTH * np.cos(MAG_INCLINATION) * np.cos(MAG_DECLINATION)
        mag_east = MAG_FIELD_STRENGTH * np.cos(MAG_INCLINATION) * np.sin(MAG_DECLINATION)
        mag_down = -MAG_FIELD_STRENGTH * np.sin(MAG_INCLINATION)  # NED中向下为正，ENU中向上为正
        
        mag_enu = np.array([mag_north, mag_east, mag_down])
        
        # 将四元数转换为旋转矩阵（从机体坐标系到ENU）
        # quat格式为 [w, x, y, z]
        rotation_matrix = tf_trans.quaternion_matrix(quat)[:3, :3]
        
        # 转换磁场到机体坐标系（需要用旋转矩阵的逆/转置）
        mag_body = rotation_matrix.T @ mag_enu
        
        # 添加硬铁偏置（恒定偏移）
        mag_body += self.mag_bias
        
        # 添加白噪声
        mag_noisy = mag_body + np.random.normal(0, MAG_NOISE_STD, 3)
        
        # 构造 MagneticField 消息
        mag_msg = MagneticField()
        mag_msg.header.stamp = msg.header.stamp
        mag_msg.header.frame_id = "base_link"
        mag_msg.magnetic_field.x = mag_noisy[0]
        mag_msg.magnetic_field.y = mag_noisy[1]
        mag_msg.magnetic_field.z = mag_noisy[2]
        
        # 设置协方差矩阵
        mag_var = MAG_NOISE_STD**2
        mag_msg.magnetic_field_covariance = [mag_var, 0, 0,
                                              0, mag_var, 0,
                                              0, 0, mag_var]
        
        self.pub_mag.publish(mag_msg)
        
    def odom_callback(self, msg):
        # print(self.alt0, self.lat0, self.lon0)
        # print(f"/{self.frame_prefix}/imu")
        t = msg.header.stamp.to_sec()
        pos = np.array([msg.pose.pose.position.x,
                        msg.pose.pose.position.y,
                        msg.pose.pose.position.z])
        quat = np.array([msg.pose.pose.orientation.w,
                        msg.pose.pose.orientation.x,
                        msg.pose.pose.orientation.y,
                        msg.pose.pose.orientation.z])
        
        if self.prev_pos is not None and self.prev_quat is not None and self.last_t is not None:
            # dt = t - self.last_t
            dt = 0.01
            if dt > 0:
                # --- 线加速度 ---
                vel = (pos - self.prev_pos) / dt
                lin_acc = (vel - self.prev_vel) / dt
                lin_acc[2] += GRAVITY_Z
                ang_vel = quat_to_ang_vel(self.prev_quat, quat, dt)
                ang_acc = (ang_vel - self.prev_ang_vel) / dt
                
                self.imu_publisher(msg, lin_acc, ang_acc, self.lin_acc_noise_std, ori_noise_std, quat, self.pub_imu)
                self.imu_publisher(msg, lin_acc, ang_acc, self.lin_acc_noise_std_hp, ori_noise_std, quat, self.pub_imu_hp)

                self.vel_publisher(msg, vel, self.lin_vel_noise_std, self.pub_vel)
                self.vel_publisher(msg, vel, self.lin_vel_noise_std_hp, self.pub_vel_hp)
                
                # 发布磁力计数据
                self.mag_publisher(msg, quat)

                self.prev_vel = vel
                self.prev_ang_vel = ang_vel

                # 发布 GPS 和 GPS 速度
                self.publish_gps_from_odom(msg)
        
        vel = np.array([msg.twist.twist.linear.x,
                        msg.twist.twist.linear.y,
                        msg.twist.twist.linear.z])
        
        n_pos = pos + np.random.normal(0, OUTPUT_POS_STD, 3)
        n_vel = vel + np.random.normal(0, OUTPUT_VEL_STD, 3)
        n_odom = Odometry()
        n_odom.header = msg.header
        n_odom.child_frame_id = msg.child_frame_id
        n_odom.pose.pose.position.x = n_pos[0]
        n_odom.pose.pose.position.y = n_pos[1]
        n_odom.pose.pose.position.z = n_pos[2]
        
        n_odom.twist.twist.linear.x = n_vel[0]
        n_odom.twist.twist.linear.y = n_vel[1]
        n_odom.twist.twist.linear.z = n_vel[2]
        
        self.pub_noisy_gt.publish(n_odom)
        
        self.prev_pos = pos
        self.prev_quat = quat
        self.last_t = t

    def publish_gps_from_odom(self, odom):
        # ENU加初始化偏移
        x_e = odom.pose.pose.position.x + self.init_x
        y_n = odom.pose.pose.position.y + self.init_y
        z_u = odom.pose.pose.position.z

        x_e += self.gps_bias[0]
        y_n += self.gps_bias[1]
        z_u += self.gps_bias[2]

        # ENU -> 经纬度转换
        lon, lat = self.trans_enu2lla.transform(x_e, y_n)
        alt = z_u

        # GPS噪声（单位换算）
        gps_noise = np.random.randn(3) * GPS_NOISE_STD
        lat += gps_noise[1] / 111320.0
        lon += gps_noise[0] / (40075000.0 * np.cos(np.radians(lat)) / 360.0)
        alt += gps_noise[2]

        # 构造NavSatFix消息
        gps_msg = NavSatFix()
        gps_msg.header = odom.header
        gps_msg.header.frame_id = f"drone_{self.drone_id}/gps_link"
        gps_msg.latitude = lat
        gps_msg.longitude = lon
        gps_msg.altitude = alt
        gps_msg.status.status = 0
        gps_msg.status.service = 1
        gps_msg.position_covariance = [gps_var, 0, 0,
                                       0, gps_var, 0,
                                       0, 0, gps_var]
        gps_msg.position_covariance_type = NavSatFix.COVARIANCE_TYPE_DIAGONAL_KNOWN

        self.pub_gps.publish(gps_msg)

        # GPS速度带噪声
        vel_now = np.array([
            odom.twist.twist.linear.x,
            odom.twist.twist.linear.y,
            odom.twist.twist.linear.z])
        gps_vel_noise = np.random.randn(3) * GPS_VEL_STD
        gps_vel = vel_now + gps_vel_noise

        gps_vel_msg = TwistStamped()
        gps_vel_msg.header = odom.header
        gps_vel_msg.twist.linear.x = gps_vel[0]
        gps_vel_msg.twist.linear.y = gps_vel[1]
        gps_vel_msg.twist.linear.z = gps_vel[2]

        self.pub_gps_vel.publish(gps_vel_msg)


if __name__ == "__main__":
    try:
        PublisherImuGps()
    except rospy.ROSInterruptException:
        pass
