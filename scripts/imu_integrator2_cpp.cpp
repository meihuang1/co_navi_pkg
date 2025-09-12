#include <ros/ros.h>
#include <sensor_msgs/Imu.h>
#include <nav_msgs/Odometry.h>
#include <geometry_msgs/Pose.h>
#include <geometry_msgs/Point.h>
#include <geometry_msgs/Quaternion.h>
#include <geometry_msgs/Twist.h>
#include <geometry_msgs/TwistStamped.h>
#include <Eigen/Dense>

// 全局变量 - 完全对应Python版本
Eigen::Vector3d pos_est(-300, 0, 6);
Eigen::Vector3d vel_est = Eigen::Vector3d::Zero();
Eigen::Vector3d ang_vel_est = Eigen::Vector3d::Zero();
Eigen::Vector4d ang_quat_est(1, 0, 0, 0);  // [w,x,y,z]

// 噪声速度相关变量 - 完全对应Python版本
Eigen::Vector3d noisy_vel = Eigen::Vector3d::Zero();
bool has_noisy_vel = false;

Eigen::Vector3d prev_lin_acc = Eigen::Vector3d::Zero();
Eigen::Vector3d prev_ang_acc = Eigen::Vector3d::Zero();
ros::Time last_t;

// 发布器
ros::Publisher odom_pub;

// 常量 - 对应Python版本
const double GRAVITY_Z = 9.80665;

// 积分函数 - 完全对应Python版本
Eigen::Vector3d integrate_lin_acc(const Eigen::Vector3d& prev_vel,
                                 const Eigen::Vector3d& lin_acc,
                                 const Eigen::Vector3d& prev_lin_acc,
                                 double dt) {
    return prev_vel + 0.5 * (prev_lin_acc + lin_acc) * dt;
}

Eigen::Vector3d integrate_vel(const Eigen::Vector3d& prev_pos,
                             const Eigen::Vector3d& vel,
                             double dt) {
    return prev_pos + vel * dt;
}

Eigen::Vector3d integrate_ang_acc(const Eigen::Vector3d& prev_ang_vel,
                                 const Eigen::Vector3d& ang_acc,
                                 const Eigen::Vector3d& prev_ang_acc,
                                 double dt) {
    return prev_ang_vel + 0.5 * (prev_ang_acc + ang_acc) * dt;
}

Eigen::Vector4d integrate_ang_vel(const Eigen::Vector4d& prev_quat,
                                 const Eigen::Vector3d& ang_vel,
                                 double dt) {
    // 简化的四元数积分，对应Python版本
    return prev_quat;  // 暂时不处理旋转
}

// 噪声速度回调函数 - 完全对应Python版本
void vel_noisy_callback(const geometry_msgs::TwistStamped::ConstPtr& msg) {
    noisy_vel = Eigen::Vector3d(msg->twist.linear.x,
                                msg->twist.linear.y,
                                msg->twist.linear.z);
    has_noisy_vel = true;
    // ROS_INFO("Received noisy velocity: [%.6f, %.6f, %.6f]", 
    //          noisy_vel.x(), noisy_vel.y(), noisy_vel.z());
}

// IMU回调函数 - 完全对应Python版本
void imu_callback(const sensor_msgs::Imu::ConstPtr& msg) {
    double t = msg->header.stamp.toSec();
    
    if (last_t.toSec() > 0) {  // 对应Python的 last_t is not None
        // dt = t - last_t
        double dt = 0.01;  // 对应Python的固定dt
        if (dt > 0) {
            // --- 获取线加速度并补偿重力 ---
            Eigen::Vector3d lin_acc(msg->linear_acceleration.x,
                                   msg->linear_acceleration.y,
                                   msg->linear_acceleration.z);
            lin_acc.z() -= GRAVITY_Z;  // 对应Python的 lin_acc[2] -= GRAVITY_Z

            // --- 获取角加速度 ---
            Eigen::Vector3d ang_acc(msg->angular_velocity.x,
                                   msg->angular_velocity.y,
                                   msg->angular_velocity.z);

            // --- 线速度积分 ---
            vel_est = integrate_lin_acc(vel_est, lin_acc, prev_lin_acc, dt);
            
            // --- 位置积分：优先使用噪声速度，否则使用积分速度 ---
            if (has_noisy_vel) {
                pos_est = integrate_vel(pos_est, noisy_vel, dt);
                ROS_INFO("Using noisy velocity for position: [%.6f, %.6f, %.6f]", 
                         noisy_vel.x(), noisy_vel.y(), noisy_vel.z());
            } else {
                pos_est = integrate_vel(pos_est, vel_est, dt);
                ROS_INFO("Using integrated velocity for position: [%.6f, %.6f, %.6f]", 
                         vel_est.x(), vel_est.y(), vel_est.z());
            }
            
            // 添加调试信息
            ROS_INFO("Acceleration: [%.6f, %.6f, %.6f]", lin_acc.x(), lin_acc.y(), lin_acc.z());
            ROS_INFO("Velocity: [%.6f, %.6f, %.6f]", vel_est.x(), vel_est.y(), vel_est.z());
            ROS_INFO("Position: [%.6f, %.6f, %.6f]", pos_est.x(), pos_est.y(), pos_est.z());
            ROS_INFO("dt: %.6f", dt);
            
            prev_lin_acc = lin_acc;

            // --- 角速度积分 ---
            ang_vel_est = integrate_ang_acc(ang_vel_est, ang_acc, prev_ang_acc, dt);
            prev_ang_acc = ang_acc;

            // --- 姿态积分 ---
            ang_quat_est = integrate_ang_vel(ang_quat_est, ang_vel_est, dt);

            // --- 发布 Odometry ---
            nav_msgs::Odometry odom_msg;
            odom_msg.header.stamp = msg->header.stamp;
            odom_msg.header.frame_id = "world";
            
            // 位置
            odom_msg.pose.pose.position.x = pos_est.x();
            odom_msg.pose.pose.position.y = pos_est.y();
            odom_msg.pose.pose.position.z = pos_est.z();
            
            // 姿态 - 对应Python的Quaternion(*ang_quat_est[1:], ang_quat_est[0])
            odom_msg.pose.pose.orientation.w = ang_quat_est[0];
            odom_msg.pose.pose.orientation.x = ang_quat_est[1];
            odom_msg.pose.pose.orientation.y = ang_quat_est[2];
            odom_msg.pose.pose.orientation.z = ang_quat_est[3];
            
            // 线速度
            odom_msg.twist.twist.linear.x = vel_est.x();
            odom_msg.twist.twist.linear.y = vel_est.y();
            odom_msg.twist.twist.linear.z = vel_est.z();
            
            // 角速度
            odom_msg.twist.twist.angular.x = ang_vel_est.x();
            odom_msg.twist.twist.angular.y = ang_vel_est.y();
            odom_msg.twist.twist.angular.z = ang_vel_est.z();
            
            odom_pub.publish(odom_msg);
            ROS_INFO("Position: [%.6f, %.6f, %.6f]", pos_est.x(), pos_est.y(), pos_est.z());
        }
    }
    last_t = msg->header.stamp;  // 对应Python的 last_t = t
}

int main(int argc, char** argv) {
    ros::init(argc, argv, "imu_to_odom");
    ros::NodeHandle nh;
    
    // 订阅IMU数据
    ros::Subscriber imu_sub = nh.subscribe("/drone_0/imu", 10, imu_callback);
    
    // 订阅噪声速度数据
    ros::Subscriber vel_sub = nh.subscribe("/drone_0/vel_noisy", 10, vel_noisy_callback);
    
    // 发布积分结果
    odom_pub = nh.advertise<nav_msgs::Odometry>("integrated_odom", 10);
    
    ROS_INFO("IMU integrator with noisy velocity started");
    ros::spin();
    
    return 0;
}