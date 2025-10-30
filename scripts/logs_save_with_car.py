#!/usr/bin/env python3
import rospy
import os
import csv
from std_msgs.msg import Float64MultiArray
from nav_msgs.msg import Odometry

class TopicLogger:
    def __init__(self):
        # 日志保存目录
        self.log_dir = "/home/adminn/ros_ws/Fast_Lab/ego-planner-swarm/log_files"
        os.makedirs(self.log_dir, exist_ok=True)

        # 从 param 读取 run_mode、fusion_mode 和 drone_id
        self.run_mode = rospy.get_param("~run_mode", "default")
        self.fusion_mode = rospy.get_param("~fusion_mode", "imu_gps")
        self.drone_id = rospy.get_param("~drone_id", 0)
        
        # 根据 drone_id 确定前缀
        prefix = "drone" if self.drone_id == 0 else "car"

        # 输出文件名
        file_path = os.path.join(
            self.log_dir, f"{prefix}_{self.run_mode}_{self.fusion_mode}.csv"
        )
        self.file = open(file_path, "w", newline="")
        self.writer = csv.writer(self.file)

        # 写表头
        self.writer.writerow([
            "stamp_gt", "x_gt", "y_gt", "z_gt", "vx_gt", "vy_gt", "vz_gt",
            "stamp_fusion", "pos_err_norm", "vel_err_norm",
            "stamp_fused", "x_fused", "y_fused", "z_fused", "vx_fused", "vy_fused", "vz_fused"
        ])

        # 订阅 fusion 话题和额外 fused odom (根据 drone_id 动态生成话题)
        topics_float = {
            "imu_gps": (f"/drone_{self.drone_id}/error_ig_global", f"/drone_{self.drone_id}/odom_fused_IG_global"),
            "imu_vision": (f"/drone_{self.drone_id}/error_iv", f"/drone_{self.drone_id}/odom_fused_IV"),
            "imu_vision_high_precision": (f"/drone_{self.drone_id}/error_iv_hp", f"/drone_{self.drone_id}/odom_fused_IV_hp"),
            "cooperation_navigation": (f"/drone_{self.drone_id}/co_loc_error", f"/drone_{self.drone_id}/odom_fused_cooperative_pose"),
            "cooperation_navigation_hetero": (f"/drone_{self.drone_id}/co_loc_error", f"/drone_{self.drone_id}/odom_fused_cooperative_pose"),
        }

        fusion_topic, fused_topic = topics_float.get(self.fusion_mode, (None, None))

        if fusion_topic:
            rospy.Subscriber(fusion_topic, Float64MultiArray, self.err_norm_callback)
        if fused_topic:
            rospy.Subscriber(fused_topic, Odometry, self.fused_odom_callback)

        # ground truth (根据 drone_id 动态生成话题)
        rospy.Subscriber(f"/drone_{self.drone_id}_visual_slam/odom_n", Odometry, self.odom_callback)

        rospy.loginfo(
            "TopicLogger initialized, logging to %s (drone_id=%d, mode=%s, fusion=%s)",
            file_path,
            self.drone_id,
            self.run_mode,
            self.fusion_mode,
        )

    def err_norm_callback(self, msg: Float64MultiArray):
        stamp = rospy.Time.now().to_sec()
        pos_err = msg.data[3]  # 原 pos_err_norm
        vel_err = msg.data[7]  # 原 vel_err_norm
        row = ["", "", "", "", "", "", "", stamp, pos_err, vel_err, "", "", "", "", "", "", ""]
        self.writer.writerow(row)
        self.file.flush()

    def odom_callback(self, msg: Odometry):
        stamp = msg.header.stamp.to_sec()
        pos = msg.pose.pose.position
        vel = msg.twist.twist.linear
        row = [stamp, pos.x, pos.y, pos.z, vel.x, vel.y, vel.z, "", "", "", "", "", "", "", "", "", ""]
        self.writer.writerow(row)
        self.file.flush()

    def fused_odom_callback(self, msg: Odometry):
        stamp = msg.header.stamp.to_sec()
        pos = msg.pose.pose.position
        vel = msg.twist.twist.linear
        row = ["", "", "", "", "", "", "", "", "", "", stamp, pos.x, pos.y, pos.z, vel.x, vel.y, vel.z]
        self.writer.writerow(row)
        self.file.flush()

    def __del__(self):
        self.file.close()


if __name__ == "__main__":
    rospy.init_node("topic_logger")
    logger = TopicLogger()
    rospy.spin()
