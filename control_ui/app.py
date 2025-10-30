#!/usr/bin/env python3
from flask import Flask, render_template, request, jsonify, url_for
import subprocess
import signal
import os
import threading
import rospy
from nav_msgs.msg import Odometry

STATIC_DIR = "/home/adminn/ros_ws/Fast_Lab/ego-planner-swarm/src/co_navi_pkg/static"
app = Flask(__name__, static_folder=STATIC_DIR)
current_process = None

speed_file = "/home/adminn/ros_ws/Fast_Lab/ego-planner-swarm/src/co_navi_pkg/control_ui/data/latest_speed.txt"
gps_file = "/home/adminn/ros_ws/Fast_Lab/ego-planner-swarm/src/co_navi_pkg/control_ui/data/latest_gps.txt"
imu_file = "/home/adminn/ros_ws/Fast_Lab/ego-planner-swarm/src/co_navi_pkg/control_ui/data/latest_imu.txt"
mag_file = "/home/adminn/ros_ws/Fast_Lab/ego-planner-swarm/src/co_navi_pkg/control_ui/data/latest_mag.txt"
distances_file = "/home/adminn/ros_ws/Fast_Lab/ego-planner-swarm/src/co_navi_pkg/control_ui/data/latest_distances.txt"


log_dir = "/home/adminn/ros_ws/Fast_Lab/ego-planner-swarm/log_files"
plot_script = "/home/adminn/ros_ws/Fast_Lab/ego-planner-swarm/src/co_navi_pkg/scripts/logs_plot.py"

# 路径映射
launch_paths = {
    "低速": {
        "基于低成本惯性器件的视觉/INS的导航算法": "F_low_imu_vision.launch",
        "基于低成本惯性器件的GNSS/INS的导航算法": "F_low_imu_gps.launch",
        "基于视觉/INS/地磁等多传感器融合方法的仿生导航算法": "F_low_imu_vision_high_precision.launch",
        "基于相对测量信息的协同导航算法": "F_low_cooperative_navi.launch",
        "空地异构协同定位算法": "F_low_cooperative_navi_hetero.launch"
    },
    "中速": {
        "基于低成本惯性器件的视觉/INS的导航算法": "F_mid_imu_vision.launch",
        "基于低成本惯性器件的GNSS/INS的导航算法": "F_mid_imu_gps.launch",
        "基于视觉/INS/地磁等多传感器融合方法的仿生导航算法": "F_mid_imu_vision_high_precision.launch",
        "基于相对测量信息的协同导航算法": "F_mid_cooperative_navi.launch"
    },
    "高速": {
        "基于低成本惯性器件的视觉/INS的导航算法": "F_high_imu_vision.launch",
        "基于低成本惯性器件的GNSS/INS的导航算法": "F_high_imu_gps.launch",
        "基于视觉/INS/地磁等多传感器融合方法的仿生导航算法": "F_high_imu_vision_high_precision.launch",
        "基于相对测量信息的协同导航算法": "F_high_cooperative_navi.launch"
    }
}

base_path = "/home/adminn/ros_ws/Fast_Lab/ego-planner-swarm/src/co_navi_pkg/launch"
speed_dirs = {
    "低速": "low_speed/FinalTest",
    "中速": "mid_speed/FinalTest",
    "高速": "high_speed/FinalTest"
}

fusion_modes = {
    "基于低成本惯性器件的视觉/INS的导航算法": "imu_vision",
    "基于低成本惯性器件的GNSS/INS的导航算法": "imu_gps",
    "基于视觉/INS/地磁等多传感器融合方法的仿生导航算法": "imu_vision_high_precision",
    "基于相对测量信息的协同导航算法": "cooperation_navigation",
    "空地异构协同定位算法": "cooperation_navigation_hetero",
}

@app.route("/current_speed")
def current_speed():
    if os.path.exists(speed_file):
        try:
            with open(speed_file, "r") as f:
                speed = float(f.read().strip())
        except:
            speed = 0.0
    else:
        speed = 0.0
    return jsonify({"speed": round(speed, 3)})

@app.route("/multi_agent_speeds")
def multi_agent_speeds():
    """获取多智能体速度信息（drone和car）"""
    data_dir = "/home/adminn/ros_ws/Fast_Lab/ego-planner-swarm/src/co_navi_pkg/control_ui/data"
    agents_data = []
    
    # 定义智能体配置：(prefix, id, display_name)
    agents_config = [
        ("drone", 0, "无人机"),
        ("car", 1, "车辆")
    ]
    
    for prefix, agent_id, display_name in agents_config:
        speed_file_path = os.path.join(data_dir, f"{prefix}_latest_speed.txt")
        gps_file_path = os.path.join(data_dir, f"{prefix}_latest_gps.txt")
        imu_file_path = os.path.join(data_dir, f"{prefix}_latest_imu.txt")
        
        # 读取速度
        speed = 0.0
        if os.path.exists(speed_file_path):
            try:
                with open(speed_file_path, "r") as f:
                    speed = float(f.read().strip())
            except:
                speed = 0.0
        
        # 读取GPS数据
        gps_data = "GPS数据不可用"
        if os.path.exists(gps_file_path):
            try:
                with open(gps_file_path, "r") as f:
                    gps_data = f.read().strip()
            except:
                pass
        
        # 读取IMU数据
        imu_data = "IMU数据不可用"
        if os.path.exists(imu_file_path):
            try:
                with open(imu_file_path, "r") as f:
                    imu_data = f.read().strip()
            except:
                pass
        
        # 构建智能体数据
        agents_data.append({
            "id": agent_id,
            "type": prefix,
            "name": f"{display_name} ({prefix.capitalize()} {agent_id})",
            "speed": round(speed, 3),
            "gps": gps_data,
            "imu": imu_data
        })
    
    return jsonify({"agents": agents_data})

@app.route("/current_gps")
def current_gps():
    # 检查当前选择的算法
    current_algo = request.args.get('algo', '')
    if 'GNSS/INS' not in current_algo:
        return jsonify({"gps": "GPS数据不可用", "show": False})
    
    if os.path.exists(gps_file):
        try:
            with open(gps_file, "r") as f:
                gps_data = f.read().strip()
        except:
            gps_data = "GPS数据不可用"
    else:
        gps_data = "GPS数据不可用"
    return jsonify({"gps": gps_data, "show": True})

@app.route("/current_imu")
def current_imu():
    # 检查当前选择的算法
    current_algo = request.args.get('algo', '')
    # 协同导航算法和视觉/GNSS算法不显示IMU数据（它们有独立显示）
    if '协同导航' in current_algo or '空地异构' in current_algo:
        return jsonify({"imu": "IMU数据不可用", "show": False})
    
    # 地磁算法显示IMU
    if os.path.exists(imu_file):
        try:
            with open(imu_file, "r") as f:
                imu_data = f.read().strip()
        except:
            imu_data = "IMU数据不可用"
    else:
        imu_data = "IMU数据不可用"
    return jsonify({"imu": imu_data, "show": True})

@app.route("/current_mag")
def current_mag():
    # 检查当前选择的算法
    current_algo = request.args.get('algo', '')
    # 只有基于视觉/INS/地磁等多传感器融合方法的仿生导航算法才显示磁力计数据
    if '地磁' not in current_algo:
        return jsonify({"mag": "磁力计数据不可用", "show": False})
    
    if os.path.exists(mag_file):
        try:
            with open(mag_file, "r") as f:
                mag_data = f.read().strip()
        except:
            mag_data = "磁力计数据不可用"
    else:
        mag_data = "磁力计数据不可用"
    return jsonify({"mag": mag_data, "show": True})

@app.route("/current_distances")
def current_distances():
    # 检查当前选择的算法
    current_algo = request.args.get('algo', '')
    # 只有协同导航算法才显示距离数据
    if '协同导航' not in current_algo and '空地异构' not in current_algo:
        return jsonify({"distances": "距离数据不可用", "show": False})
    
    if os.path.exists(distances_file):
        try:
            with open(distances_file, "r") as f:
                distances_data = f.read().strip()
        except:
            distances_data = "距离数据不可用"
    else:
        distances_data = "距离数据不可用"
    return jsonify({"distances": distances_data, "show": True})

@app.route("/")
def index():
    return render_template(
        "index.html",
        speeds=list(launch_paths.keys()),
        algos=list(launch_paths["低速"].keys()),
        launch_paths=launch_paths  # 必须传给模板
    )

@app.route("/load", methods=["POST"])
def load():
    global current_process
    speed = request.json["speed"]
    algo = request.json["algo"]

    if current_process:
        return jsonify({"status": "error", "message": "已有任务在运行，请先停止"})

    launch_file = os.path.join(base_path, speed_dirs[speed], launch_paths[speed][algo])
    cmd = ["roslaunch", launch_file]

    current_process = subprocess.Popen(cmd, preexec_fn=os.setsid,
                                       stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
    return jsonify({"status": "ok", "message": f"已加载 {speed} + {algo}"})

@app.route("/run", methods=["POST"])
def run():
    cmd = ["rostopic", "pub", "/run_cmd", "std_msgs/Int32", "data: 1", "-1"]
    subprocess.Popen(cmd, stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
    return jsonify({"status": "ok", "message": "已发布运行指令"})

@app.route("/stop", methods=["POST"])
def stop():
    global current_process
    if current_process:
        os.killpg(os.getpgid(current_process.pid), signal.SIGINT)
        current_process = None
        return jsonify({"status": "ok", "message": "已停止所有进程"})
    return jsonify({"status": "error", "message": "当前没有运行任务"})

@app.route("/analyze", methods=["POST"])
def analyze():
    speed = request.json["speed"]
    algo = request.json["algo"]

    run_mode = {"低速": "low", "中速": "mid", "高速": "high"}[speed]
    fusion_mode = fusion_modes[algo]
    
    # 判断是否需要同时分析 drone 和 car 的数据
    need_both = algo in [
        "基于低成本惯性器件的视觉/INS的导航算法",
        "基于低成本惯性器件的GNSS/INS的导航算法"
    ]
    
    all_stats = []
    all_images = []
    
    # 需要分析的前缀列表
    prefixes = ["drone", "car"] if need_both else [""]
    
    for prefix in prefixes:
        if prefix:
            log_file = f"{prefix}_{run_mode}_{fusion_mode}.csv"
            prefix_label = f"【{prefix.upper()}】"
        else:
            log_file = f"{run_mode}_{fusion_mode}.csv"
            prefix_label = ""
            
        log_path = os.path.join(log_dir, log_file)

        if not os.path.exists(log_path):
            all_stats.append(f"{prefix_label}日志文件不存在: {log_file}")
            continue

        try:
            result = subprocess.run(
                ["python3", plot_script, log_path],
                capture_output=True, text=True, check=True
            )
            output = result.stdout.strip().splitlines()

            if prefix_label:
                all_stats.append(f"\n{prefix_label} 分析结果:")
                
            for line in output:
                if line.startswith("PLOT_IMAGE:"):
                    all_images.append(os.path.basename(line.split(":", 1)[1].strip()))
                elif line.startswith("STATS:") or line.strip() == "":
                    continue
                else:
                    all_stats.append(line)
                    
        except subprocess.CalledProcessError as e:
            all_stats.append(f"{prefix_label}分析失败: {e.stderr}")

    if not all_stats and not all_images:
        return jsonify({"status": "error", "message": "分析失败: 无数据"})

    return jsonify({
        "status": "ok",
        "stats": "\n".join(all_stats),
        "images": [url_for("static", filename=img) for img in all_images]
    })

if __name__ == "__main__":
    # Flask debug 关闭，避免 reloader 影响 ROS 节点
    app.run(host="127.0.0.1", port=6677, debug=False)
