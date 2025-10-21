#!/usr/bin/env python3
import csv
import math
import sys
import os
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt

STATIC_DIR = "/home/adminn/ros_ws/Fast_Lab/ego-planner-swarm/src/co_navi_pkg/static"
os.makedirs(STATIC_DIR, exist_ok=True)

def load_csv(file_path):
    times_gt, pos_gt, vel_gt = [], [], []
    times_fused, pos_fused, vel_fused = [], [], []
    times_err, pos_err, vel_err = [], [], []

    with open(file_path, "r") as f:
        reader = csv.reader(f)
        header = next(reader)
        for row in reader:
            # ground truth
            if row[0]:
                t = float(row[0])
                times_gt.append(t)
                pos_gt.append([float(row[1]), float(row[2]), float(row[3])])
                vel_gt.append([float(row[4]), float(row[5]), float(row[6])])
            # fused odom
            if row[10]:
                t = float(row[10])
                times_fused.append(t)
                pos_fused.append([float(row[11]), float(row[12]), float(row[13])])
                vel_fused.append([float(row[14]), float(row[15]), float(row[16])])
            # fusion err_norm
            if row[7]:
                t = float(row[7])
                times_err.append(t)
                pos_err.append(float(row[8]))
                vel_err.append(float(row[9]))

    # 时间对齐
    if times_gt:
        t0 = times_gt[0]
        times_gt = [t - t0 for t in times_gt]
    if times_fused:
        t0 = times_fused[0]
        times_fused = [t - t0 for t in times_fused]
    if times_err:
        t0 = times_err[0]
        times_err = [t - t0 for t in times_err]

    return times_gt, pos_gt, vel_gt, times_fused, pos_fused, vel_fused, times_err, pos_err, vel_err

def compute_stats(values, label=""):
    if not values:
        return
    n = len(values)
    mean_val = sum(values)/n
    max_val = max(values)
    mse = sum(v*v for v in values)/n
    print(f"{label}: mean={mean_val:.4f}, max={max_val:.4f}, mse={mse:.4f}")
    

def vector_norm_list(vec_list):
    return [math.sqrt(x[0]**2 + x[1]**2 + x[2]**2) for x in vec_list]

def compute_stats_table(pos_err, vel_err):
    # 计算指标
    def stats(values):
        n = len(values)
        mean_val = sum(values)/n
        max_val = max(values)
        mse = sum(v*v for v in values)/n
        return mean_val, max_val, mse

    pos_mean, pos_max, pos_mse = stats(pos_err) if pos_err else (0,0,0)
    vel_mean, vel_max, vel_mse = stats(vel_err) if vel_err else (0,0,0)

    # 构建表格
    table = f"""
+---------------------+----------+---------+---------+
|       Metric        |   Mean   |   Max   |   RMSE  |
+---------------------+----------+---------+---------+
| Position error [m]  | {pos_mean:7.4f}  | {pos_max:7.4f} | {pos_mse:7.4f} |
| Velocity error [m/s]| {vel_mean:7.4f}  | {vel_max:7.4f} | {vel_mse:7.4f} |
+---------------------+----------+---------+---------+
"""
    print("ERROR_OUTPUT:")
    print(table)


def plot_and_save(file_path):
    base_name = os.path.basename(file_path).replace(".csv","")
    times_gt, pos_gt, vel_gt, times_fused, pos_fused, vel_fused, times_err, pos_err, vel_err = load_csv(file_path)

    fig, axs = plt.subplots(4, 2, figsize=(15, 16))

    # 提取x, y, z分量
    def extract_component(data_list, index):
        return [item[index] for item in data_list] if data_list else []

    pos_gt_x = extract_component(pos_gt, 0)
    pos_gt_y = extract_component(pos_gt, 1)
    pos_gt_z = extract_component(pos_gt, 2)
    pos_fused_x = extract_component(pos_fused, 0)
    pos_fused_y = extract_component(pos_fused, 1)
    pos_fused_z = extract_component(pos_fused, 2)

    vel_gt_x = extract_component(vel_gt, 0)
    vel_gt_y = extract_component(vel_gt, 1)
    vel_gt_z = extract_component(vel_gt, 2)
    vel_fused_x = extract_component(vel_fused, 0)
    vel_fused_y = extract_component(vel_fused, 1)
    vel_fused_z = extract_component(vel_fused, 2)

    # 计算各维度的误差
    def compute_component_error(gt_times, gt_data, fused_times, fused_data):
        errors = []
        error_times = []
        for i, t in enumerate(gt_times):
            # 找到最接近的fused时间点
            if fused_times:
                closest_idx = min(range(len(fused_times)), key=lambda i: abs(fused_times[i] - t))
                error = abs(gt_data[i] - fused_data[closest_idx])
                errors.append(error)
                error_times.append(t)
        return error_times, errors

    # 计算各维度误差
    pos_err_x_times, pos_err_x = compute_component_error(times_gt, pos_gt_x, times_fused, pos_fused_x)
    pos_err_y_times, pos_err_y = compute_component_error(times_gt, pos_gt_y, times_fused, pos_fused_y)
    pos_err_z_times, pos_err_z = compute_component_error(times_gt, pos_gt_z, times_fused, pos_fused_z)

    vel_err_x_times, vel_err_x = compute_component_error(times_gt, vel_gt_x, times_fused, vel_fused_x)
    vel_err_y_times, vel_err_y = compute_component_error(times_gt, vel_gt_y, times_fused, vel_fused_y)
    vel_err_z_times, vel_err_z = compute_component_error(times_gt, vel_gt_z, times_fused, vel_fused_z)
    
    # 计算真正的二范数误差
    def compute_norm_error(err_x_times, err_x, err_y_times, err_y, err_z_times, err_z):
        # 找到所有时间点的交集
        all_times = sorted(set(err_x_times + err_y_times + err_z_times))
        norm_errors = []
        norm_times = []
        
        for t in all_times:
            # 找到最接近的x, y, z误差值
            if err_x_times:
                x_idx = min(range(len(err_x_times)), key=lambda i: abs(err_x_times[i] - t))
                err_x_val = err_x[x_idx]
            else:
                err_x_val = 0.0
                
            if err_y_times:
                y_idx = min(range(len(err_y_times)), key=lambda i: abs(err_y_times[i] - t))
                err_y_val = err_y[y_idx]
            else:
                err_y_val = 0.0
                
            if err_z_times:
                z_idx = min(range(len(err_z_times)), key=lambda i: abs(err_z_times[i] - t))
                err_z_val = err_z[z_idx]
            else:
                err_z_val = 0.0
            
            # 计算二范数
            norm_error = math.sqrt(err_x_val**2 + err_y_val**2 + err_z_val**2)
            norm_errors.append(norm_error)
            norm_times.append(t)
            
        return norm_times, norm_errors
    
    # 计算真正的二范数误差
    real_pos_err_times, real_pos_err = compute_norm_error(pos_err_x_times, pos_err_x, pos_err_y_times, pos_err_y, pos_err_z_times, pos_err_z)
    real_vel_err_times, real_vel_err = compute_norm_error(vel_err_x_times, vel_err_x, vel_err_y_times, vel_err_y, vel_err_z_times, vel_err_z)
    
    # 计算统计数据 - 使用实时计算的误差
    compute_stats_table(real_pos_err, real_vel_err)

    # X轴对比 (0,0) 和 (0,1)
    axs[0,0].plot(times_gt, pos_gt_x, label="GT pos x", color="blue")
    axs[0,0].plot(times_fused, pos_fused_x, label="Fused pos x", color="red")
    axs[0,0].set_ylabel("Position X [m]")
    axs[0,0].legend()
    axs[0,0].set_title("Position X comparison")

    axs[0,1].plot(times_gt, vel_gt_x, label="GT vel x", color="blue")
    axs[0,1].plot(times_fused, vel_fused_x, label="Fused vel x", color="red")
    axs[0,1].set_ylabel("Velocity X [m/s]")
    axs[0,1].legend()
    axs[0,1].set_title("Velocity X comparison")

    # Y轴对比 (1,0) 和 (1,1)
    axs[1,0].plot(times_gt, pos_gt_y, label="GT pos y", color="blue")
    axs[1,0].plot(times_fused, pos_fused_y, label="Fused pos y", color="red")
    axs[1,0].set_ylabel("Position Y [m]")
    axs[1,0].legend()
    axs[1,0].set_title("Position Y comparison")

    axs[1,1].plot(times_gt, vel_gt_y, label="GT vel y", color="blue")
    axs[1,1].plot(times_fused, vel_fused_y, label="Fused vel y", color="red")
    axs[1,1].set_ylabel("Velocity Y [m/s]")
    axs[1,1].legend()
    axs[1,1].set_title("Velocity Y comparison")

    # Z轴对比 (2,0) 和 (2,1)
    axs[2,0].plot(times_gt, pos_gt_z, label="GT pos z", color="blue")
    axs[2,0].plot(times_fused, pos_fused_z, label="Fused pos z", color="red")
    axs[2,0].set_ylabel("Position Z [m]")
    axs[2,0].legend()
    axs[2,0].set_title("Position Z comparison")

    axs[2,1].plot(times_gt, vel_gt_z, label="GT vel z", color="blue")
    axs[2,1].plot(times_fused, vel_fused_z, label="Fused vel z", color="red")
    axs[2,1].set_ylabel("Velocity Z [m/s]")
    axs[2,1].legend()
    axs[2,1].set_title("Velocity Z comparison")

    # 误差曲线 (3,0) 和 (3,1) - 使用实时计算的二范数
    axs[3,0].plot(real_pos_err_times, real_pos_err, label="Real Position Error Norm", color="b", linewidth=2)
    axs[3,0].plot(times_err, pos_err, label="CSV Position Error Norm", color="orange", alpha=0.7, linestyle="--")
    axs[3,0].set_ylabel("Position error [m]")
    axs[3,0].legend()
    axs[3,0].set_xlabel("Time [s]")
    axs[3,0].set_title("Position Error (Real vs CSV)")

    axs[3,1].plot(real_vel_err_times, real_vel_err, label="Real Velocity Error Norm", color="r", linewidth=2)
    axs[3,1].plot(times_err, vel_err, label="CSV Velocity Error Norm", color="orange", alpha=0.7, linestyle="--")
    axs[3,1].set_ylabel("Velocity error [m/s]")
    axs[3,1].legend()
    axs[3,1].set_xlabel("Time [s]")
    axs[3,1].set_title("Velocity Error (Real vs CSV)")

    plt.suptitle(base_name, fontsize=14)
    plt.tight_layout(rect=[0, 0, 1, 0.95])

    save_path = os.path.join(STATIC_DIR, f"{base_name}_error.png")
    plt.savefig(save_path, dpi=300)
    plt.close(fig)

    # 打印图片路径给 Flask
    print("PLOT_IMAGE:", save_path)

if __name__ == "__main__":
    if len(sys.argv)<2:
        print("Usage: logs_plot.py <logfile.csv>")
        sys.exit(1)

    file_path = sys.argv[1]
    plot_and_save(file_path)