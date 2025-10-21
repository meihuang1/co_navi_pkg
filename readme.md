# 无人集群协同导航

## 目录
- [系统简介](#系统简介)
- [环境配置](#环境配置)
- [快速开始](#快速开始)
- [Web控制界面](#web控制界面)
- [支持的算法](#支持的算法)
- [系统架构](#系统架构)
- [数据分析](#数据分析)

## 系统简介

无人集群协同导航系统是一个基于 ROS 的多无人机协同定位与导航平台，集成了多种传感器融合算法和协同定位方法。系统提供了友好的 Web 控制界面，支持实时监控和数据分析。

**主要特性：**
- 🚁 支持多无人机集群协同导航
- 🎯 集成 EGO-Planner 智能路径规划
- 📊 多传感器融合（视觉、IMU、GPS、地磁）
- 🌐 Web 可视化控制界面
- 📈 实时数据监控和离线分析
- 🔄 支持低速、中速、高速三种运行模式

## 环境配置

### 1. 克隆并编译

```bash
cd ~/ros_ws/Fast_Lab/ego-planner-swarm/src
git clone <repository_url> co_navi_pkg
cd ~/ros_ws/Fast_Lab/ego-planner-swarm
catkin_make
source devel/setup.bash
```

### 2. 安装 Python 依赖

```bash
# 基础依赖
pip install pyproj

# Web 界面依赖
pip install flask

# 数据分析依赖
pip install pandas matplotlib numpy
```

### 3. 查看 TF 树（可选）

```bash
rosrun tf view_frames
```

## 快速开始

### 方式一：命令行启动（传统方式）

#### 低速模式
```bash
roslaunch co_navi_pkg co_navi_low.launch
```

#### 中速模式
```bash
roslaunch co_navi_pkg co_navi_mid.launch
```

#### 高速模式
```bash
roslaunch co_navi_pkg co_navi_high.launch
```

### 方式二：Web 界面启动（推荐）

1. **启动 ROS Master**
```bash
roscore
```

2. **启动 Web 控制界面**
```bash
cd src/co_navi_pkg/control_ui
python3 app.py
```

3. **打开浏览器访问**
```
http://127.0.0.1:6677
```

## Web控制界面

### 功能说明

#### 1. 场景配置
- **速度场景选择**：低速 / 中速 / 高速
- **定位算法选择**：根据速度场景自动更新可用算法列表

#### 2. 控制按钮

| 按钮 | 功能 | 说明 |
|------|------|------|
| 加载环境 | 启动选定的 launch 文件 | 初始化仿真环境和传感器 |
| 运行 | 发送运行指令 | 发布 `/run_cmd` 话题，启动无人机任务 |
| 停止 | 停止当前任务 | 终止所有 ROS 进程 |
| 分析 | 生成数据分析报告 | 解析日志文件并生成可视化图表 |

#### 3. 实时数据监控

根据选择的算法，界面会动态显示相应的传感器数据：

- **速度监控**：实时显示无人机当前速度（刷新频率：200ms）
- **GPS 数据**：显示经纬度、高度信息（仅 GNSS/INS 算法）
- **IMU 数据**：显示加速度、角速度信息（不包含协同导航算法）
- **磁力计数据**：显示三轴磁场强度（仅地磁融合算法）
- **智能体距离**：显示多机之间的相对距离（仅协同导航算法）

#### 4. 数据分析

点击"分析"按钮后，系统会自动：
- 读取对应的日志文件（CSV 格式）
- 计算统计指标（均值、标准差、误差等）
- 生成可视化图表（轨迹图、误差曲线等）
- 在网页中展示分析结果

### Web 界面架构

```
control_ui/
├── app.py                    # Flask 后端服务
├── templates/
│   └── index.html           # 前端页面
├── data/                    # 实时数据文件
│   ├── latest_speed.txt     # 速度数据
│   ├── latest_gps.txt       # GPS 数据
│   ├── latest_imu.txt       # IMU 数据
│   ├── latest_mag.txt       # 磁力计数据
│   └── latest_distances.txt # 距离数据
└── static/                  # 生成的图表文件
```

## 支持的算法

### 1. 基于低成本惯性器件的视觉/INS的导航算法
- **传感器**：相机 + IMU
- **适用场景**：所有速度模式
- **特点**：基于视觉里程计的惯性导航融合

### 2. 基于低成本惯性器件的GNSS/INS的导航算法
- **传感器**：GPS + IMU
- **适用场景**：所有速度模式
- **特点**：GPS 辅助的惯性导航系统

### 3. 基于视觉/INS/地磁等多传感器融合方法的仿生导航算法
- **传感器**：相机 + IMU + 磁力计
- **适用场景**：所有速度模式
- **特点**：高精度多传感器融合，仿生导航

### 4. 基于相对测量信息的协同导航算法
- **传感器**：相对距离测量
- **适用场景**：所有速度模式
- **特点**：多机协同定位，提高整体导航精度

### 5. 空地异构协同定位算法
- **传感器**：相对距离测量
- **适用场景**：仅低速模式
- **特点**：支持空中无人机与地面机器人异构协同

## 系统架构

```
无人机集群协同导航系统
├── 地图生成模块 (map_generator)
│   └── 动态障碍物生成与管理
│
├── 多机协调模块 (drones.launch)
│   ├── 多无人机实例化
│   └── 通信与协调控制
│
├── 单机导航模块 (single_drone.launch)
│   ├── EGO-Planner 路径规划
│   ├── 传感器融合 (IMU + 视觉 + GPS)
│   ├── 位置估计与导航
│   └── 控制器
│
├── 协同定位模块 (cooperative_localization)
│   ├── 相对测量处理
│   └── 分布式状态估计
│
├── 距离测量模块 (distance_calculator)
│   └── 智能体间距离计算
│
└── Web 控制界面 (control_ui)
    ├── 实时数据监控
    ├── 任务控制
    └── 数据分析与可视化
```

## 数据分析

### 日志文件位置

```bash
~/ros_ws/Fast_Lab/ego-planner-swarm/log_files/
```

### 日志文件命名规则

```
{speed}_{fusion_mode}.csv
```

示例：
- `low_imu_vision.csv` - 低速视觉/INS 日志
- `mid_imu_gps.csv` - 中速 GNSS/INS 日志
- `high_cooperation_navigation.csv` - 高速协同导航日志

### 分析脚本

```bash
python3 src/co_navi_pkg/scripts/logs_plot.py <log_file_path>
```

生成的图表会自动保存在 `static/` 目录，并可在 Web 界面查看。

## 常见问题

### 1. Web 界面无法访问
- 检查 Flask 服务是否正常启动
- 确认端口 6677 没有被占用
- 检查防火墙设置

### 2. 实时数据不显示
- 确认对应的数据文件是否存在（`control_ui/data/` 目录）
- 检查 ROS 话题是否正常发布
- 确认选择的算法与数据类型匹配

### 3. 分析功能报错
- 检查日志文件是否存在
- 确认日志文件格式正确（CSV）
- 查看 `logs_plot.py` 脚本输出的错误信息

## 项目结构

```
co_navi_pkg/
├── launch/               # Launch 文件
│   ├── low_speed/       # 低速模式
│   ├── mid_speed/       # 中速模式
│   └── high_speed/      # 高速模式
├── scripts/             # Python 脚本
│   └── logs_plot.py     # 数据分析脚本
├── control_ui/          # Web 控制界面
│   ├── app.py
│   ├── templates/
│   ├── data/
│   └── static/
├── src/                 # C++ 源代码
├── include/             # 头文件
└── readme.md            # 本文档
```

## 开发者信息

- **项目名称**：无人集群协同导航系统
- **版本**：1.0
- **ROS 版本**：ROS Melodic / Noetic
- **许可证**：待定