# SPR_Drone_27

面向 RoboMaster 无人机的 ROS 2 视觉惯性定位（VIO）与导航项目。D435i 双目红外可搭配内置 IMU 或 PX4 飞控 IMU 试跑 OpenVINS。A0 的目标是输出机体位姿和定位状态。

[需求与架构](Project.md) · [跨模块接口](docs/interfaces.md) · [协作规则](AGENTS.md)

## 首次构建

开发环境为 Ubuntu 24.04、ROS 2 Jazzy 和系统 Python 3。需安装 colcon、vcstool、rosdep 和与相机驱动兼容的 librealsense2 SDK。

外部 ROS 包版本由[依赖清单](dependencies.repos)固定，OpenVINS 由 Git 子模块固定。不同 ROS 2 发行版使用各自的构建目录。在仓库根目录构建 D435i 试跑所需的包。

```bash
source /opt/ros/jazzy/setup.bash
git submodule update --init --recursive
vcs import . < dependencies.repos
rosdep install --from-paths src --ignore-src -r -y
bash build_workspace.sh --packages-up-to drone_bringup
source install/setup.bash
```

## D435i 双目 VIO

**仅用于离线和台架测试，实机精度尚未验证。** 快速运动时初始化可能导致严重漂移。

### 启动与可视化

连接 D435i 后用 [vio.launch.py](src/drone_bringup/launch/vio.launch.py) 启动双目、内置 IMU 和 OpenVINS。默认关闭深度流。相机对准有纹理的场景，先静止数秒再移动。需要可视化时，在启动命令末尾加 `rviz:=true`。

```bash
ros2 launch drone_bringup vio.launch.py
```

在另一个已加载工作区的终端订阅 OpenVINS 原始输出。初始化及惯性传播成功后，应收到一条 IMU 里程计消息。

```bash
ros2 topic echo /ov_msckf/odomimu --once
```

### Bag 回放

使用已有驱动或回放 bag 时，启动命令加 `start_camera:=false`。回放时在另一终端执行 `ros2 bag play <bag目录>`。bag 需包含以下三个话题。

| 话题 | 输入 |
|---|---|
| `/camera/camera/infra1/image_rect_raw`、`/camera/camera/infra2/image_rect_raw` | 矫正红外双目，848 × 480，mono8，实时采集默认请求 60 Hz，回放以录包为准 |
| `/camera/camera/imu` | D435i 内置 IMU，加速度插值到陀螺仪的 200 Hz 采样时刻 |

### 配置

默认[相机链](src/drone_bringup/config/d435i-nominal-imucam.yaml)使用 D435i 标称外参和本机标定结果。[IMU 噪声](src/drone_bringup/config/d435i-imu.yaml)来自另一台 D435i。更换设备或改用 PX4 IMU 时，用 `config_path:=/绝对路径/estimator_config.yaml` 指定与相机链、IMU 和话题匹配的 [VIO 配置](src/drone_bringup/config/estimator_config.yaml)。

## PX4 飞控 IMU

[vio_px4.launch.py](src/drone_bringup/launch/vio_px4.launch.py) 默认启动串口 MicroXRCEAgent、`px4_bridge`、848 × 480 @ 30 Hz 红外双目，收到首条 `/spr/imu` 后启动 OpenVINS。相机内置 IMU 关闭。**2026-12-14 试跑配置在台架上出现过明显位置发散，仅用于调试。**

```bash
ros2 launch drone_bringup vio_px4.launch.py rviz:=true
```

已有 Agent 时加 `start_agent:=false`。回放双目与 `/spr/imu` 时加 `start_camera:=false start_px4_bridge:=false`，同时跳过 Agent。详见[串口、桥接与 Kalibr 采集](src/px4_bridge/README.md)和[时间诊断](docs/interfaces.md#飞控-imu-时间与诊断)。

## 定位、感知与规划接口

`drone_localization`、`drone_perception` 和 `drone_planning` 目前只有 C++17 接口骨架，尚无可运行节点。上面的试跑不会发布 `/spr/vio/odometry`、`/spr/vio/status` 或局部轨迹。输入输出和接入进度见[接口草案](docs/interfaces.md#公共定位接口草案)。

在已加载 ROS 2 环境的仓库根目录执行以下命令，可连同依赖的 `drone_interfaces` 和 `drone_perception` 一起构建，并查看生成的消息定义。

```bash
bash build_workspace.sh --packages-up-to drone_localization drone_planning
source install/setup.bash
ros2 interface show drone_interfaces/msg/EstimatorStatus
ros2 interface show drone_interfaces/msg/LocalTrajectory
```

## 离线标定

构建 `calibration` 并加载工作区后，用 `ros2 run calibration calibrate --help` 查看双目标定参数。联合标定和独立验证的入口分别为 `joinit_calibrate` 和 `validate_joint`，均支持 `--help`。
