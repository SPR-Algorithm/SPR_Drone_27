# SPR_Drone_27

面向 RoboMaster 无人机的 ROS 2 视觉惯性定位项目。A0 的目标是使用双目红外图像、PX4 飞控 IMU 和 OpenVINS 为其他模块提供位姿与定位状态。当前试跑入口使用 D435i 自带的双目和 IMU。项目范围和模块职责见[需求与架构](Project.md)，接线与实现状态见[跨模块接口](docs/interfaces.md)，协作规则见 [AGENTS.md](AGENTS.md)。

## 首次构建

开发机使用 Ubuntu 24.04、ROS 2 Jazzy 和系统 Python 3，需要 colcon、vcstool、rosdep、与相机驱动兼容的 librealsense2 SDK，以及离线标定所需的 OpenCV、Eigen 和 Ceres。开发机和目标机使用各自发行版的构建目录。外部 ROS 包版本由[依赖清单](dependencies.repos)固定，OpenVINS 版本由 Git 子模块固定。

在仓库根目录构建 VIO 所需的包。构建脚本为锁定的 OpenVINS 版本提供 Jazzy 所需的头文件兼容设置，并统一 OpenVINS 各库使用的 Eigen 头文件。

```bash
source /opt/ros/jazzy/setup.bash
git submodule update --init --recursive
vcs import . < dependencies.repos
rosdep install --from-paths src --ignore-src -r -y
bash build_workspace.sh --packages-up-to drone_bringup
source install/setup.bash
```

## D435i 双目 VIO

连接标定时的 D435i 后，启动驱动和 OpenVINS。在另一个已加载工作区的终端订阅里程计。建议对准有纹理的场景，先静止数秒，再开始移动。估计器也启用了 OpenVINS 的运动初始化，适用于已经在运动的回放片段。

```bash
ros2 launch drone_bringup vio.launch.py
```

```bash
ros2 topic echo /ov_msckf/odomimu --once
```

需要可视化时，在 launch 命令末尾加 `rviz:=true`。RViz2 以 `global` 为固定坐标系，显示 IMU 轨迹、当前姿态、MSCKF 特征点和双目特征跟踪图。左右原始红外图可在 Displays 面板中分别勾选。

使用已启动的驱动或 ROS 2 bag 时，执行 `ros2 launch drone_bringup vio.launch.py start_camera:=false`。回放时在另一终端执行 `ros2 bag play <bag目录>`。bag 应包含以下三个原始采样话题。

| 输入 | 模式 |
|---|---|
| `/camera/camera/infra1/image_rect_raw`、`/camera/camera/infra2/image_rect_raw` | D435i 矫正红外双目，848 × 480，30 Hz，mono8 |
| `/camera/camera/imu` | D435i 内置 IMU，将加速度插值到陀螺仪的 200 Hz 采样时间 |

相机链来自 `motion03`，记录了双目内参、相机相对内置 IMU 的外参以及时间偏移。OpenVINS 对双目共用 cam0 的时间偏移（约 1.46 ms），文件中 cam1 的独立估计为 2.80 ms。IMU 噪声沿用此次 Kalibr 求解采用的另一台 D435i 的示例值。更换设备或使用 PX4 IMU 时，需通过 `config_path:=/绝对路径/estimator_config.yaml` 指定与该组合匹配的相机链、IMU 参数和话题。[VIO 配置](src/drone_bringup/config/estimator_config.yaml)

在 Jazzy 上回放标定用的 `motion03` 前 28 秒，OpenVINS 完成初始化并发布里程计，但约 25 秒内估计位置偏移超过 500 m。当前配置仅用于验证数据接入，轨迹已出现明显发散，尚待独立数据和实机验证。

## 离线标定

构建 `calibration` 包后，可以用 `ros2 run calibration calibrate --help`、`ros2 run calibration joinit_calibrate --help` 和 `ros2 run calibration validate_joint --help` 查看双目标定、联合标定和独立评估的输入要求。
