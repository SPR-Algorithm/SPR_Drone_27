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

连接 D435i 后，启动驱动和 OpenVINS。在另一个已加载工作区的终端订阅里程计。建议对准有纹理的场景，先静止数秒，再开始移动。估计器也启用了 OpenVINS 的运动初始化。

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
| `/camera/camera/infra1/image_rect_raw`、`/camera/camera/infra2/image_rect_raw` | D435i 矫正红外双目，848 × 480，mono8。`vio.launch.py` 默认请求 60 Hz，回放时帧率以录包为准。 |
| `/camera/camera/imu` | D435i 内置 IMU，将加速度插值到陀螺仪的 200 Hz 采样时间 |

默认试跑相机链使用 librealsense 的 D435i 机械标称外参。内置 IMU 光学系到左红外光学系的旋转为单位阵，平移为 `[5.52, -5.10, -11.74]` mm（x 右、y 下、z 前）。右目外参由该变换和本机的左目到右目变换复合得到。双目内参和畸变沿用本机 848 × 480 标定结果。[试跑相机链](src/drone_bringup/config/d435i-nominal-imucam.yaml) · [librealsense 标称值](https://github.com/realsenseai/librealsense/blob/v2.58.4/src/ds/ds-calib-parsers.cpp#L140-L146)

时间偏移沿用 `motion03` 的估计。OpenVINS 两眼共用 cam0 的 `t_imu = t_cam + 1.46 ms`，文件中 cam1 的独立估计为 2.80 ms。IMU 噪声沿用另一台 D435i 的公开测量值。更换设备或使用 PX4 IMU 时，通过 `config_path:=/绝对路径/estimator_config.yaml` 指定匹配的相机链、IMU 参数和话题。[VIO 配置](src/drone_bringup/config/estimator_config.yaml) · [原始 Kalibr 相机链](src/drone_bringup/config/data-camchain-imucam.yaml) · [IMU 噪声来源](https://github.com/ori-drs/allan_variance_ros/blob/master/README.md#kalibr)

在 Jazzy 上，可在 bag 的上级目录执行 `ros2 bag play motion03 --start-offset 16 --playback-duration 20` 复验短段。初始化后，在棋盘可见的共同时间段内，里程计换算到左目光心的首尾净位移为 12.8 cm，固定棋盘测得 13.1 cm。独立录包 `motion01` 第 10～30 秒的同类对照均约为 17.4 cm。从 `motion03` 第 0 秒快速运动时启动，前 28 秒回放中里程计仍漂移约 695 m。此配置用于离线和台架测试，实机精度待验证。

## 离线标定

构建 `calibration` 包后，可以用 `ros2 run calibration calibrate --help`、`ros2 run calibration joinit_calibrate --help` 和 `ros2 run calibration validate_joint --help` 查看双目标定、联合标定和独立评估的输入要求。
