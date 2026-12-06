# SPR_Drone_27

面向 RoboMaster 无人机的 ROS 2 视觉惯性定位项目。A0 的目标是使用双目红外图像、PX4 飞控 IMU 和 OpenVINS 为其他模块提供位姿与定位状态。当前可独立使用设备采集、录制和离线标定入口。项目范围和模块职责见[需求与架构](Project.md)，接线与实现状态见[跨模块接口](docs/interfaces.md)，协作规则见 [AGENTS.md](AGENTS.md)。

## 首次构建

开发机使用 Ubuntu 24.04、ROS 2 Jazzy 和系统 Python 3，需要 colcon、vcstool、rosdep、与相机驱动兼容的 librealsense2 SDK，以及离线标定所需的 OpenCV、Eigen 和 Ceres。开发机和目标机使用各自发行版的构建目录。外部 ROS 包版本由[依赖清单](dependencies.repos)固定，OpenVINS 版本由 Git 子模块固定。

在仓库根目录执行以下命令，构建设备入口和标定程序，并检查 rig 配置。

```bash
source /opt/ros/jazzy/setup.bash
git submodule update --init --recursive
vcs import . < dependencies.repos
rosdep install --from-paths src --ignore-src -r -y
bash build_workspace.sh --packages-up-to tools
source install/setup.bash
ros2 run tools spr check-rig
```

PX4 IMU 采集需要在 ROS 主机上运行 Micro XRCE-DDS Agent，独占串口，并使用与 `px4_msgs` 匹配且启用 DDS 对时的固件。设备标识、Agent 路径和采集频率要求见[设备 rig](src/drone_bringup/config/rig/d435i.yaml)。

**Jazzy 补丁与正式录制**　在 Jazzy 单独构建锁定版本的 `ov_msckf` 需要适配可视化头文件，可用 `git show d1f403e:docker/openvins/jazzy_compat.patch` 查阅补丁。若在采集工作区应用该补丁，OpenVINS 子模块会带有本地修改。正式 `spr record` 放行这类修改的条件之一是根仓库当前提交也包含原路径下的同一份补丁。该文件现仅存于历史提交，因此在这个工作区正式录制会在打开设备前退出。需要兼顾两项工作时，可在独立工作区构建 OpenVINS，在干净的采集工作区运行本页入口。

## 命令入口

| 用途 | 查看参数与输入要求 |
|---|---|
| 离线检查 rig，查看相机驱动与 SDK 的核对方法 | `ros2 run tools spr check-rig --help` |
| 启动相机与棋盘采集，保存 PNG 会话 | `ros2 launch drone_bringup calib_capture.launch.py --show-args` |
| 查看各录制模式的 bag 内容、可选 PNG 和设备前提 | `ros2 run tools spr record --help` |
| 从 PNG 会话求双目模型 | `ros2 run calibration calibrate --help` |
| 从运动 bag 求相机—IMU 外参和时差 | `ros2 run calibration joinit_calibrate --help` |
| 用独立 bag 评估候选标定 | `ros2 run calibration validate_joint --help` |
