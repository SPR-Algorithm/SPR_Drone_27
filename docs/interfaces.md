# A0 跨模块接口

D435i 试跑使用机内 IMU。PX4 桥接作为独立模块保留，飞控 IMU 与双目的整机 VIO 仍待接入。[模块职责与 A0 范围](../Project.md)

| 接口或产物 | 生产者 → 消费者 | 对外约定与现状 |
|---|---|---|
| 左、右 IR 图像 · `sensor_msgs/Image` | RealSense 驱动 → OpenVINS、录包和离线标定 | 矫正图像，各眼使用自己的 optical frame（x 右、y 下、z 前）。帧时间域为 `HARDWARE_CLOCK` 时，驱动用主机 ROS 时间建立基准，检测到硬件时间回退时重新建立。其他时间域直接将帧时间换算为纳秒写入时间戳。 |
| 左、右相机信息 · `sensor_msgs/CameraInfo` | RealSense 驱动 → 采集、录包 | 与各眼图像模式、分辨率、投影模型配套。驱动的右目投影可引用左光学系。现有采集器要求同侧图像与 CameraInfo 同名 frame，遇到这种组合会拒存。 |
| `/camera/camera/imu` · `sensor_msgs/Imu` | RealSense 驱动 → OpenVINS | D435i 联合 IMU，角速度 rad/s、比力 m/s²，加速度线性插值到陀螺仪采样时刻。与相机链使用同一 IMU 参考系。 |
| `/fmu/out/sensor_combined`、`/fmu/out/timesync_status` | PX4 经 DDS Agent → `px4_bridge`、录包及可选的原始 bag 读取路径 | `px4_msgs/SensorCombined` 提供飞控 FRD 角速度与比力，`px4_msgs/TimesyncStatus` 提供 DDS 对时观测。 |
| `/spr/imu` · `sensor_msgs/Imu` | `px4_bridge` → 录包、离线联合标定，以及待接入的 OpenVINS | `imu_link` 为 FLU（x 前、y 左、z 上）。角速度 rad/s、比力 m/s²，姿态不可用。`header.stamp` 为陀螺积分中点的主机 ROS 时间。回放直接使用该时间戳。 |
| `/spr/diagnostics` · `diagnostic_msgs/DiagnosticArray` | `px4_bridge` → 离线标定读取器 | 诊断表示 IMU 同步和有效输出的健康情况。时钟跳变、同步失效或输出中断会结束连续段。 |
| 相机链文件 · `openvins_imucam.yaml` | `calibration` → OpenVINS 配置 | 候选相机模型、安装外参及残余时差，适用于采集时的设备和图像模式。换算遵循 `T_A_B` 将 B 中的点变换到 A，平移单位 m。估计器需另配 IMU 噪声。 |
| 上游里程计 · `nav_msgs/Odometry` | OpenVINS `/ov_msckf/odomimu` → `drone_localization`（待接入） | 上游位姿为 `global` 下的 `imu`，速度在 `imu` 系表达。 |
| `/spr/vio/odometry` · `nav_msgs/Odometry` | `drone_localization` → 感知、规划（草案） | 保留 IMU 采样时刻。位姿为局部 `odom` 下的 `base_link` 原点位置（m）与朝向。线速度（m/s）、角速度（rad/s）在 `base_link` 的 FLU 系表达。安装外参、协方差转换和动态 TF 待实现。 |
| `/spr/vio/status` · [EstimatorStatus](../src/drone_interfaces/msg/EstimatorStatus.msg) | `drone_localization` → 感知、规划（草案） | 状态时间使用 ROS 时钟。定位可用性、重置计数及异常判据待实现。 |

相机图像使用 reliable QoS，桥接 IMU 和诊断使用 best effort、volatile。采样时间的转换见[桥接转换接口](../src/px4_bridge/src/conversion.hpp)，时差符号和外参方向随[标定结果](../src/calibration/include/joint_io.hpp)导出。

试跑的输入话题和启动命令见 [README](../README.md#d435i-双目-vio)。标定程序只订阅或读文件。飞行、任务和轨迹[消息](../src/drone_interfaces/msg)为后续阶段草案。

## 感知与规划接口草案

三个新包仅编译 C++ 声明，尚未注册可运行节点或接入现有 launch。感知和规划的相对话题 `odometry`、`estimator_status` 拟分别映射到上述两个定位输出。

| 接口 | 生产者 → 消费者 | 约定 |
|---|---|---|
| `depth/image`、`depth/camera_info` | 深度源 → `drone_perception` | `sensor_msgs/Image` 与配套 `sensor_msgs/CameraInfo`，使用深度光学系和采样时刻。 |
| [MapSnapshot](../src/drone_perception/include/drone_perception/map_snapshot.hpp) | `drone_perception` → `drone_planning` | 同进程只读地图，记录 `odom` 坐标系、最新深度采样时刻与定位重置计数。 |
| `goal` | 目标发布方 → `drone_planning` | `geometry_msgs/PoseStamped`，目标位姿在 `odom` 中表达，位置单位 m。 |
| `local_trajectory`、`planner_status` | `drone_planning` → 下游订阅方 | [LocalTrajectory](../src/drone_interfaces/msg/LocalTrajectory.msg) 使用 `odom` 和 ROS 起始时间，各点用相对时间。[PlannerStatus](../src/drone_interfaces/msg/PlannerStatus.msg) 描述规划状态。原有 `world` 单点参考草案保持不变。 |
