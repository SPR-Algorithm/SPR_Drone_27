# A0 跨模块接口

下表给出当前 DDS rig 的连接关系。OpenVINS 上游已有 ROS 2 订阅和估计输出，项目的整机 VIO 启动组合及公共定位发布方仍待接入。[模块职责与 A0 范围](../Project.md)

| 接口或产物 | 生产者 → 消费者 | 对外约定与现状 |
|---|---|---|
| 左、右 IR 图像 · `sensor_msgs/Image` | RealSense 驱动 → 采集、录包、离线标定，以及待接入的 OpenVINS | 矫正图像，各眼使用自己的 optical frame（x 右、y 下、z 前）。帧时间域为 `HARDWARE_CLOCK` 时，驱动用主机 ROS 时间建立基准，检测到硬件时间回退时重新建立。其他时间域直接将帧时间换算为纳秒写入时间戳。 |
| 左、右相机信息 · `sensor_msgs/CameraInfo` | RealSense 驱动 → 采集、录包 | 与各眼图像模式、分辨率、投影模型配套。驱动的右目投影可引用左光学系。现有采集器要求同侧图像与 CameraInfo 同名 frame，遇到这种组合会拒存。 |
| `/fmu/out/sensor_combined`、`/fmu/out/timesync_status` | PX4 经 DDS Agent → `px4_bridge`、录包及可选的原始 bag 读取路径 | `px4_msgs/SensorCombined` 提供飞控 FRD 角速度与比力，`px4_msgs/TimesyncStatus` 提供 DDS 对时观测。 |
| `/spr/imu` · `sensor_msgs/Imu` | `px4_bridge` → 录包、离线联合标定，以及待接入的 OpenVINS | `imu_link` 为 FLU（x 前、y 左、z 上）。角速度 rad/s、比力 m/s²，姿态不可用。`header.stamp` 为陀螺积分中点的主机 ROS 时间。回放直接使用该时间戳。 |
| `/spr/diagnostics` · `diagnostic_msgs/DiagnosticArray` | `px4_bridge` → 预检、运行记录及离线标定读取器 | 预检与录包使用这个固定名称。诊断表示 IMU 同步和有效输出的健康情况。时钟跳变、同步失效或输出中断会结束连续段。 |
| 相机链文件 · `openvins_imucam.yaml` | `calibration` → OpenVINS 配置 | 候选相机模型、安装外参及残余时差，适用于采集时的设备和图像模式。换算遵循 `T_A_B` 将 B 中的点变换到 A，平移单位 m。估计器需另配 IMU 噪声。 |
| 上游里程计 · `nav_msgs/Odometry` | OpenVINS `odomimu` → 待接入的项目定位发布方 | 上游使用 `global` 和 `imu`。项目公共位姿的参考点、父子坐标系与动态 TF 发布职责待定。 |
| 拟用 `/spr/vio/odometry`、`/spr/vio/status` | 项目定位发布方 → 其他 ROS 2 模块 | A0 规划接口，分别使用 `nav_msgs/Odometry` 和项目最小定位状态。[EstimatorStatus.msg](../src/drone_interfaces/msg/EstimatorStatus.msg) 已有草案，项目发布节点尚未实现。 |

当前采集入口校验 [rig](../src/drone_bringup/config/rig/d435i.yaml) 中四个相机话题的固定名称。录制 IMU 时，`spr record` 先载入安装包中的[桥接参数](../src/px4_bridge/config/px4.yaml)，再载入本次会话的 `bridge_params.yaml`。后者采用 rig 的 IMU 话题、frame、最低频率和最大间隔，并固定输入时间域与采样时间策略。

相机图像使用 reliable QoS，桥接 IMU 和诊断使用 best effort、volatile。采样时间的转换见[桥接转换接口](../src/px4_bridge/src/conversion.hpp)，时差符号和外参方向随[标定结果](../src/calibration/include/joint_io.hpp)导出。

`drone_bringup` 持有设备生命周期，标定程序只订阅或读文件。飞行、任务和轨迹[消息](../src/drone_interfaces/msg)为后续阶段草案。
