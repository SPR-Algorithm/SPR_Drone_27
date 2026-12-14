# 跨模块接口

OpenVINS 可使用 [D435i 内置 IMU](../README.md#d435i-双目-vio) 或 [PX4 飞控 IMU](../README.md#px4-飞控-imu) 试跑。两者使用不同的相机链和 IMU 配置，均输出所选 IMU 的位姿和速度。各模块所属阶段见[项目架构](../Project.md#模块职责与数据流)。

## 现有采集、标定与定位接口

| 接口或产物 | 生产者 → 消费者 | 对外约定与现状 |
|---|---|---|
| 左、右 IR 图像 · `sensor_msgs/Image` | RealSense 驱动 → OpenVINS、录包和离线标定 | 矫正图像，各眼使用自己的 optical frame（x 右、y 下、z 前）。帧时间域为 `HARDWARE_CLOCK` 时，驱动用主机 ROS 时间建立基准，检测到硬件时间回退时重新建立。其他时间域直接将帧时间换算为纳秒写入时间戳。 |
| 左、右相机信息 · `sensor_msgs/CameraInfo` | RealSense 驱动 → 采集、录包 | 与各眼图像模式、分辨率、投影模型配套。驱动的右目投影可引用左光学系。现有采集器要求同侧图像与 CameraInfo 同名 frame，遇到这种组合会拒存。 |
| `/camera/camera/imu` · `sensor_msgs/Imu` | RealSense 驱动 → OpenVINS | D435i 联合 IMU，角速度 rad/s、比力 m/s²，加速度线性插值到陀螺仪采样时刻。与相机链使用同一 IMU 参考系。 |
| `/fmu/out/sensor_combined`、`/fmu/out/timesync_status` | PX4 经 DDS Agent → `px4_bridge`、录包及可选的原始 bag 读取路径 | `px4_msgs/SensorCombined` 提供飞控 FRD 角速度与比力，`px4_msgs/TimesyncStatus` 提供 DDS 对时观测。 |
| `/spr/imu` · `sensor_msgs/Imu` | `px4_bridge` → OpenVINS、录包、离线联合标定 | `imu_link` 为 FLU（x 前、y 左、z 上）。角速度 rad/s、比力 m/s²，姿态不可用。`header.stamp` 为陀螺积分中点的主机 ROS 时间。回放直接使用该时间戳。 |
| `/spr/diagnostics` · `diagnostic_msgs/DiagnosticArray` | `px4_bridge` → 离线标定读取器 | 诊断表示 IMU 同步和有效输出的健康情况。时钟跳变、同步失效或输出中断会结束连续段。 |
| 相机链文件 · `openvins_imucam.yaml` | `calibration` → OpenVINS 配置 | 候选相机模型、安装外参及残余时差，适用于采集时的设备和图像模式。换算遵循 `T_A_B` 将 B 中的点变换到 A，平移单位 m。估计器需另配 IMU 噪声。 |
| `/ov_msckf/odomimu` · `nav_msgs/Odometry` | OpenVINS → 里程计订阅方 | 随 IMU 传播，时间戳取 IMU 采样时刻。位姿为 `global` 下的 `imu` 原点位置（m）和朝向。线速度（m/s）与角速度（rad/s）在 `imu` 系表达。 |
| `/ov_msckf/poseimu` · `geometry_msgs/PoseWithCovarianceStamped` | OpenVINS → 观测工具 | 相机帧对应的 IMU 位姿，帧时间已换算到 IMU 时间轴。时间戳推进可用于观察处理进度，无法单独证明视觉跟踪有效。 |

相机图像使用 reliable QoS，桥接 IMU 和诊断使用 best effort、volatile。采样时间的转换见[桥接转换接口](../src/px4_bridge/src/conversion.hpp)，时差符号和外参方向随[标定结果](../src/calibration/include/joint_io.hpp)导出。

### 飞控 IMU 时间与诊断

[只读桥接](../src/px4_bridge/README.md)使用 SensorDataQoS。PX4 已在 DDS 序列化时把 `timestamp` 映射到 Agent 主机时间。桥接以 ns 计算陀螺中点 `1000 × timestamp − 500 × gyro_integral_dt` 和加速度中点 `1000 × (timestamp + accelerometer_timestamp_relative) − 500 × accelerometer_integral_dt`，原字段单位均为 µs。比力只在有包围样本时插值，重合时直接取值。两种测量均从 FRD 变换为 FLU，保留 x、反转 y 和 z。姿态协方差首项为 −1，测量协方差未知时全零。

诊断项 `px4_bridge/imu` 约每秒更新，另报告状态变化。参数见 [px4.yaml](../src/px4_bridge/config/px4.yaml)。

- Kalibr 和 OpenVINS 共享同一条 IMU 流。默认检查两条连续的 DDS 状态，确认映射时间、Agent 应答时间和推算的飞控启动后时间均前进。每段至少要有一条 RTT < 10 ms 的观测。
- `publish_allowed=True` 表示时间域允许发布，实际输出看 `output_count` 和 `rate_hz`。兼容字段 `sync_ready=True` 表示允许发布且当前无时间告警。出现告警时 `sync_ready=False`，具体原因见 `sync_state`。这两个标志都不能证明相机与 IMU 的同步精度。
- `round_trip_time_us` 为对时往返耗时。PX4 v1.16 [对时滤波](https://github.com/PX4/PX4-Autopilot/blob/v1.16.0/src/lib/timesync/Timesync.hpp)跳过 RTT ≥ 10 ms 的观测。桥接记录 `high_rtt` 和 `high_rtt_count`，保留插值历史。默认连续 2.5 s 无 DDS 状态或超过 10 s 未见符合 RTT 条件的观测会停发。
- `estimated_offset_us` 为 PX4 减主机，`offset_step_us` 为段内相邻估计之差，`offset_residual_us` 为观测减估计。相邻估计跳变会影响整段时间映射。残差绝对值大于半 RTT 时提示检查时差。`sync_uncertainty_us = RTT / 2 + |offset_residual_us|` 仅用于诊断，不能量出实际同步误差。
- `sample_age_us` 是接收时的 ROS 时间减陀螺中点，包含时差、传输和排队。通过时间检查的负值计入 `future_sample_count`。允许的提前量同时受最近 DDS 状态的 `max(0, timestamp − remote_timestamp)` 加主机跳变余量以及绝对时域上限约束。桥接对高 RTT、样本提前或偏移残差异常报告 WARN，保持原始采样时间。
- 非 DDS、失联、时间倒退、飞控重启、偏移跳变、残差绝对值超过 100 ms、主机时钟跳变或 IMU 长中断均结束当前 `segment_id`，清空插值历史并重新预热。不要跨段标定。回看 `sync_state`、`event_type`、`last_rejection` 及分原因的 `dropped_*`。
- `input_rate_hz` 和 `rate_hz` 是单调时钟统计的输入与发布频率。累计 `received_count = output_count + dropped_count + pending_gyros`，包括预热和丢弃的未配对陀螺。上游缺帧不能从该等式推断。`max_stamp_gap_ns` 是进程内相邻输出采样时间的最大间隔，`timestamp_anomaly_count` 统计时间、积分时长和传感器时差异常导致的拒收。

## 公共定位接口草案

[LocalizationNode](../src/drone_localization/include/drone_localization/localization_node.hpp) 目前只声明了 `/ov_msckf/odomimu` 输入和以下两个输出。三个导航包均未注册可运行节点。下表中的相对话题名供感知和规划共用，启动时的重映射尚未实现。

| 拟发布话题 | 下游输入 | 类型和用途 |
|---|---|---|
| `/spr/vio/odometry` | `odometry` | `nav_msgs/Odometry`，保留原始 IMU 采样时刻。位姿描述 `odom` 下的 `base_link` 原点位置（m）和朝向，线速度（m/s）与角速度（rad/s）在 `base_link` 的 FLU 系表达。 |
| `/spr/vio/status` | `estimator_status` | [EstimatorStatus](../src/drone_interfaces/msg/EstimatorStatus.msg)，描述定位可用性与重置。状态时间使用 ROS 时钟，与里程计采样时间分别记录。 |

[OdometryAdapter](../src/drone_localization/include/drone_localization/odometry_adapter.hpp) 的转换方案待验证。拟以初始化时的机体参考点为 `odom` 原点，Z 轴向上，X 轴沿初始机头在水平面上的投影。需要根据所用 IMU 的安装外参转换位姿和速度，机体原点与 IMU 不重合时还需补偿旋转引起的线速度。协方差转换、动态 TF、失效判据与重置生效时刻待确定。

## 感知与规划接口草案

[感知模块](../src/drone_perception/include/drone_perception/perception_node.hpp)拟按深度图采样时刻查询机体位姿。[规划模块](../src/drone_planning/include/drone_planning/planning_node.hpp)拟将机体系线速度旋转到 `odom`，使轨迹的位置、速度和加速度使用同一坐标系。地图快照和轨迹中的定位重置编号用于区分重置前后的数据。

| 接口 | 生产者 → 消费者 | 约定 |
|---|---|---|
| `depth/image`、`depth/camera_info` | 深度源 → `drone_perception` | `sensor_msgs/Image` 与配套 `sensor_msgs/CameraInfo`，使用深度光学系和采样时刻。 |
| [MapSnapshot](../src/drone_perception/include/drone_perception/map_snapshot.hpp) | `drone_perception` → `drone_planning` | 由 `snapshot()` 和 `setMap()` 在同一进程内传递只读地图，时间戳取最近融合的深度采样时刻。 |
| `goal` | 目标发布方 → `drone_planning` | `geometry_msgs/PoseStamped`，目标位姿在 `odom` 中表达，位置单位 m。 |
| `local_trajectory` | `drone_planning` → 轨迹订阅方 | [LocalTrajectory](../src/drone_interfaces/msg/LocalTrajectory.msg) 使用 `odom` 和 ROS 起始时间，[TrajectoryPoint](../src/drone_interfaces/msg/TrajectoryPoint.msg) 使用相对时间。原有 [TrajectorySetpoint](../src/drone_interfaces/msg/TrajectorySetpoint.msg) 单点参考草案仍使用 `world`。 |
| `planner_status` | `drone_planning` → 状态订阅方 | [PlannerStatus](../src/drone_interfaces/msg/PlannerStatus.msg) 通过轨迹编号关联规划状态和失败原因。 |
