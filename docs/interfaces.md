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

[LocalizationNode](../src/drone_localization/include/drone_localization/localization_node.hpp) 目前只声明了 `/ov_msckf/odomimu` 输入和以下两个输出。当前手动任务直接使用 EKF2 位姿，见[手动任务](#手动切入-offboard-执行任务)。下表中的相对话题名供感知和规划共用，启动时的重映射尚未实现。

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

## 四机独立运行约定

每机一块机载电脑，各自运行 VIO、建图、规划和控制。默认 `uav_id:=0` 保留单机接口，编号 1–4 对应命名空间 `/uav1` 至 `/uav4`、同号 PX4 系统 ID 和组件 1。编号模式要求飞控 DDS 已经使用相应命名空间，不改飞控参数，不回退到全局飞控话题。身份不符时控制和视觉写入锁止。编号机在同一 ROS 域内必须各用唯一机号。

以 2 号机为例，飞控话题为 `/uav2/fmu/...`，目标为 `/uav2/goal_pose` 或 `/uav2/spr/goal`，规划与位置话题为 `/uav2/spr/...`。坐标和轨迹使用 `uav2/odom`（本机 ENU，m）。TF 通过 `/uav2/tf`、`/uav2/tf_static` 传输，机体和相机子帧在独立 TF 树中沿用原名。各机 odom 原点及航向未经公共标定，禁止直接拼接。本阶段不共享任务、地图或避碰轨迹。

## 手动切入 Offboard 执行任务

[offboard.launch.py](../src/drone_bringup/launch/offboard.launch.py) 的启动参数 `task` 选择一个任务，默认 `hover`。任务必须在启动时选定，飞行中不热切换。`mission` 使用在线规划和轨迹跟踪，切入 Offboard 时先悬停，之后只执行新选定的单个目标。每次只允许一个控制源写入 PX4 的心跳和设定点。不要同时运行 PX4 内置航线或其他 Offboard 控制器。

该入口只连接已运行的 PX4 DDS 和 OpenVINS，沿用显式设置的非零 ROS 域，避开保留域 93。订阅 `/fmu/out/*` 和 `/ov_msckf/{poseimu,points_msckf,points_slam}`，使用主机 ROS 时间。不发送解锁、起飞或模式切换命令。定位和机体坐标转换仍需台架验证，不能据此认定实机可飞。

- 已升空、处于 Position 或 Hold 且定位有效时，以 20 Hz 预发 `/fmu/in/offboard_control_mode`，连续 1.5 s 后进入 READY。此时不发位置设定点。
- 仅在 READY 后收到 PX4 `VehicleStatus.nav_state` 确认进入 Offboard 才执行。若启动时已在 Offboard，必须先退出再重新就绪。悬停在接管时锁点，见[视觉转换与悬停](#视觉转换与悬停)。
- 切出 Offboard 或接管后定位失效，停止心跳和设定点，锁止至节点重启。停发不等于降落，飞控的后续处置取决于其失联配置。

### 手动 mission 的输入约定

- `task:=mission` 要求 PX4 已在融合视觉位置、高度、光流和测距，OpenVINS 使用同一机体的飞控 IMU（FLU）。`task:=hover` 默认使用下文的相对水平位移控制，可选 `fused:=true` 使用同样的融合悬停。控制入口不修改飞控参数，不主动解锁、切模式或向实机注入视觉。
- 飞控 DDS、OpenVINS、深度、目标和轨迹均在同一主机 ROS 时间轴。实机直接使用 DDS 映射后的采样时间。建图 TF 为 `odom → base_link → 深度光学系`。必须由实测安装外参接通机体到相机 TF，不能套用其他平台的安装尺寸。默认不预填实机净空，未知区域不能执行轨迹。
- 手动任务使用 `/spr/{pose,goal,track_goal,trajectory,planner_status,preview,occupied,blocked}`，RViz 平面点为 `/goal_pose`。轨迹检查与中断处理见[单目标轨迹跟踪](#单目标轨迹跟踪)。

### 机载配置与验证边界

**实机未经飞行验证。** 使用与固件匹配的 px4_msgs，先核对采样时钟、相机外参、深度单位和 EKF2 的实际融合状态。当前 D435i 离线标定文件记录了相机与 IMU 的时差漂移，换安装后须重新验证。没有完成这些检查时不要接管。仅适用于平地，机体与飞控 IMU 参考点和方向需一致。

- `vio_px4.launch.py` 的 `depth:=true` 打开 D435i 848×480、30 Hz 深度流。手动 mission 订阅 `/camera/camera/depth/{image_rect_raw,camera_info}`。启动控制任务前需已有相机、飞控 IMU、DDS Agent 和 OpenVINS，不要重复启动驱动。
- 只有显式给 `vio_px4.launch.py` 指定 `publish_vision:=true` 才启动独立的 [vision_input](../src/drone_control/src/vision_input.cpp)。**它会向真实飞控写入外部视觉测量**，不得用于回放或与其他外部视觉源共用。需先观察到未解锁状态。对时诊断正常、航向有效且视觉连续时才发布 `/fmu/in/vehicle_visual_odometry`。采样和发布时间使用主机微秒。IMU 同步段变化、视觉突跳、超时或其他视觉写入者会锁止输入。退出 Offboard 不会停掉这个独立进程。启动这一输入不代表飞控已配置或接受融合。
- `offboard.launch.py task:=mission` 可通过 `mapping_params` 指定 ROS 参数 YAML。节点 `ekf_pose` 的 `camera_mount` 为实测 T_base_link_camera_link，顺序 [x, y, z, qx, qy, qz, qw]，平移单位 m、四元数为单位 Hamilton 四元数。留空时必须由外部提供 TF。RealSense 驱动发布相机到深度光学系的变换。已有安装 TF 时不要重复发布。
- 同一 YAML 中 `depth_cloud_node.metres_per_unit` 表示 16UC1 每单位米数，`/spr/occupancy_node.initial_free_box_m` 仅允许使用已测量净空，坐标及顺序见下文建图约定。缺少有效 TF 或地图、起点未知时不会执行轨迹。禁止把机库旁能量机关的运动范围标为空闲。
- `rviz:=true` 在运行任务的机器上打开选点界面。远程目标和轨迹必须使用同一时钟，过期或早于 HOLD 的选点会被忽略。失去规划检查时停止推进轨迹，定位仍有效时重新悬停。视觉、测距或飞控状态失效按上文锁止。

### 视觉转换与悬停

[控制包](../src/drone_control/CMakeLists.txt) 的 `offboard` 和 `vision_input` 使用当前工作区的 px4_msgs。融合模式要求 2.5 s 内有 DDS 对时更新，本地位置采样与主机 ROS 时间相差小于 100 ms。接收超时使用主机单调时钟。

OpenVINS 全局系和机体系同时绕 X 轴翻转 180°，得到固定任意航向的局部 FRD 和机体 FRD。位置为 (x + Δx, −y + Δy, −z) m，水平平移量由首次有效观测和当时的本地位置、航向确定，之后保持不变。四元数为 (w, x, −y, −z)，位置和姿态方差取原协方差对角线（m²、rad²）。速度和角速度未知，填 NaN。采样时间直接取 OpenVINS 位姿时间戳。每次运行只接受一段连续视觉轨迹，重置计数为 0，时间回退或轨迹突跳时停发。

悬停锁定接管时的 PX4 本地 NED 高度坐标 `z`（m，向下为正）和航向（rad）。默认手动悬停只在水平方向等权组合对齐后的 VIO 与 PX4 位移。融合模式还要求 `cs_ev_pos` 和 `cs_ev_hgt`，直接保持本地三维位置或跟随轨迹给出的 XYZ。两种模式都要求本地位置和按接管点对齐的 VIO 位置分别距目标不超过 0.5 m。

`dist_bottom` 必须有效、为正且有测距来源。对地距离变化或仅对地距离估计重置不改变目标，也不单独触发 STOP。光流或测距辅助失效、本地 XY、Z 或航向重置、位置超差仍停止接管。定高依赖 EKF2 本地 Z 稳定，控制器不根据下视距离自动避障。

## 深度点云与在线建图

`depth_cloud_node` 精确配对同一采样时刻的深度图与 CameraInfo，要求同光学系、同分辨率、已矫正的单相机针孔模型。光轴深度 32FC1 使用米，16UC1 按[配置](../src/drone_perception/config/perception.yaml)换算。输出 `/spr/perception/points` 保留像素布局、时间戳和光学坐标系，XYZ 单位为米，X 向右、Y 向下、Z 向前。无效点为 NaN，不参与清空。

`ekf_pose` 将 PX4 的 NED/FRD 位姿转换为 `odom`（东、北、上）到 `base_link`（前、左、上）的 TF 和 `/spr/pose`，沿用 DDS 映射后的采样时间。定位重置或主机时钟大幅回退时需重启并清空地图。`occupancy_node` 仅使用点云采样时刻的 TF，缺失时丢弃超时帧。建图参数 `initial_free_box_m` 默认为空。非空时按本机 odom 的 [xmin, ymin, zmin, xmax, ymax, zmax] 指定已测净空（m），边界须对齐体素，仅在初始化时写一次。

| 话题 | 规约 |
|---|---|
| `/spr/map/octomap` | octomap_msgs/Octomap，二进制三维占据树，保留已知空闲与占据，未观测分支未知。 |
| `/spr/map/observations` | sensor_msgs/PointCloud2，最近一次参与融合的单帧采样命中点，固定系 XYZ（m），时间戳为深度采样时刻。仅供显示，best effort、volatile、深度 1。 |
| `/spr/map/occupied` | visualization_msgs/Marker，CUBE_LIST，按高度着色的占据体素。 |
| `/spr/map/slice` | nav_msgs/OccupancyGrid，指定高度所在的一层，-1 未知，0 已观测空闲，100 占据。XY 原点和尺寸随观测范围变化。 |

除单帧观测外，地图输出均为 reliable、transient local，使用最近融合帧时间。

## 单目标轨迹跟踪

`mission` 在 HOLD 后接收新选的 `/goal_pose`（XY，保持当前高度）或 `/spr/goal`（XYZ），类型为 geometry_msgs/PoseStamped。等待规划、移动和制动期间不排队。控制器将目标转发至 `/spr/track_goal`。规划器要求 0.10 m 分辨率的地图，起终点直线距离 0.2 至 8 m，高差不超过 5 m。未知和占据体素均阻塞，三个轴各向两侧扩展两格。

`ego_preview` 为每个请求发布一次完整的 `/spr/trajectory`（LocalTrajectory）。新地图触发剩余路径复查，并在 `/spr/planner_status`（PlannerStatus）刷新同编号的 READY 状态。位姿超过 0.25 s、地图超过 1.5 s 或路径阻塞时撤销轨迹。控制器检查编号、起始时间、有效期及起终点，按相对时间插值，将 odom 的 ENU 位置和速度（m、m/s）转换为 NED，保持悬停航向。

规划被拒时保持原悬停点，正常到达后保持目标点。跟踪中轨迹被撤销、复查超时、跟踪超差或末点未能停稳时，在控制有效的前提下锁定中断时的本机三维位置，制动悬停。按主机 ROS 时间计，速度连续 0.5 s 低于 0.12 m/s 后才接受新选点。不自动返航、重试或恢复原任务。

定位或对时失效、控制超时、估计重置、退出 Offboard 等仍触发 STOP，停止心跳和设定点，后续处置由 PX4 决定。
