# PX4 飞控 IMU 台架采集

适用于 PX4 v1.16.0、同版本 px4_msgs 和 ROS 2 Jazzy。飞控需已启用 `UXRCE_DDS_SYNCT`，Agent 与 ROS 使用同一主机时钟，`TimesyncStatus.source_protocol` 为 DDS。节点只订阅飞控输出，不接受模拟时间。回放直接读取已录制的 `/spr/imu`。

## 启动

每个终端使用同一 ROS 域。首次构建时在项目根目录执行以下命令。已构建并加载 px4_msgs 时可改用 `--packages-select px4_bridge`。

```bash
cd ~/RM/SPR_Drone_27
source /opt/ros/jazzy/setup.bash
colcon build --packages-up-to px4_bridge --symlink-install
source install/setup.bash
export ROS_DOMAIN_ID=0
```

1. 若尚无 Agent 且串口空闲，在独立终端启动本机 TELEM2 链路。

```bash
MicroXRCEAgent serial --dev /dev/serial/by-id/usb-1a86_USB_Serial-if00-port0 -b 921600
```

2. 在已加载工作区的终端启动桥接。Kalibr 采集与 OpenVINS 使用同一份[配置](config/px4.yaml)和同一个桥接实例。旧启动命令请移除 `sync_policy` 参数。

```bash
ros2 run px4_bridge px4_bridge --ros-args \
  --params-file "$(ros2 pkg prefix --share px4_bridge)/config/px4.yaml"
```

3. 在另一终端检查[接口和诊断](../../docs/interfaces.md#飞控-imu-时间与诊断)。等 `publish_allowed=True`、`rate_hz` 接近 `input_rate_hz` 且输出连续后录制。录制期间检查 `segment_id` 是否稳定、丢弃计数是否增加，以及偏移残差和样本提前量是否持续变化。

```bash
source /opt/ros/jazzy/setup.bash
source ~/RM/SPR_Drone_27/install/setup.bash
export ROS_DOMAIN_ID=0
ros2 topic echo /spr/diagnostics diagnostic_msgs/msg/DiagnosticArray --qos-reliability best_effort
```

## 如何判断时间质量

2026-12-14 在 MicoAir H743 V2、TELEM2 921600 和 D435i 双目同时运行的台架上，约 77 s 内输入与输出均为 196.50 Hz，低于 198 Hz 的频率告警线。共同区间内 15,125 个陀螺中点全部匹配，最大间隔 15.046 ms。比较输入与输出可区分上游采样间隔变化和桥接丢弃。

该段 116 次 DDS 对时的最小 RTT 为 3.628 ms，单是半 RTT 就超过旧的 1 ms 预算。桥接只报告这个估算量。配置中的 `sync_max_offset_step_us` 单独保护时间映射的突变，比较相邻两次**估计偏移**，本段最大变化 354 µs。保留的 1,000 µs 跳变保护独立于链路 RTT。

该段的偏移观测残差中位数为 37.57 ms，独立订阅端看到 IMU 时间戳领先接收时间的中位数为 27.45 ms。两者都无法直接给出相机与 IMU 的时差。即使输出连续，出现这类告警也要检查不同运动段估计的时差能否复现，避免用单个常量掩盖漂移。

## D435i 与 Kalibr

使用外部 d435i-kalibr 工具，保持双目 848 × 480、30 Hz 和对应的双目标定结果。相机和飞控刚性连接，固定棋盘格，先静置检查比力模长，再让整套设备绕三轴转动并做平移。录制过程中保持两目清晰可见标定板。分别在独立终端启动相机和录制。

```bash
cd ~/RM/tools/d435i-kalibr
./calib doctor
./calib camera
```

```bash
cd ~/RM/tools/d435i-kalibr
./calib record imu data/px4-motion01 --imu-topic /spr/imu
# Ctrl+C 正常结束录制后
./calib check imu data/px4-motion01 --imu-topic /spr/imu
./calib convert data/px4-motion01 data/px4-motion01.bag
./calib check imu data/px4-motion01.bag --imu-topic /spr/imu
cp -n config/px4-imu.yaml data/px4-imu.yaml
```

在 data/px4-imu.yaml 中保留 `rostopic: /spr/imu`，填入飞控 IMU 的实测频率、加速度计和陀螺仪各自的噪声密度与偏置随机游走。不要套用 D435i 内置 IMU 的参数。确认相机链与本次设备及图像模式匹配后求解。

```bash
./calib imu data/px4-motion01.bag data/stereo01-result/data-camchain.yaml \
  data/px4-imu.yaml data/px4-motion01-result
```

检查 Kalibr 残差和独立运动段的时差一致性。常量时间偏移无法修复时变漂移。后续 OpenVINS 需使用匹配的相机链、飞控噪声及 `imu0.rostopic: /spr/imu`，保持 `T_cam_imu` 从 FLU 的 imu_link 到相机、`t_imu = t_cam + timeshift_cam_imu`（秒）。默认 D435i 试跑配置仍使用内置 IMU。

## OpenVINS 台架试跑

在已加载工作区、安装了 `MicroXRCEAgent` 且 TELEM2 串口空闲时，用以下命令一次启动 Agent、桥接、30 Hz 双目和 OpenVINS。默认设备与波特率同上，可用 `serial_port` 和 `baud_rate` 指定。默认加载[飞控 IMU 试跑配置](../drone_bringup/config/vio-d435i-px4-2026-12-14.yaml)，支持 `config_path` 覆盖。

```bash
ros2 launch drone_bringup vio_px4.launch.py
```

已有 Agent 时加 `start_agent:=false`，已有桥接时加 `start_px4_bridge:=false` 跳过桥接和 Agent。已有匹配的双目驱动时加 `start_camera:=false`。不要在同一 ROS 域内重复启动同一数据源。

实时启动时，桥接收到有效 DDS 对时并发布首条 IMU 后才启动估计器。等待时检查 `/spr/diagnostics`。试跑配置保留固定时差与暂用噪声参数，台架上曾出现位置发散。时间漂移、外参及估计精度仍需独立验证，当前输出不适合飞控融合或控制。
