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

2. 在已加载工作区的终端启动桥接。下例用于台架录制。正式 VIO 去掉最后的 `-p sync_policy:=calibration`，使用[配置文件](config/px4.yaml)默认的 `strict`。切换模式须重启节点，同一输出话题只能运行一个桥接实例。

```bash
ros2 run px4_bridge px4_bridge --ros-args \
  --params-file "$(ros2 pkg prefix --share px4_bridge)/config/px4.yaml" \
  -p sync_policy:=calibration
```

3. 在另一终端检查[接口和诊断](../../docs/interfaces.md#飞控-imu-时间与诊断)。等 `publish_allowed=True`、`rate_hz` 接近 `input_rate_hz` 且输出连续后录制。见到 `calibration_only` 时仍须评估时间漂移。

```bash
source /opt/ros/jazzy/setup.bash
source ~/RM/SPR_Drone_27/install/setup.bash
export ROS_DOMAIN_ID=0
ros2 topic echo /spr/diagnostics diagnostic_msgs/msg/DiagnosticArray --qos-reliability best_effort
```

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

在严格模式持续就绪、30 Hz 相机已单独运行且完成配置后，可在加载工作区的终端启动 OpenVINS。将路径换为实测配置，避免默认 launch 再启一个 60 Hz 相机。

```bash
ros2 launch drone_bringup vio.launch.py start_camera:=false \
  config_path:=/absolute/path/to/estimator_config.yaml
```
