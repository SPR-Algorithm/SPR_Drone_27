# D435i 双目与飞控 IMU 原生联合标定

当前实现使用 C++17、OpenCV、Ceres 和 rosbag2，直接读取 ROS 2 bag，不再调用 Python 包装器或 Kalibr 容器。相机与飞控 IMU 刚性连接，整个组件可做六自由度运动；每个录包内部棋盘必须静止。硬件由 `drone_bringup` 启动，标定程序只订阅或离线读取。

## 构建与消息接口

```bash
source /opt/ros/jazzy/setup.bash
bash build_workspace.sh --packages-up-to calibration
source install/setup.bash
ros2 run calibration joinit_calibrate --help
ros2 run calibration validate_joint --help
```

构建依赖包括 `libceres-dev`、Eigen、OpenCV、yaml-cpp、ROS 2 rosbag2 与本仓库的 `px4_msgs` / `px4_bridge`。本机验证环境为 Jazzy；未验证其他 ROS 发行版。

默认输入 `/spr/imu`（`sensor_msgs/msg/Imu`）：角速度 rad/s、比力 m/s²，FLU `imu_link`。不使用 orientation，不再次转换轴向或映射主机时间。也可显式选择 `--raw-px4`，读取 `/fmu/out/sensor_combined`（`px4_msgs/msg/SensorCombined`）及 `/fmu/out/timesync_status`（`TimesyncStatus`），复用 bridge 的同步检查、积分中点和 FRD→FLU 转换；两个来源不会合并。原始路径会重新等待 20 条健康同步状态，短包可能因预热数据不足被拒绝。

当前锁定的 `SensorCombined` 没有 orientation 或 timestamp_sample。其 timestamp 对应陀螺仪积分区间末端，程序结合 `gyro_integral_dt`、`accelerometer_timestamp_relative`、`accelerometer_integral_dt` 处理两路实际采样时刻，并把加速度计数据插值到陀螺仪中点。DDS 已完成主机时间映射；时间偏移只表示此后的残余相机—IMU 偏移。

左右图像默认 `/camera/infra1/image_rect_raw`、`/camera/infra2/image_rect_raw`，实际话题、尺寸、optical frame 和模型以 `camchain.yaml` 为准。棋盘默认 8×11 内角点，实测格长 0.025 m；格长错误会影响平移尺度。rectified 图像拟合的是该图像流的模型，不能直接用于 raw 图像。

## 真实采集

先按 [设备入口](../src/drone_bringup/README.md) 核对 rig、序列号、分辨率、固定曝光/增益及同步状态。保留完整原始 bag 和采集 manifest。

```bash
# 双目内参：移动棋盘，改变位置、距离和倾角，覆盖视野。
ros2 run tools spr record --profile dds_runtime --mode stereo --duration 180 --show-ui

# 联合标定：棋盘固定，相机与飞控整体做多轴旋转和平移。
ros2 run tools spr record --profile dds_runtime --mode joint --duration 180 --show-ui

# 独立重新录制，作为外参与时差的一致性验证输入。
ros2 run tools spr record --profile dds_runtime --mode joint --duration 120 --show-ui
```

只移动棋盘不能用于相机—IMU 联合标定。单轴旋转、静止、近匀速运动或很小的角加速度会使部分参数难以观测。棋盘应持续完整可见，避免运动模糊和长时间丢失。不同录包可以重新摆放棋盘；每个包内部保持静止。验证不把复制、重新封装的训练数据视为独立实测。

读取时检查消息类型、frame、有限载荷、时间单调性、双目配对及 IMU/视觉间隔，不自动排序修复逆序或向数据之外外推。默认双目容差 1 ms、IMU 最大间隔 0.1 s、有效视觉最大间隔 0.25 s；`--max-pnp-rms 5` 是初始化观测读入门槛，不是标定验收标准。默认最多取 400 对视觉观测，最小采样间隔 0.05 s，其余 IMU 保留用于积分。

若 bag 含 `/spr/diagnostics`，程序检查选定视觉区间及整个残余时差搜索范围的 bridge 健康状态与连续分段；缺失诊断会在报告告警，不构成 DDS 来源的独立证明。原始 PX4 离线检查以录包接收时间代替无法恢复的单调时钟。接收时间预算只检查异常时间域和明显滞后，不证明真实同步精度。

## 求解与独立验证

把下列目录替换为实际采集路径，每次使用新的输出目录：

```bash
ros2 run calibration calibrate \
  --session runs/stereo_001/images/actual_capture \
  --output runs/stereo_001/intrinsics

ros2 run calibration joinit_calibrate \
  --bag runs/joint_001/bag \
  --camchain runs/stereo_001/intrinsics/camchain.yaml \
  --output runs/joint_001/solve

ros2 run calibration validate_joint \
  --candidate runs/joint_001/solve \
  --bag runs/heldout_001/bag \
  --output runs/heldout_001/validation
```

可选 `--raw-px4` 切换原始 DDS 消息；用 `--imu-topic` 指定选中来源的实际话题。时差默认搜索 ±0.05 s，可用 `--max-time-offset` 明确调整。

`rotaion._init.cpp` 先对视觉相对旋转与陀螺仪积分做旋转手眼初始化，搜索残余时差并估计陀螺仪零偏。`joint.cpp` 随后优化安装旋转、三维平移、残余时差、常值陀螺仪/加速度计零偏、重力及逐帧 IMU 姿态/位置/速度。双目角点重投影和比力积分共同约束自由运动；平移并未固定为零。内参与双目外参在该步骤固定。

输出 `report.yaml`、普通 `camchain.yaml`、OpenCV YAML 格式的 `openvins_imucam.yaml`。仅可用且局部可观、时差未触及搜索边界时输出 **CANDIDATE**。失败写报告或 `failure.yaml`，不作为可部署标定。OpenVINS radtan 使用四个畸变参数；本包相机求解固定 k3=0，外部模型若带非零 k3 会拒绝导出，不能静默截断。

变换采用 `T_A_B` 将 B 坐标映射到 A。`T_imu_cam` 为 camera optical→IMU FLU，`T_cam_imu` 方向相反；平移单位米。时间约定为 **`t_imu = t_cam + timeshift_cam_imu`**。完整 7×7 局部协方差包含旋转、平移、时差的交叉项，基于固定相机模型和数值残差尺度，不是实测噪声、系统误差或重复性。

`validate_joint` 拒绝同一路径和时间范围重叠的训练包，并核对相机模型；该检查不能识别所有改写时间戳或重新封装的数据，采集独立性仍需开发者确认。验证固定候选外参、时差和零偏，使用验证包 PnP 轨迹与差分速度，只重新估计该包棋盘坐标下的重力方向，以适应棋盘摆放和 180°点序等价性。

像素 RMS 检查视觉模型拟合；外参/时差的一致性看旋转、速度和位置的惯性区间闭合。区间旋转误差除以时长后的单位为 rad/s，速度误差除以时长为 m/s²，不能直接当作 IMU 噪声或 VIO 精度。差分速度对图像噪声敏感，且常值零偏模型不覆盖温漂。

未指定门槛时只输出 **EVALUATED**，不会宣称精度通过。开发者可按实际任务传入 `--max-reprojection-rms`（px）、`--max-gyro-rms`（rad/s）、`--max-accel-rms`（m/s²）、`--max-position-rms`（m），报告标为 `PASSED_EXPLICIT_LIMITS` 或 `FAILED`。这些结果仍不等于 OpenVINS 或飞行验收。

## OpenVINS 与验证边界

`openvins_imucam.yaml` 只提供候选相机模型和安装外参；还需配置估计器的 IMU 话题、残余时差及有来源的 IMU 噪声。当前原生入口不做 Allan 分析、噪声测量、自动回放或正式发布，不生成占位噪声参数和通过证据。现存历史容器与噪声归档不等于当前工具已验证。

当前只完成定向构建、接口/错误路径检查和确定性数学验证；真实图像标定、DDS 设备同步、温漂、重复性以及 OpenVINS 独立回放仍需实测。操作边界见 [模块说明](../src/calibration/README.md)、[时间约定](time.md) 和 [项目需求](../Project.md)。
