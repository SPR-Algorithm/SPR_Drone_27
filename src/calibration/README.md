# calibration

本包提供双目棋盘采集、相机标定，以及刚性相机—PX4 IMU 联合标定。下面先完成 **启动 D435i → 保存双目图像 → 求解相机参数 → 检查结果**。这一流程只需要相机和棋盘，不需要启动飞控或 DDS Agent。

相机驱动由 `drone_bringup` 启动；`calibration/capture` 只订阅图像与 CameraInfo。联合标定另需相机和飞控刚性连接、同步的图像与 IMU 运动数据，见文末。

## 1. 构建并准备参数

在仓库根目录执行：

```bash
cd /home/firfly/RM/SPR_Drone_27
source /opt/ros/jazzy/setup.bash
bash build_workspace.sh --packages-up-to drone_bringup
source install/setup.bash
```

这会构建 bringup、calibration 及其依赖，包括仓库固定版本的官方 `realsense2_camera`。外部源码和 SDK 的准备方法见[环境说明](../../docs/environment.md#realsense-ros-2-驱动)。后续每个新终端都先切到仓库根目录并加载两个 `setup.bash`。

先检查 [D435i 配置](../drone_bringup/config/rig/d435i.yaml)：

| 配置项 | 当前值与含义 |
| --- | --- |
| `camera.serial_no` | RealSense SDK 使用的设备序列号，换相机时必须修改 |
| `camera.profile` | `848x480x30`，左右 IR 的宽、高和帧率 |
| `camera.stream_mode` | `rectified`，使用驱动输出的已矫正 IR 图像 |
| `camera.exposure`、`camera.gain` | `16000`、`32`，固定曝光和增益；自动曝光关闭 |
| `board.cols`、`board.rows` | `8`、`11`，棋盘**内角点**数，对应 9×12 方格 |
| `board.square_m` | `0.025`，实际方格边长，单位米，必须按实物测量 |
| `capture.min_pairs` | `30`，有效图像对的最低数量，不是自动结束条件 |

一键入口复用这份配置，开启左右 IR，关闭深度、RGB、内置 IMU、IR 投影仪和驱动 TF。默认读取安装目录内的配置；开发时可通过 `rig_file` 显式传入源码配置路径，确保使用所编辑的 YAML。

## 2. 一键启动相机和 capture

连接相机后运行：

```bash
ros2 launch drone_bringup calib_capture.launch.py \
  output_dir:=runs/stereo_001/images show_ui:=true
```

该命令同时启动官方相机节点和 `calibration/capture`。启动前确认没有其他程序占用同一相机，也不要同时运行 `spr record`。任一由该 launch 启动的节点退出时，整个组合会关闭；按 **Q** 结束采集也会停止该次启动的相机。

常用 launch 参数：

| 参数 | 默认值与用途 |
| --- | --- |
| `rig_file` | 安装目录的 `config/rig/d435i.yaml`，选择设备和棋盘配置 |
| `output_dir` | `runs/stereo/images`，保存各次采集会话的父目录 |
| `show_ui` | `true`，显示双目预览和覆盖情况；无桌面环境时设 `false` |
| `start_camera` | `true`，设为 `false` 时连接已经启动的相机话题 |
| `start_capture` | `true`，设为 `false` 时仅启动相机 |
| `input_timeout_sec` | 留空时使用 rig 的 `record.startup_timeout_s`，当前为 `25.0` 秒；无同步双目输入时退出 |

例如直接使用修改后的源码配置，无需重新安装 YAML：

```bash
ros2 launch drone_bringup calib_capture.launch.py \
  rig_file:="$PWD/src/drone_bringup/config/rig/d435i.yaml" \
  output_dir:=runs/stereo_001/images show_ui:=true
```

## 3. 采集棋盘图像

相机可以固定，手持棋盘缓慢改变位置、距离和倾角。让完整棋盘分别覆盖画面中心、四边和四角，并提供不同方向的倾斜；靠近图像边缘时仍需留出边距。避免只在同一距离正对相机，也避免移动过程中的模糊和过曝。

默认开启自动保存。左右图像都检测到完整角点，且通过清晰度、边距、时间差和视角差异检查后，日志会显示 `saved ... accepted=N`。默认左右时间差上限为 1 ms，保存间隔至少 0.5 秒；自动保存的视角差异条件来自 rig 的 `capture` 配置。达到 30 对后仍会继续采集，应检查位置和倾角是否足够丰富后再结束。

预览窗口需要获得键盘焦点：

| 按键 | 操作 |
| --- | --- |
| 空格 | 手动保存当前图像对，仅绕过视角差异和保存间隔检查 |
| Backspace | 删除最后保存的一对 |
| R | 重置棋盘方向锁 |
| Q | 结束采集 |

手动保存仍要求完整角点、清晰度、边距、CameraInfo 和时间戳有效，不能保存超过 1 秒的旧快照。无界面时使用 `show_ui:=false`，结束时按 `Ctrl+C`。空会话、输入错误或不足 `min_pairs` 会返回失败，不能作为完成的标定数据。

程序在 `output_dir` 下自动创建唯一的时间戳会话目录，启动日志会打印其绝对路径：

```text
runs/stereo_001/images/
└── YYYYMMDD_HHMMSS/
    ├── left/           # 左图 PNG
    ├── right/          # 右图 PNG，同名文件组成一对
    ├── index.csv       # 图像索引、左右时间戳及质量信息
    └── meta.yaml       # 棋盘、尺寸、话题、frame 和实际 CameraInfo
```

保留整个会话目录。后续 `--session` 应指向包含 `index.csv` 和 `meta.yaml` 的时间戳目录，不能只指向 `images`、`left` 或 `right`。本入口保存 PNG 和元数据，不录制 rosbag2；需要原始 bag 时使用 [bringup 录制入口](../drone_bringup/README.md)。

## 4. 求解双目相机标定

采集结束后执行，替换下面的时间戳目录名：

```bash
ros2 run calibration calibrate \
  --session runs/stereo_001/images/YYYYMMDD_HHMMSS \
  --output runs/stereo_001/intrinsics/attempt_001 \
  --verbose
```

输出目录必须尚不存在，重复求解可改用 `attempt_002`。求解器重新读取和检测图像，检查索引、时间戳、尺寸与元数据；有效图像对数量必须达到会话中的 `min_pairs`，默认 30。

每 5 对有效图像中的第 5 对作为留出数据，约占 20%，不参与左右内参及双目外参拟合。导出的就是训练集模型。留出检查通过左图 PnP 估计棋盘姿态，再用固定的双目外参预测右图角点，没有使用留出数据重新拟合标定参数。

成功后得到：

```text
runs/stereo_001/intrinsics/attempt_001/
├── cam0.yaml           # 左相机模型
├── cam1.yaml           # 右相机模型
├── camchain.yaml       # 双目模型、话题与 cam0→cam1 外参
└── report.yaml         # 训练与留出误差、逐帧信息、基线和覆盖率
```

## 5. 检查结果

先看 `report.yaml`，结合实际图像判断：

| 字段 | 检查内容 |
| --- | --- |
| `training_left_rms_px`、`training_right_rms_px`、`training_stereo_rms_px` | 训练集的左右及双目重投影误差，单位像素 |
| `heldout_left_rms_px`、`heldout_right_prediction_rms_px` | 未参与拟合的图像上，左图拟合和右图预测误差 |
| `heldout_per_view`、`rejected_views` | 哪些视角误差大或被拒绝，回看对应图像的模糊、角点和视角 |
| `baseline_m` | 双目基线长度，单位米，应与相机实际结构一致；格距填错会影响尺度 |
| `coverage_left_fraction`、`coverage_right_fraction` | 8×6 网格覆盖情况，用于发现采样集中在局部的问题 |

本程序没有统一的 RMS 或覆盖率通过门槛，也不估计相机参数协方差。求解成功只表示数值计算完成；正式使用前应查看留出表现，并通过另一批真实数据检查参数稳定性。

模型采用 pinhole/radtan，畸变系数顺序为 `[k1,k2,p1,p2,k3]`，拟合时约束 `k3=0`，以兼容 OpenVINS 的四参数模型。`cam1.T_cn_cnm1` 将左相机 cam0 中的点变换到右相机 cam1，平移单位为米。

默认输入话题名为 `image_rect_raw`，对应驱动**已矫正的图像平面**。这里求出的参数适用于实际记录的图像，不能称为原始镜头参数，也不能直接套用于另一种分辨率、裁剪或未矫正图像。采集、求解和后续使用应保持相同图像配置。

## 可选：分开启动与检查

需要先确认相机工作时，在终端 A 只启动相机：

```bash
ros2 launch drone_bringup calib_capture.launch.py start_capture:=false
```

在已加载环境的终端 B 检查输出，预期图像频率约为 30 Hz；`Ctrl+C` 结束频率观察：

```bash
ros2 topic list
ros2 topic hz /camera/infra1/image_rect_raw
```

默认四个话题为 `/camera/infra1/image_rect_raw`、`/camera/infra2/image_rect_raw`、`/camera/infra1/camera_info` 和 `/camera/infra2/camera_info`。确认后，在终端 B 启动 capture：

```bash
ros2 launch drone_bringup calib_capture.launch.py \
  start_camera:=false output_dir:=runs/stereo_001/images show_ui:=true
```

两次启动应使用同一份 `rig_file`。此时 capture 退出不会停止终端 A 已独立启动的相机，需在终端 A 按 `Ctrl+C`。也可以使用原有 `ros2 launch calibration calib_capture.launch.py` 接入数据流；它只启动订阅器，话题和棋盘参数需自行传入，不会读取 bringup 的 rig 或打开硬件。

## 后续：刚性相机—IMU 联合标定

完成双目相机标定后，使用固定棋盘，整体移动刚性连接的相机和飞控，提供多轴旋转与平移。可以手持组件，无需起飞；相机标定阶段移动棋盘的 PNG 不能代替联合标定运动 bag。

飞控数据路径为 **uXRCE-DDS → `px4_msgs` → `px4_bridge` → `/spr/imu`**。准备 DDS 链路并停止前面的相机 launch 后录制两次独立运动，一次训练、一次验证：

```bash
ros2 run tools spr record --mode joint --duration 180
```

该统一录制入口属于 `tools` 包，使用前按 [bringup 说明](../drone_bringup/README.md)构建 `--packages-up-to tools`。使用实际生成的 bag 路径求解和验证，以下输出目录均应尚不存在：

```bash
ros2 run calibration joinit_calibrate \
  --bag runs/motion_001/bag \
  --camchain runs/stereo_001/intrinsics/attempt_001/camchain.yaml \
  --output runs/joint_001 --verbose

ros2 run calibration validate_joint \
  --bag runs/heldout_001/bag --candidate runs/joint_001 \
  --output runs/joint_001_validation
```

`joinit_calibrate` 保留仓库现有拼写。它固定双目相机模型，联合估计安装旋转、平移、残余时差、常值 IMU 零偏、重力和轨迹；不假设 IMU 位置始终为零。默认读 `/spr/imu` 的 FLU 比力和角速度，不使用 orientation。可选 `--raw-px4` 直接读 `SensorCombined` 与 `TimesyncStatus`，复用 bridge 的积分中点、插值和 FRD→FLU 转换；一次求解只选一个 IMU 来源。

`T_A_B` 将 B 系点转换到 A 系，联合结果 `T_cam_imu` 表示 IMU→相机，平移单位米。时间约定为 `t_imu = t_cam + timeshift_cam_imu`，单位秒；header 已映射到主机 ROS 时间，不再次叠加 DDS 偏移。

成功联合求解输出 `report.yaml`、`camchain.yaml` 和 `openvins_imucam.yaml`，状态为 **`CANDIDATE`**。独立验证默认只报告一致性，状态为 `EVALUATED`；它不代表 OpenVINS 回放精度或飞行验收。OpenVINS 还需有来源的 IMU 噪声和估计器配置；本包不生成虚构噪声参数，也不自动发布标定结果。数据要求、求解参数、误差限值与配置转换限制见[联合标定手册](../../docs/joint-calibration.md)。
