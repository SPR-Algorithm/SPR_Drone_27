# drone_bringup
Owner: SilverWolf。设备启动、配置与台架采集入口。
当前默认 profile 为 `dds_runtime`，配置位于
`config/rig/d435i.yaml`，由 `config/rig.schema.json` 校验。
相机 SDK 序列号与 USB 描述符序列号不同，两者均需记录。

相机使用 `dependencies.repos` 固定的官方 realsense-ros 4.58.4，源码位于
`src/external/realsense-ros`。先在仓库根目录执行 `vcs import . < dependencies.repos`，
再构建 `--packages-up-to tools` 并加载 `install/setup.bash`；仅检查驱动构建时可选
`--packages-up-to realsense2_camera`。`ros2 pkg prefix realsense2_camera` 应指向当前工作区的
`install/realsense2_camera`。本包直接启动官方 `realsense2_camera_node`，保留 `/camera`
节点、话题与参数预检；构建和 SDK 实际链接来源检查见[环境说明](../../docs/environment.md#realsense-ros-2-驱动)。
源码构建不代表该驱动已完成当前设备的实机采集验证。

只采集双目标定图像时，可以用 launch 同时启动相机与 `capture`，不需要飞控：

```bash
ros2 launch drone_bringup calib_capture.launch.py \
  output_dir:=runs/stereo_001/images show_ui:=true
```

相机、棋盘和采集参数复用 rig；`rig_file:=/absolute/path/to/rig.yaml` 可选择配置。
默认同时启动两个节点，任一节点退出时结束另一个；GUI 按 Q 结束采集也会停止相机。
`start_capture:=false` 只启动相机，`start_camera:=false` 只启动采集并订阅已有驱动，
后者不会停止外部相机。无界面环境设置 `show_ui:=false`。此入口保存 PNG、索引和元数据，
需要原始 bag、预检和运行归档时使用下文的 `spr record`。采集到求解的步骤见
[标定说明](../calibration/README.md)。

IMU 采集由本包统一启动 Micro XRCE-DDS Agent 与 `px4_bridge`，使用
uXRCE-DDS → `px4_msgs` → `/spr/imu`。飞控必须已配置为对应的 DDS 通道，
消息定义与工作区 `px4_msgs` 匹配，且开启 DDS 时间同步；准备说明见
[PX4 DDS 环境](../../docker/px4/README.md)。本包不修改飞控配置，也尚未提供完整实时 VIO 启动组合。
配置中的 200 Hz、1 ms 同步检查和
标定图像质量门限属于已有采集入口的检查条件，不是新版 A0 的统一验收门槛。
下列命令用于 DDS 台架采集；实际 DDS 链路和实时 VIO 仍需分别完成功能验证。
DDS 采集血缘按诊断记录的 `sync_budget_us` 检查时间不确定度；历史记录缺少该字段时沿用 1000 µs，默认配置保持不变。

先完成根工作区构建并加载 overlay。确认飞控已启用 DDS，并释放同一串口上的
QGC/MAVROS 等进程占用后采集：

```bash
ros2 run tools spr check-rig
ros2 run tools spr record --mode imu --duration 20
ros2 run tools spr record --mode stereo --duration 180 --show-ui
ros2 run tools spr record --mode joint --duration 180
```

`check-rig` 仅校验配置，不访问硬件。`imu` 检查短时 IMU/时间质量，要求至少 10 秒；
可选的 `allan` 录制静止 IMU，至少一小时才可作为正式噪声分析。
`stereo` 保存 IR、camera_info 和通过清晰度/覆盖门限的派生 PNG。
`joint` 记录双目、camera_info、`/spr/imu` 与 `/spr/diagnostics`；
固定棋盘，整体移动刚性连接的相机与飞控。运动录包不套用静态双目标定的覆盖率门限。
`--save-board-images --show-ui` 可为 joint 添加棋盘预览及 PNG sidecar。

DDS IMU 录包同时保存 bridge 实际配置中的原始 SensorCombined 和 TimesyncStatus
话题（默认 `/fmu/out/sensor_combined`、`/fmu/out/timesync_status`），保留原始积分端点、
积分时长和同步证据。输入及 `/spr/imu` 使用 best effort、volatile、depth 100；
诊断使用 best effort、depth 5。header 已是主机时间，离线处理不重复加时间偏移。
DDS rig 中的频率/间隔配置保持为本采集入口的预检策略，不能代替实测或项目整体验收。
正式采集仍需可复现代码基线、预检和磁盘空间；`--experimental` 用于诊断，不能把失败会话标成通过。

当前只提供 DDS 采集；可显式传入 `--profile dds_runtime`。
MAVLink 采集实现、配置和依赖已移除，历史 ADR 与原始记录保留，不能将旧数据
改名为 DDS 采集。历史 [ADR 0002](../../docs/adr/0002-mavlink-calibration-phase.md)
中的阶段安排已由新版 `Project.md` 替代。

Start hardware only here; calibration launch is subscriber-only. Cooperative
per-device flock and serial-open checks reject duplicates without killing them.
Preflight verifies actual stream dimensions, encoding, payload, monotonic host
stamps, rates, one publisher and stereo pairing. Runtime observes streams and
supervises children; a child exit or formal quality failure stops all children
in reverse order. SIGINT finalizes the bag. Insufficient pairs/coverage and
empty bags produce FAILED manifests. Logs are local under runs/<run_id>/.

Output camera topics follow `config/rig/*.yaml`, reliable, subscribers depth5 (driver
DEFAULT preset depth10); default IMU is /spr/imu, best_effort, frame imu_link. Driver TF is
disabled; no artificial static camera-IMU transform is published.
This bench entrypoint does not arm or publish PX4 control commands.

纯配置与入口检查（不启动 ROS 节点或硬件）：

```bash
PYTHONPATH=src/drone_bringup:src/diagnostics /usr/bin/python3 -m pytest src/drone_bringup/test
```
