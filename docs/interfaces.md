# A0 接口实现状态

接口需求以 [Project.md](../Project.md) 第 3–4 节为准。飞控接入统一使用 uXRCE-DDS 与 `px4_msgs`.

| 接口 | 当前实现 | 说明 |
| --- | --- | --- |
| IR1/IR2 Image、CameraInfo | RealSense 实机已发布 | Y8/mono8，848×480@30，可靠发布；见 rig |
| `/fmu/out/sensor_combined` | PX4 DDS IMU 输入 | `px4_msgs/SensorCombined`，FRD，rad/s、m/s²；best_effort、volatile |
| `/fmu/out/timesync_status` | DDS 同步诊断输入 | `px4_msgs/TimesyncStatus`，必须来自 DDS 协议；保留偏移与 RTT |
| `/spr/imu` | px4_bridge 适配输出 | `sensor_msgs/Imu`，FLU/imu_link、主机 ROS 时间；best_effort、volatile、depth 100 |
| `/spr/diagnostics` | 同步、频率及有效输出诊断 | best_effort、depth 5；bringup 保存同步预算、实际频率、丢弃计数和连续段 |
| 自定义四类消息 | drone_interfaces 0.1.0 已生成 | 草案，未团队冻结 |
| VIO/状态聚合/offboard | 尚无项目运行节点 | 相关功能尚未实现 |

RealSense DEFAULT QoS 的发布队列深度为 10；图像/录制订阅队列为 5。
共享契约的深度差异及时间语义修正记录在 ADR 0001。`calibration` 的采集订阅器当前使用 SensorDataQoS，可兼容可靠图像发布；正式 VIO 使用可靠订阅。

所有硬件进程必须由 drone_bringup 统一管理。规划/决策代码不得直接使用 px4_msgs、打开设备或发布 PX4 指令。坐标和时间不得在下游重复转换。

DDS 录包同时保留两路原始 PX4 消息、适配 IMU 与诊断。真实飞控的采样时刻、frame、频率、协方差和时间映射仍需实测；旧链路的标定与留出数据不能改标签作为 DDS 验收依据。
