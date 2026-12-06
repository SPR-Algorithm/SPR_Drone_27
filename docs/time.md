# 时间约定

跨包消息使用主机 ROS 时间。RealSense 4.58.4 日志会报告实际 frame 时间域；HARDWARE_CLOCK 经驱动映射为 ROS 时间，仍需监测重置/倒退。不存在的 global_time_enabled 参数不能作为保证。

## uXRCE-DDS 时间映射

飞控开启 `UXRCE_DDS_SYNCT=1`，Agent 与 ROS 运行在同一主机。PX4 1.16 的 DDS 序列化已经把 `timestamp` / `timestamp_sample` 映射到 Agent 时间；`px4_bridge` 使用 `agent_synced`，不再叠加 `TimesyncStatus.estimated_offset`。该偏移的方向是 PX4 减主机，其负值仅作为 `T_host_px4` 记录。

桥只接受 DDS 来源的同步状态，检查状态新鲜度、RTT、偏移稳定性和可配置的 `sync_max_uncertainty_us` 预算（默认 1000 µs）。这是可观察的运行策略，不是已测得的物理同步精度，也不是新版需求冻结的统一数值验收标准。未同步、消息时间域错误或主机跳时都不能用接收时间替代采样时间。

`SensorCombined` 没有 `timestamp_sample`。`timestamp` 是陀螺积分终点，输出公共采样时刻为 `timestamp − gyro_integral_dt / 2`；加速度采样时刻为 `timestamp + accelerometer_timestamp_relative − accelerometer_integral_dt / 2`，仅在有效观测之间插值到陀螺中点，不外推。时间单位由微秒转换为整数纳秒，避免 epoch 浮点精度损失。

## 连续段、录制与回放

同步失效、IMU 断连、有效输出超时、标定计数改变或非单调时间戳都会清空插值缓存，结束连续段并重新等待同步。仅有原始输入不表示已有可用的 IMU 输出。诊断和 manifest 记录连续段、偏移、同步预算、实际频率、拒绝原因及最近原始时间字段；录包保留完整原始 `SensorCombined`、`TimesyncStatus` 与 `/spr/imu`。

`t_imu = t_cam + timeshift_cam_imu`。联合标定的残余偏移在固件的主机时间映射之后应用，必须使用求解返回的符号并以独立留出数据检查，不能重复应用日志中的时钟偏移。不同连续段不能无记录地拼成一个正式联合标定会话。

真实 `/spr/imu` bag 回放直接使用已经映射的时间戳；live bridge 拒绝 use_sim_time。SITL 的独立 `/clock` 路径尚待 A1 实装，不得将 epoch 时间当仿真时间。
