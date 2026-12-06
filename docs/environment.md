# 环境与构建

已观察主机：Ubuntu 24.04 x86_64 / ROS 2 Jazzy / 系统 Python 3.12，OpenCV 4.6。历史相机采集使用 realsense-ros 4.58.4，日志确认驱动加载 librealsense 2.58.4；该记录不代表当前源码构建或 SDK 来源已经实机验证。D435i SDK 序列号 044322070753、USB 描述符序列号 043323052893、固件 5.17.3.10；二者不同属已观察事实，均记录在 rig 中。

OpenVINS gitlink 固定 69488123ed9362dd44b6f28e7f4680abbff1442b；`dependencies.repos` 固定 PX4 消息 release/1.16 的完整 SHA，以及官方 realsense-ros 4.58.4 的提交 `9a11121700cb4780e273e34141f6402fe184321d`。不要改成浮动分支。`src/external` 为 vcstool 导入区，不提交其生成的嵌套仓库。

```bash
source /opt/ros/jazzy/setup.bash
git submodule update --init --recursive
vcs import . < dependencies.repos
rosdep install --from-paths src --ignore-src -r -y
CMAKE_BUILD_PARALLEL_LEVEL=2 bash build_workspace.sh --packages-up-to tools
source install/setup.bash
```

`build_workspace.sh` 保留各包自己的构建要求，不自动应用第三方补丁。自主维护的 C++ 目标在各包 CMake 中明确要求 C++17 和 GCC/Clang 警告；OpenVINS、`px4_msgs` 与 realsense-ros 保留上游构建要求。仅构建目标功能时优先传入 `--packages-up-to <包名>`。

固定 OpenVINS 版本在 Jazzy 上需要头文件兼容准备，构建它之前按 [兼容说明](../docker/openvins/README.md) 显式处理；不要仅为统一语言标准修改第三方。曾使用 C++20 全局配置的旧构建目录应另行保留，本轮使用独立 build/install/log 目录，避免继承缓存中的旧编译选项。Humble 主机替换 setup 路径；ARM64/Humble 尚需实际目标板验证，不能用本机 Jazzy 构建代替。

## RealSense ROS 2 驱动

官方驱动源码导入 `src/external/realsense-ros`，提供 `realsense2_camera` 节点与配套消息。现有 `spr record` 直接启动该节点，统一配置、预检和录制，无需再包装一层相机节点。完成上述 `vcs import` 与依赖准备后，可只构建相机及其必要依赖：

```bash
bash build_workspace.sh --packages-up-to realsense2_camera
source install/setup.bash
ros2 pkg prefix realsense2_camera
ldd "$(ros2 pkg prefix realsense2_camera)/lib/librealsense2_camera.so" | rg librealsense2
```

包路径应指向当前工作区的 `install/realsense2_camera`，以确认加载了源码 overlay。`--packages-up-to tools` 也会通过 `drone_bringup` 的依赖构建相机驱动；使用现有采集入口时应构建该目标。驱动版本与 rig 的 `driver_version: "4.58.4"` 保持一致，预检仍读取实际安装包版本和设备参数。

librealsense SDK 不随驱动源码一起纳入仓库。主机上可能同时存在系统与 ROS 安装的 SDK，应通过上面的链接检查和启动日志确认实际加载的库及版本，不能从驱动版本推断 SDK 版本。源码构建和包路径检查不代替相机画面、时间戳及采集功能的实机验证。

本次 Jazzy 定向构建已通过，包路径解析到工作区 `install/realsense2_camera`；`ldd` 确认节点库链接 `/opt/ros/jazzy/lib/x86_64-linux-gnu/librealsense2.so.2.58`（实际文件 2.58.4）。未启动相机采集，Humble 与目标板构建尚未验证。

## uXRCE-DDS 飞控接入

飞控消息统一使用 `px4_msgs`，主机不再运行旧 MAVLink IMU 采集器，不需要 `pymavlink`、`pyserial` 或 `SPR_MAVLINK_PYTHONPATH`。Agent 版本和主机准备方式见 [PX4 DDS 准备](../docker/px4/README.md)。飞控已启用 DDS 时，核对 Agent 的串口、波特率、ROS domain 和固件消息定义后，在仓库根目录执行：

```bash
source /opt/ros/jazzy/setup.bash
bash build_workspace.sh --packages-up-to tools
source install/setup.bash
ros2 run tools spr check-rig
# 以下命令实际启动 Agent 与只读 IMU 桥，并录制 20 秒；无需连接相机。
ros2 run tools spr record --mode imu --duration 20
```

`check-rig` 只校验配置，不证明通信正常。默认 rig 为 `src/drone_bringup/config/rig/d435i.yaml`，IMU 由 `px4_bridge` 输出到 `/spr/imu`。已有 Agent 独占串口时，不应再用录制入口启动第二个 Agent；可只运行桥节点进行传输调试，见 [px4_bridge](../src/px4_bridge/README.md)。实际频率、时间域、DDS 同步来源和断连恢复仍需实测。

### 已实测的主机 CycloneDDS 临时环境

根提交 `81cf1a08d443fef5f12951be3af306ca67020b46` 下，真实 MAVLink 联合采集 [180 s 训练会话](../runs/20261030T105433_ec6df7ad/report.html) 和 [120 s 独立会话](../runs/20261030T105859_cb4cfaad/report.html) 均使用此环境。训练会话保存了相机、IMU 发布器及 recorder 的实际进程环境 [observed_rmw_environment.json](../runs/20261030T105433_ec6df7ad/observed_rmw_environment.json)，以及五个官方 `amd64.deb` 的版本和 SHA256 [rmw_packages.json](../runs/20261030T105433_ec6df7ad/rmw_packages.json)。这些运行数据不在 Git 中，复现时需另行保留。

以下命令假定已配置 ROS 2 Jazzy 官方 APT 源；只下载并局部解包，不要求全局安装。固定版本可能已从滚动仓库移除；此时应恢复与上述 SHA256 一致的缓存包，不能默默改用新版本。

```bash
spr_cyclone_dir=/tmp/spr-cyclonedds
mkdir -p "$spr_cyclone_dir/debs" "$spr_cyclone_dir/root"
(
  cd "$spr_cyclone_dir/debs" || exit 1
  apt download \
    ros-jazzy-cyclonedds=0.10.5-1noble.20260225.142613 \
    ros-jazzy-iceoryx-binding-c=2.0.6-1noble.20260225.140829 \
    ros-jazzy-iceoryx-hoofs=2.0.6-1noble.20260225.055330 \
    ros-jazzy-iceoryx-posh=2.0.6-1noble.20260225.135341 \
    ros-jazzy-rmw-cyclonedds-cpp=2.2.4-1noble.20260911.095700 || exit 1
  # 此专用目录只保留上面五个固定版本的 amd64.deb。
  for spr_deb in ./*_amd64.deb; do
    dpkg-deb --extract "$spr_deb" "$spr_cyclone_dir/root" || exit 1
  done
)
```

在仓库根目录的新 Bash 中，先完成前述工作区构建及 `.venv-sensors` 准备，再设置以下实测启动环境；保留 ROS 原有 `PYTHONPATH`：

```bash
source /opt/ros/jazzy/setup.bash
source install/setup.bash
spr_cyclone_prefix=/tmp/spr-cyclonedds/root/opt/ros/jazzy
export AMENT_PREFIX_PATH="$spr_cyclone_prefix${AMENT_PREFIX_PATH:+:$AMENT_PREFIX_PATH}"
export LD_LIBRARY_PATH="$spr_cyclone_prefix/lib/x86_64-linux-gnu:$spr_cyclone_prefix/lib${LD_LIBRARY_PATH:+:$LD_LIBRARY_PATH}"
export RMW_IMPLEMENTATION=rmw_cyclonedds_cpp
export ROS_LOCALHOST_ONLY=1
```

两个库目录都须加入；如选择此环境，从同一 shell 执行 [DDS 采集命令](joint-calibration.md)，让所有子进程继承相同环境。关闭该 shell 并移除临时解包目录即可撤销。此选择只作用于主机 ROS 2 通信，不改变飞控通信配置。上述历史采集成功不代表当前 DDS 链路已验收；不要求为使用桥而切换现有 RMW。

## 离线标定依赖

原生标定程序使用 C++17、rosbag2、Eigen、OpenCV、yaml-cpp 和 Ceres（本机 2.2.0）。构建依赖包括 `libceres-dev`，按根 README 定向构建 `calibration`，无需 Python venv 或 Kalibr Docker；入口见 [联合标定流程](joint-calibration.md)。