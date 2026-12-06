# SPR_Drone_27

面向 RoboMaster 无人机的 ROS 2 视觉导航项目。目标是使用双目相机、PX4 飞控 IMU 和 OpenVINS 实现可用的实时 VIO。开发测试使用 D435i 左右红外相机，最终相机方案为 D430 模组与 D4 视觉处理板。

需求、阶段范围和功能验收以 [Project.md](Project.md) 为准，开发与验证遵循 [AGENTS.md](AGENTS.md)。

## 目录结构

ROS 2 功能包统一位于 `src/`，按实际职责组织：

```text
SPR_Drone_27/
├── src/
│   ├── drone_bringup/       # 设备启动、运行配置、预检与数据录制
│   ├── calibration/         # 双目标定、相机—IMU 标定与参数导出
│   ├── px4_bridge/          # PX4 DDS 消息接入、IMU 时间与坐标适配
│   ├── open_vins/           # 固定版本的上游算法与 ROS 2 接口（Git 子模块）
│   ├── drone_interfaces/    # 项目公共消息定义
│   ├── diagnostics/        # 运行记录、事件、指标与报告
│   ├── tools/              # spr 辅助命令入口
│   └── external/           # 固定版本 realsense-ros、px4_msgs（vcstool 导入）
├── docs/                   # 环境、接口、标定与历史决策说明
├── dependencies.repos      # 外部依赖版本清单
└── build_workspace.sh      # 根工作空间构建入口
```


## 构建与运行入口

开发主机使用 Ubuntu 24.04 / ROS 2 Jazzy；目标机载环境为 ROS 2 Humble，具体系统镜像待确认。依赖安装、固定版本和环境准备见 [环境与构建](docs/environment.md)。在已准备依赖的开发主机上，按需构建目标包及其依赖，例如：

```bash
source /opt/ros/jazzy/setup.bash
vcs import . < dependencies.repos
bash build_workspace.sh --packages-up-to calibration
source install/setup.bash
```

相机使用官方 `realsense-ros` **4.58.4**，由 `dependencies.repos` 固定完整提交；源码导入到 `src/external/realsense-ros/`，沿用仓库现有的外部依赖管理方式。单独构建相机节点可运行：

```bash
bash build_workspace.sh --packages-up-to realsense2_camera
source install/setup.bash
ros2 pkg prefix realsense2_camera
```

最后一条应指向本工作区 `install/realsense2_camera`。`drone_bringup` 已通过包依赖和 `ros2 run realsense2_camera realsense2_camera_node` 使用该节点；构建设备入口时执行 `bash build_workspace.sh --packages-up-to tools`。节点配置、设备独占与录制仍由 bringup 管理，操作步骤见 [环境与构建](docs/environment.md)。

查看当前源码中的 ROS 2 包：

```bash
colcon list --base-paths src
```

- [设备启动与录制](src/drone_bringup/README.md)：当前采集入口及配置。
- [相机与联合标定](src/calibration/README.md)：功能入口、输入与输出。
- [PX4 DDS IMU 适配](src/px4_bridge/README.md)：已有通信适配实现。
- [文档索引](docs/index.md)：详细操作说明与历史记录。

