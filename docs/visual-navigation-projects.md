# GitHub 无人机视觉导航项目的架构与测试

检索日期为 2026-12-03。按视觉惯性定位、无人机轨迹规划、ROS 任务集成三个方向检索 GitHub，选取六个能从源码追到运行入口和测试材料的上游仓库。源码链接固定到所查提交，CI 记录链接指向具体跑次。文中区分了上游配置的测试流程、作者报告的结果和公开 CI 的执行记录。

| 要回答的问题 | 最有参考价值的项目 | 输入和观察量 |
| --- | --- | --- |
| 怎样验证双目和 IMU 给出的位姿？ | OpenVINS、VINS-Fusion、Kimera-VIO | 给定同一传感器序列，记录里程计、初始化与中断。有独立真值时，可以量化整段误差和局部漂移。 |
| 怎样单独检查规划器？ | Fast-Planner | 给定里程计和环境观测，在仿真地图中观察轨迹生成和重规划。 |
| 怎样把估计、地图、任务和平台组合起来测试？ | kr_autonomous_flight、Aerostack2 | 用 launch 或插件选择状态来源与平台。读测试结果时，先确认位姿来自传感器估计、真值话题还是测试注入。 |

## OpenVINS 的 ROS 2 订阅与轨迹评估

本项目锁定的 OpenVINS 子模块与调研提交 `6948812` 相同。上游用 `ov_core` 跟踪稀疏图像特征，用 `ov_init` 初始化，`ov_msckf` 用 IMU 传播状态，再用多帧视觉观测做 MSCKF 滤波更新。ROS 2 启动文件把估计配置传给 `run_subscribe_msckf`。适配层提供 `odomimu`（里程计）和 `pathimu`（轨迹）。该版本在初始化完成一秒后、传播成功且已有订阅者时发布里程计，消息的父、子坐标系分别是 `global`、`imu`。[估计器组成](https://github.com/rpng/open_vins/blob/69488123ed9362dd44b6f28e7f4680abbff1442b/ov_msckf/src/core/VioManager.cpp#L128-L156) · [ROS 2 启动入口](https://github.com/rpng/open_vins/blob/69488123ed9362dd44b6f28e7f4680abbff1442b/ov_msckf/launch/subscribe.launch.py#L48-L91) · [发布话题](https://github.com/rpng/open_vins/blob/69488123ed9362dd44b6f28e7f4680abbff1442b/ov_msckf/src/ros/ROS2Visualizer.cpp#L45-L55) · [里程计消息](https://github.com/rpng/open_vins/blob/69488123ed9362dd44b6f28e7f4680abbff1442b/ov_msckf/src/ros/ROS2Visualizer.cpp#L269-L324)

上游教程用 `euroc_mav` 配置启动同一订阅节点，在另一终端用 rosbag2 回放 `V1_01_easy`。把估计轨迹与参考轨迹按时间对应并对齐后，`ov_eval/error_singlerun` 计算绝对轨迹误差（ATE）和按路段长度统计的相对位姿误差（RPE）。前者看整段是否偏离参考，后者看走过一段距离后积累了多少漂移。该版本的 ROS 2 构建提供评估工具，未启用教程里的记录器 `pose_to_file`。回放时可用 rosbag2 记录 `odomimu`，再导出带时间戳的估计轨迹。[EuRoC 回放](https://github.com/rpng/open_vins/blob/69488123ed9362dd44b6f28e7f4680abbff1442b/docs/gs-tutorial.dox#L141-L156) · [评估程序](https://github.com/rpng/open_vins/blob/69488123ed9362dd44b6f28e7f4680abbff1442b/ov_eval/src/error_singlerun.cpp#L90-L145) · [ROS 2 评估目标](https://github.com/rpng/open_vins/blob/69488123ed9362dd44b6f28e7f4680abbff1442b/ov_eval/cmake/ROS2.cmake#L61-L87)

上游 ROS 2 Actions 工作流的 Ubuntu 20.04 作业还执行一次内置仿真。18.04 和 22.04 作业配置了构建，仿真步骤被注释。EuRoC 真值误差来自单独的评估流程。[ROS 2 工作流](https://github.com/rpng/open_vins/blob/69488123ed9362dd44b6f28e7f4680abbff1442b/.github/workflows/build_ros2.yml#L24-L72)

## VINS-Fusion 的局部里程计与可选回环

该上游版本面向 ROS 1 Kinetic/Melodic。前端跟踪特征，后端用 Ceres 在滑动窗口内联合处理 IMU 预积分与图像重投影，保留边缘化先验。实时节点 `vins_node` 和数据集程序共用 `vins_lib`。可选的 `loop_fusion` 在另一节点做回环修正，因此局部里程计和修正后的轨迹能分别观察。[构建目标](https://github.com/HKUST-Aerial-Robotics/VINS-Fusion/blob/be55a937a57436548ddfb1bd324bc1e9a9e828e0/vins_estimator/CMakeLists.txt#L34-L63) · [滑窗残差](https://github.com/HKUST-Aerial-Robotics/VINS-Fusion/blob/be55a937a57436548ddfb1bd324bc1e9a9e828e0/vins_estimator/src/estimator/estimator.cpp#L1007-L1095) · [版本与回环示例](https://github.com/HKUST-Aerial-Robotics/VINS-Fusion/blob/be55a937a57436548ddfb1bd324bc1e9a9e828e0/README.md#L36-L76)

官方在 EuRoC `MH_01_easy` 上分别演示单目＋IMU、双目＋IMU、纯双目。启动所选配置，回放同一 bag，RViz 中绿色轨迹来自局部估计，红色轨迹经过回环修正。这个入口适合对照传感器组合和回环的影响。另一个名为 `kitti_odom_test` 的程序逐帧读图，调用同一估计器并写出 `vio.txt`，它提供待评估的轨迹文件。[EuRoC 三种配置](https://github.com/HKUST-Aerial-Robotics/VINS-Fusion/blob/be55a937a57436548ddfb1bd324bc1e9a9e828e0/README.md#L56-L85) · [数据集程序](https://github.com/HKUST-Aerial-Robotics/VINS-Fusion/blob/be55a937a57436548ddfb1bd324bc1e9a9e828e0/vins_estimator/src/KITTIOdomTest.cpp#L75-L123)

## Kimera-VIO 的算法断言与性能回归

Kimera-VIO 把估计器做成 C++ 库，另设 ROS 包装仓库。其双目流水线由数据提供器组织相机和 IMU 输入，前端用队列把关键帧的视觉观测和预积分结果交给 GTSAM 后端，后端可把更新后的 IMU 零偏反馈给前端。离线程序可以直接读 EuRoC 目录，方便用一套参数重复处理同一段数据。[双目流水线](https://github.com/MIT-SPARK/Kimera-VIO/blob/ce8c59b7b273ab5ac29db7e5572e1623760e19c7/src/pipeline/StereoImuPipeline.cpp#L48-L145) · [数据集与 ROS 入口](https://github.com/MIT-SPARK/Kimera-VIO/blob/ce8c59b7b273ab5ac29db7e5572e1623760e19c7/README.md#L108-L150)

Jenkins 配置在构建后先运行 `testKimeraVIO`，把 GoogleTest 结果保存为 JUnit XML。例如 IMU 测试会断言重置预积分后使用了更新的零偏。随后 `Euroc Performance` 阶段读取数据集，用 `kimera_eval` 运行和评估估计器，归档参数及报告，并按构建绘制 ATE（米）和耗时（毫秒）。前一阶段能把失败定位到具体行为，后一阶段留下跨版本比较精度和速度的数据。[IMU 断言](https://github.com/MIT-SPARK/Kimera-VIO/blob/ce8c59b7b273ab5ac29db7e5572e1623760e19c7/tests/testImuFrontend.cpp#L125-L157) · [Jenkins 流程](https://github.com/MIT-SPARK/Kimera-VIO/blob/ce8c59b7b273ab5ac29db7e5572e1623760e19c7/Jenkinsfile#L53-L111)

## Fast-Planner 的规划输入与仿真

该 ROS 1 工程在 Melodic 和 Noetic 下开发，使用 NLopt 做轨迹优化。它把里程计作为外部输入。`plan_env` 使用深度图和相机位姿，或点云及相应位姿，更新占据地图并计算欧氏有符号距离场（ESDF）。`path_searching` 产生初始路径，`bspline_opt` 优化 B 样条轨迹，`plan_manage` 负责调度。对于自研定位模块，关键接口是带坐标与时间语义的里程计，以及可以配准到地图的环境观测。[模块与依赖](https://github.com/HKUST-Aerial-Robotics/Fast-Planner/blob/41be219fe4ecc43bf0e0c2b42a523f8755ccc0bd/README.md#L113-L133) · [规划输入](https://github.com/HKUST-Aerial-Robotics/Fast-Planner/blob/41be219fe4ecc43bf0e0c2b42a523f8755ccc0bd/fast_planner/plan_manage/launch/kino_replan.launch#L7-L26)

官方示例用 `kino_replan.launch` 启动仿真与规划，在 RViz 的随机地图里选目标，人工观察新轨迹及执行过程。检查 launch 接线可见，`/visual_slam/odom` 由四旋翼仿真器发布，经扰动节点接到 `/state_ukf/odom` 供规划器使用。这个例子能暴露地图融合和规划衔接问题，涉及相机或 IMU 导致的定位漂移则需另测。[仿真操作与观察](https://github.com/HKUST-Aerial-Robotics/Fast-Planner/blob/41be219fe4ecc43bf0e0c2b42a523f8755ccc0bd/README.md#L186-L213) · [里程计来源](https://github.com/HKUST-Aerial-Robotics/Fast-Planner/blob/41be219fe4ecc43bf0e0c2b42a523f8755ccc0bd/fast_planner/plan_manage/launch/simulator.xml#L40-L73)

## Aerostack2 的定位接口与 ROS 2 集成测试

Aerostack2 是 ROS 2 多机框架。任务由 Python 或行为树编排，状态估计、规划和控制可分别替换。以视觉里程计接入为例，`as2_state_estimator` 在启动时选择插件，`simple_ekf` 可以接收外部视觉里程计的位姿，估计节点向下游统一发布位姿、速度和坐标变换（TF）。[框架分层](https://github.com/aerostack2/aerostack2/blob/1ef258b430351c4edda2433d504faf07c74fa8fb/README.md#L26-L32) · [估计节点接口](https://github.com/aerostack2/aerostack2/blob/1ef258b430351c4edda2433d504faf07c74fa8fb/as2_state_estimator/README.md#L3-L21) · [启动配置](https://github.com/aerostack2/aerostack2/blob/1ef258b430351c4edda2433d504faf07c74fa8fb/as2_state_estimator/launch/state_estimator_launch.py#L118-L138) · [视觉里程计输入](https://github.com/aerostack2/aerostack2/blob/1ef258b430351c4edda2433d504faf07c74fa8fb/as2_state_estimator/plugins/simple_ekf/README.md#L130-L140)

仓库有测试专门检查里程计接入。用例向 `raw_odometry` 发布已知位姿，等待 TF 可查，再断言 `earth → base_link` 的平移和旋转分量符合预期。CI 对选中的包运行 `colcon test`，测试失败时返回非零状态。此提交的 CI #103 中，Humble 和 Jazzy 的 `root` 作业均成功。[里程计集成测试](https://github.com/aerostack2/aerostack2/blob/1ef258b430351c4edda2433d504faf07c74fa8fb/as2_state_estimator/plugins/raw_odometry/tests/raw_odometry_integration_gtest.cpp#L268-L317) · [CI 的构建与测试步骤](https://github.com/aerostack2/aerostack2/blob/1ef258b430351c4edda2433d504faf07c74fa8fb/.github/actions/colcon-build-test/action.yaml#L48-L67) · [该提交的 CI 记录](https://github.com/aerostack2/aerostack2/actions/runs/46955956794)

离线回放示例从 MCAP 读取 IMU 和动捕数据。动捕位姿既用于滤波校正，也用于绘图对照。作者报告 `flight_04` 的 39,396 个回放状态与 ROS 插件输出逐位一致，该数字衡量两种执行方式的一致性。论文另有室内双机实验，分别用 Gazebo 真值和实机动捕提供定位，并展示两组轨迹。[回放数据与结果](https://github.com/aerostack2/aerostack2/blob/1ef258b430351c4edda2433d504faf07c74fa8fb/as2_state_estimator/plugins/simple_ekf/lib/simple_ekf_core/README.md#L122-L138) · [作者论文第 IV-A 节](https://arxiv.org/html/2303.18237v2#S4.SS1)

## kr_autonomous_flight 的估计链路与 Gazebo 场景

KumarRobotics 的 `master` 分支是 ROS 1 Noetic 集成栈。`estimation_launch` 将双目图像处理和 IMU 接到 MSCKF 视觉惯性里程计，再将 `vio/odom` 送入无迹卡尔曼滤波器（UKF）。系统启动文件把估计、控制、建图与规划、状态机接在一起。建图可使用激光点云，也可使用深度图转换出的点云。[估计链路](https://github.com/KumarRobotics/kr_autonomous_flight/blob/385e7e34fd97cb18dd0c9169fe2f510d30314548/autonomy_core/estimation/estimation_launch/launch/estimation.launch#L23-L61) · [系统启动文件](https://github.com/KumarRobotics/kr_autonomous_flight/blob/385e7e34fd97cb18dd0c9169fe2f510d30314548/autonomy_core/state_machine/state_machine_launch/launch/system_mp.launch#L38-L108)

Gazebo 的 `full_sim.launch` 默认关闭机载估计，将仿真真值里程计转接为下游的 `odom`。按此配置可以检查下游模块协同，视觉漂移需用启用视觉估计的数据另测。`mapper` 另有已注册的 GTest，输入构造的点云，逐个体素比较普通地图和膨胀地图与预期值。[Gazebo 默认配置](https://github.com/KumarRobotics/kr_autonomous_flight/blob/385e7e34fd97cb18dd0c9169fe2f510d30314548/autonomy_sim/gazebo_sim/gazebo_utils/launch/full_sim.launch#L14-L43) · [仿真里程计转接](https://github.com/KumarRobotics/kr_autonomous_flight/blob/385e7e34fd97cb18dd0c9169fe2f510d30314548/autonomy_sim/gazebo_sim/gazebo_utils/launch/simulation.launch#L19-L36) · [测试注册](https://github.com/KumarRobotics/kr_autonomous_flight/blob/385e7e34fd97cb18dd0c9169fe2f510d30314548/autonomy_core/map_plan/mapper/CMakeLists.txt#L31-L39) · [逐体素断言](https://github.com/KumarRobotics/kr_autonomous_flight/blob/385e7e34fd97cb18dd0c9169fe2f510d30314548/autonomy_core/map_plan/mapper/test/test_voxel_mapper.cpp#L455-L475)

地图与规划模块的 CI 构建并推送镜像，对应 Dockerfile 执行 `catkin build`。实机录制入口保留双目原图、IMU、VIO 和 TF，供离线复查。作者提供林地实机实验视频，并说明论文和视频使用的是此前的 ROS 1 系统。ROS 2 Jazzy 分支仍属实验性移植，部分外部依赖有待移植。[镜像 CI](https://github.com/KumarRobotics/kr_autonomous_flight/blob/385e7e34fd97cb18dd0c9169fe2f510d30314548/.github/workflows/docker-build-map-plan.yaml#L41-L53) · [Noetic 构建步骤](https://github.com/KumarRobotics/kr_autonomous_flight/blob/385e7e34fd97cb18dd0c9169fe2f510d30314548/autonomy_core/map_plan/Dockerfile#L3-L20) · [录制话题](https://github.com/KumarRobotics/kr_autonomous_flight/blob/385e7e34fd97cb18dd0c9169fe2f510d30314548/autonomy_real/real_experiment_launch/launch/record_bag.launch#L4-L29) · [实机视频与分支说明](https://github.com/KumarRobotics/kr_autonomous_flight/blob/385e7e34fd97cb18dd0c9169fe2f510d30314548/README.md#L19-L32)

## 与 SPR_Drone_27 的对应关系

当前 A0 交付是使用双目图像和 PX4 IMU 持续输出位姿与最小定位状态。OpenVINS 订阅节点和离线评估与此最接近。VINS-Fusion 适合对比估计算法，Kimera-VIO 适合参考结果记录方式。Fast-Planner 与 KR 的规划部分则假定已有定位输出，适合后续研究定位结果如何被消费。以下是基于仓库证据和本项目需求的工程判断。[项目阶段与验收](../Project.md#52-a0-功能验收表) · [项目接口](interfaces.md)

| 场景 | 适合采用的输入 | 能据此判断的结果 |
| --- | --- | --- |
| 公开数据回放 | 固定 EuRoC 序列、双目＋IMU 模式和标定参数，记录算法提交、是否启用回环及轨迹对齐方法。 | 检查初始化、位姿时间覆盖和中断。用独立真值计算 ATE、分段 RPE。算法间比较应选同一段数据和同一类轨迹输出。 |
| 本项目独立录包 | 回放未用于标定求解的双目＋PX4 `/spr/imu` 运动包，使用该设备的外参、残余时差和可追溯噪声配置。直接使用包内已映射的采样时间。 | 检查实际话题、帧、时间连续性、初始化和重置。没有外部真值时，记录方向、掉线和已知运动的一致性，绝对精度留待有参考轨迹时测量。 |
| 公共输出与目标板 | 对照上游 `global` / `imu` 与本项目的参考系、刚体参考点及 `imu_link` 约定。观察位姿订阅方在初始化前、定位可用、数据中断与重置时读到的状态。 | 判断其他模块能否识别有效输出。目标 RK3576 上的连续运行与时序，由项目规定的人工功能验收确认。 |

评估时要核对轨迹的时间单位与四元数顺序。本项目标定求解输出候选结果，独立留出包可检查外参与时差的一致性，随后才用定位轨迹评估 VIO。本次调研复核了上游源码与已有记录，表中的本机回放和目标板验收属于后续验证。[上游轨迹格式](https://github.com/rpng/open_vins/blob/69488123ed9362dd44b6f28e7f4680abbff1442b/docs/eval-error.dox#L34-L47) · [联合标定手册](joint-calibration.md#求解与独立验证) · [DDS 时间约定](time.md) · [公共位姿与最小状态](../Project.md#req-a0-008公共位姿与最小定位状态)
