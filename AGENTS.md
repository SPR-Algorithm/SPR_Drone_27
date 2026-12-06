# Repository Guidelines (AGENTS.md)

本项目由开发者主导设计、开发与验收，AI Agent 仅作为辅助工具。
**核心优先级**：正确性、可读性、可维护性、易调试性 > 抽象程度、自动化与测试覆盖率。

---

## 1. Quick Commands

> 请按项目 `README.md` 中的实际环境执行，勿混用不同 ROS 2 发行版的构建产物。

```bash
# 加载环境（请替换为实际发行版，如 humble / jazzy）
source /opt/ros/<ROS_DISTRO>/setup.bash
source install/setup.bash

# 局部构建（优先仅构建修改涉及的包）
colcon build --packages-select <pkg_name> --symlink-install

# 仅在需要运行已注册的自动化测试时执行
colcon test --packages-select <pkg_name>
```

---

## 2. Project Structure & Architecture

`Project.md` 描述目标与系统架构，`README.md` 说明构建与运行，重要决策记录在 `docs/adr/`。**以当前实际仓库结构为准，不为对齐模板而移动已有代码。**

### Module Responsibilities
- `src/`：ROS 2 功能包、节点与业务代码，通常包含以下逻辑模块：
  - `drone_bringup/`：设备配置、启动文件与运行场景
  - `calibration/`：相机标定、相机—IMU 联合标定
  - `px4_bridge/`：飞控通信、消息处理与协议适配
  - `open_vins/`：外部 VIO 算法及其原有代码（第三方）
  - `localization/`：项目专用定位接入与数据处理（按需建立）
  - `navigation/`：导航任务、轨迹跟随与决策（按需建立）
- `tools/`：确有跨模块复用需求的共享工具
- `scripts/`：数据处理、调试与实验辅助脚本
- `docs/`：操作说明、接口约定与开发文档

### Architecture & Dependencies
- **职责单一**：业务算法、硬件接口与启动逻辑保持独立，新功能优先放入现有匹配模块。
- **复用优先**：优先复用 ROS 2 日志与参数机制、Eigen / `tf2`、rosbag2、现有 YAML 解析，以及 OpenVINS / PX4 已有能力。
- **拒绝提前设计**：模块内部辅助函数保留在模块内；不为未来不确定需求预建 `Logger`、`ConfigManager`、`EKF`、`PID`、`Recorder`、工厂或注册器等通用框架。

---

## 3. Coding Style & Readability

### C++
- 自主维护代码统一使用 **C++17**，不引入 C++20 及以上专属特性。
- **CMake 规范**：优先使用目标级设置，避免全局 `set(CMAKE_CXX_STANDARD ...)` 污染第三方子目录：
  ```cmake
  target_compile_features(<target> PRIVATE cxx_std_17)
  set_target_properties(<target> PROPERTIES CXX_EXTENSIONS OFF)
  ```
- **编译警告**：仅对**新建的自主维护目标**默认启用 `-Wall -Wextra -Wpedantic`；已有目标保持原配置，避免因历史代码触发无关修改。
- **格式与命名**：2 空格缩进；类型/类名用 `PascalCase`；私有成员变量带尾下划线（如 `pose_`）；其余遵循所在模块现有习惯。

### Python
- 4 空格缩进，函数与变量使用 `snake_case`。
- 沿用项目现有依赖与格式，不为局部任务引入新的格式化工具或包管理体系。

### Readability
- 涉及坐标变换、角度、时间戳及物理量时，必须明确**坐标系、单位、方向与时间基准**。
- 注释重点说明算法原理、设计原因和特殊处理，不逐行复述代码。
- 避免隐藏全局状态、无意义多层封装和多余的数据转换。

---

## 4. Testing & Validation Boundaries

本项目以**完整、可独立运行的功能**为默认测试单位（如相机采集、录制回放、标定、VIO 定位、飞控通信、导航跟随），不要求对每个类/函数编写单元测试，不强制使用 GoogleTest / CTest / `colcon test`。

- **按需验证**：
  - 新功能模块：按需建立或复用对应功能测试入口（节点、launch 或脚本），明确用途、输入与预期观察结果。
  - 局部修改：仅执行必要的局部构建与相关功能检查。
  - 纯文档/注释修改：无需执行程序测试。
- **边界与诚实原则**：
  - 不默认启动完整 ROS 2 系统、全量 bag 回放、SITL/HITL 或实机测试。
  - 硬件或数据不可用时，如实说明未验证，**严禁伪造数据或放宽标准掩盖问题**。
  - 严格区分：构建通过 ≠ 功能正常 ≠ 精度/性能达标。
  - 不为方便测试而引入复杂的 mock、依赖注入或额外抽象层。

---

## 5. Hardware & Safety Boundaries

- **禁止自动实机控制**：普通代码开发不授权解锁、起飞或控制真实无人机。
- **禁止擅改飞控配置**：不擅自修改飞控固件、安全参数及关键控制配置。
- **明确运行边界**：严格区分离线调试、数据回放与实机运行；上机测试由开发者自行安排。
- **风险提示**：涉及控制、坐标变换、时间同步或状态估计的修改，必须明确指出未验证风险，不能仅凭编译通过认定可安全部署。

---

## 6. Agent Workflow & Red Lines

### Execution Flow
1. **Understand**：先阅读相关代码、配置与文档，理解上下文。
2. **Implement**：在现有架构内完成最小必要修改。
3. **Verify**：执行局部构建或与本次修改直接相关的功能检查。
4. **Report**：按下方格式简洁汇报。

### Hard Red Lines（除非任务明确要求，否则禁止）
- 不擅自扩大任务范围或重构无关模块（发现其他问题仅在报告中说明）。
- 不格式化无关文件，不为统一风格重写已正常工作的代码。
- 不修改第三方库、Git 子模块指针、编译器或 Python 解释器版本。
- 不自动生成大量分析报告、ADR 或无关测试代码；仅在接口、配置语义或架构变化时更新对应文档。
- 不提交构建产物、日志、临时文件或新增原始采集数据。

### Handoff Report Format
任务结束时保持简洁准确，仅重点说明三项：
- **Changes**：修改了哪些文件及核心内容。
- **Validation**：实际执行了哪些构建/检查及其结果。
- **Remaining**：未完成的验证（如缺硬件/数据）、潜在风险或需人工确认的事项。