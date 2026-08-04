# Nav2 项目梳理文档

本文档基于当前仓库的目录结构、`package.xml`、关键 README、launch/config/test 入口整理。当前仓库共发现 45 个 ROS package。

## 1. 项目定位

Nav2 是 ROS 2 的移动机器人导航栈。它不是单个节点，而是一组可组合的生命周期节点、action/service 接口、行为树任务编排、规划器插件、控制器插件、地图/定位/代价地图组件、安全监控组件和测试工具。

核心思想：

- 用 `nav2_bt_navigator` 接收导航任务，并通过 Behavior Tree 编排流程。
- 用 task server 暴露规划、控制、平滑、行为、航点、路线、对接等能力。
- 用 `pluginlib` 加载 planner、controller、smoother、behavior、costmap layer 等插件。
- 用 `nav2_lifecycle_manager` 统一管理生命周期节点状态。
- 用 `nav2_bringup` 提供默认启动、参数、地图和 RViz 配置。

## 2. 顶层结构

| 路径 | 内容 |
|---|---|
| `navigation2/` | Nav2 总 metapackage。 |
| `nav2_*` | 主要 Nav2 功能包，通常一个目录对应一个 ROS package。 |
| `nav2_dwb_controller/` | DWB 控制器包集合，内部包含多个 ROS package。 |
| `nav2_docking/` | Open Navigation docking framework 包集合。 |
| `nav2_bringup/` | 启动文件、参数、地图、RViz 配置。 |
| `nav2_system_tests/` | 系统级测试、仿真测试、dummy 插件。 |
| `doc/` | 架构、设计、需求、use case 等项目文档资料。 |
| `tools/` | 测试、覆盖率、BT 图生成、benchmark 等开发工具。 |

## 3. 运行时主链路

一个典型 NavigateToPose 任务可以按下面的链路理解：

1. `nav2_bringup` 读取 launch 和参数，拉起 Nav2 节点。
2. `nav2_lifecycle_manager` 将生命周期节点 configure/activate。
3. 上层应用、RViz 或 `nav2_simple_commander` 发送 `NavigateToPose` action。
4. `nav2_bt_navigator` 加载行为树 XML，按树节点执行导航任务。
5. 行为树调用 `nav2_planner` 生成全局路径。
6. 行为树可调用 `nav2_smoother` 优化路径。
7. 行为树调用 `nav2_controller` 跟踪路径并输出 `cmd_vel`。
8. `nav2_costmap_2d` 为 planner/controller 提供 global/local costmap。
9. `nav2_map_server` 提供静态地图，`nav2_amcl` 在已知地图中估计机器人位姿。
10. 如果导航失败或路径无效，行为树调用 `nav2_behaviors` 执行恢复行为。
11. `nav2_velocity_smoother` 和 `nav2_collision_monitor` 可在速度输出侧做平滑和安全约束。

## 4. 重要入口

| 入口 | 用途 |
|---|---|
| `README.md` | 项目总入口，链接官方文档、构建说明、API 文档、教程。 |
| `nav2_bringup/launch/bringup_launch.py` | 完整 Nav2 bringup 入口。 |
| `nav2_bringup/launch/navigation_launch.py` | 导航节点启动入口。 |
| `nav2_bringup/launch/localization_launch.py` | localization 相关节点启动入口。 |
| `nav2_bringup/params/nav2_params.yaml` | 默认参数配置，学习模块连接关系时优先看它。 |
| `nav2_bt_navigator/behavior_trees/` | 默认和示例行为树 XML。 |
| `nav2_core/include/nav2_core/` | planner/controller/smoother/behavior 等插件接口。 |
| `nav2_msgs/action/` | Nav2 对外 action 接口。 |
| `nav2_msgs/srv/` | Nav2 对外 service 接口。 |
| `nav2_system_tests/src/` | 系统测试场景和 dummy 插件，可作为集成行为参考。 |

## 5. 插件注册入口

Nav2 大量模块通过 `pluginlib` 注册和加载插件。理解扩展点时，优先看这些 XML：

| 文件 | 作用 |
|---|---|
| `nav2_core/include/nav2_core/*.hpp` | 插件 C++ 抽象接口。 |
| `nav2_controller/plugins.xml` | Controller server 内置 goal/progress checker 等插件。 |
| `nav2_navfn_planner/global_planner_plugin.xml` | NavFn planner 插件注册。 |
| `nav2_smac_planner/smac_plugin_2d.xml` | Smac 2D planner 插件注册。 |
| `nav2_smac_planner/smac_plugin_hybrid.xml` | Smac Hybrid-A* planner 插件注册。 |
| `nav2_smac_planner/smac_plugin_lattice.xml` | Smac State Lattice planner 插件注册。 |
| `nav2_smoother/plugins.xml` | Smoother 插件注册。 |
| `nav2_behaviors/behavior_plugin.xml` | Behavior 插件注册。 |
| `nav2_costmap_2d/costmap_plugins.xml` | Costmap layer 插件注册。 |
| `nav2_dwb_controller/dwb_core/local_planner_plugin.xml` | DWB local planner 插件注册。 |
| `nav2_dwb_controller/dwb_plugins/plugins.xml` | DWB trajectory generator 等插件注册。 |
| `nav2_docking/opennav_docking/plugins.xml` | Docking 插件注册。 |
| `nav2_waypoint_follower/plugins.xml` | Waypoint task executor 插件注册。 |

## 6. Package 分组

### 6.1 元包、启动与应用层

| Package | 作用 |
|---|---|
| `navigation2` | Nav2 总 metapackage，聚合主要运行依赖。 |
| `nav2_bringup` | 启动脚本、默认参数、地图和 RViz 配置。 |
| `nav2_lifecycle_manager` | 管理 Nav2 生命周期节点的启动、激活和关闭。 |
| `nav2_simple_commander` | Python API，便于应用层脚本调用 Nav2。 |
| `nav2_rviz_plugins` | RViz 插件，用于可视化和交互式导航操作。 |

### 6.2 核心接口与公共能力

| Package | 作用 |
|---|---|
| `nav2_core` | Nav2 插件核心接口定义，例如 planner、controller、smoother、behavior、goal checker、progress checker。 |
| `nav2_msgs` | Nav2 自定义消息、服务和 action 定义。 |
| `nav2_common` | 构建、lint、CMake、公用配置支持。 |
| `nav2_util` | 生命周期、节点、TF、代价地图客户端、速度收发等通用工具。 |
| `nav2_ros_common` | ROS 相关通用封装和工具。 |

### 6.3 任务编排与行为树

| Package | 作用 |
|---|---|
| `nav2_bt_navigator` | 行为树导航服务器，承接 NavigateToPose、NavigateThroughPoses 等任务。 |
| `nav2_behavior_tree` | Nav2 行为树节点、BehaviorTree.CPP wrapper 和工具。 |
| `nav2_behaviors` | 行为服务器，提供 spin、backup、wait、drive_on_heading、assisted_teleop 等行为。 |
| `nav2_waypoint_follower` | 航点跟随服务器，负责按序执行多个 waypoint 和 waypoint task。 |

### 6.4 定位、地图与环境表达

| Package | 作用 |
|---|---|
| `nav2_amcl` | AMCL 概率定位，使用粒子滤波在已知地图中估计机器人位姿。 |
| `nav2_map_server` | 地图服务器，负责加载、发布和保存 occupancy grid 地图。 |
| `nav2_costmap_2d` | 2D costmap 实现，融合静态地图、传感器障碍物、膨胀层、filter 等。 |
| `nav2_voxel_grid` | 高效 3D voxel grid，用于 costmap 的 3D 障碍物表达。 |

### 6.5 全局规划

| Package | 作用 |
|---|---|
| `nav2_planner` | 全局规划服务器，负责加载和调用全局规划插件。 |
| `nav2_navfn_planner` | NavFn 全局规划插件，传统栅格代价传播规划器。 |
| `nav2_smac_planner` | Smac 全局规划插件，包含 2D A*、Hybrid-A*、State Lattice。 |
| `nav2_theta_star_planner` | Theta* 全局规划插件，支持任意角路径规划。 |
| `nav2_route` | Route Graph 路由规划器，用图路由能力补充传统 planner server。 |

### 6.6 局部控制

| Package | 作用 |
|---|---|
| `nav2_controller` | 局部控制服务器，加载 controller、goal checker、progress checker 并输出速度命令。 |
| `nav2_mppi_controller` | MPPI 局部控制器插件。 |
| `nav2_regulated_pure_pursuit_controller` | Regulated Pure Pursuit 路径跟踪控制器。 |
| `nav2_rotation_shim_controller` | Rotation Shim 控制器，用于路径跟踪前或过程中处理朝向调整。 |
| `nav2_graceful_controller` | Graceful motion 控制器。 |

### 6.7 DWB 控制器子系统

`nav2_dwb_controller/` 是 DWB 相关包集合。DWB 是 critic-based 局部控制算法，会生成候选轨迹，再由多个 critic 打分选择速度命令。

| Package | 作用 |
|---|---|
| `nav2_dwb_controller` | DWB controller metapackage，聚合 DWB 相关子包。 |
| `dwb_core` | DWB 核心接口和局部规划器实现。 |
| `dwb_plugins` | DWB 标准 trajectory generator、goal checker 等插件。 |
| `dwb_critics` | DWB trajectory critic 插件集合，用于对候选轨迹打分。 |
| `dwb_msgs` | DWB 调试和轨迹评分相关消息、服务定义。 |
| `costmap_queue` | DWB/costmap 相关队列工具。 |
| `nav_2d_msgs` | DWB 使用的 2D 导航基础消息。 |
| `nav_2d_utils` | DWB/nav_2d 相关的 2D 导航工具函数。 |

### 6.8 路径与速度后处理、安全监控

| Package | 作用 |
|---|---|
| `nav2_smoother` | 路径平滑服务器，负责加载 smoother 插件。 |
| `nav2_constrained_smoother` | 基于 Ceres 的 constrained path smoother 插件。 |
| `nav2_velocity_smoother` | 输出速度平滑器，对 `cmd_vel` 做限速、限加速度和平滑处理。 |
| `nav2_collision_monitor` | 碰撞监控模块，根据传感器区域约束速度或触发停止。 |

### 6.9 Docking

`nav2_docking/` 包含 Open Navigation docking framework。

| Package | 作用 |
|---|---|
| `opennav_docking` | 机器人自动对接 task server，负责 dock/undock 主流程。 |
| `opennav_docking_core` | Docking 插件核心接口，供不同 dock 类型实现。 |
| `opennav_docking_bt` | Docking 行为树节点和示例 XML。 |

### 6.10 仿真与测试

| Package | 作用 |
|---|---|
| `nav2_loopback_sim` | loopback 仿真，用于替代物理仿真进行部分测试。 |
| `nav2_system_tests` | Nav2 系统级测试，通常涉及完整机器人仿真、dummy planner/controller 和集成场景。 |

## 7. 源码阅读方法

建议按“接口 -> server -> 插件 -> 配置 -> 测试”的顺序读每个模块：

1. 先看 `package.xml` 和 README，确认模块职责和依赖。
2. 看 `nav2_msgs/action` 或 `nav2_msgs/srv`，确认模块对外接口。
3. 看 `nav2_core/include/nav2_core` 中对应插件接口。
4. 看模块自己的 `include/` 和 `src/`，先找 server、lifecycle node、plugin 主类。
5. 看插件 XML，确认类名如何注册、参数里如何引用。
6. 看 `nav2_bringup/params/nav2_params.yaml`，确认默认参数如何连接各模块。
7. 看模块 `test/` 或 `nav2_system_tests/src/`，用测试反推边界条件和预期行为。

## 8. 最小理解闭环

如果目标是快速理解 Nav2，不建议从所有算法源码开始。最小闭环是：

1. `nav2_msgs`: 先知道 Nav2 对外有哪些 action/service/msg。
2. `nav2_core`: 再知道插件接口边界。
3. `nav2_bringup`: 看系统如何被启动和配置。
4. `nav2_bt_navigator` + `nav2_behavior_tree`: 看任务如何被编排。
5. `nav2_planner` + 一个 planner 插件：看路径如何生成。
6. `nav2_controller` + 一个 controller 插件：看速度如何输出。
7. `nav2_costmap_2d` + `nav2_map_server` + `nav2_amcl`: 看环境、地图和定位如何支撑规划控制。
8. `nav2_system_tests`: 最后看完整集成场景验证。

