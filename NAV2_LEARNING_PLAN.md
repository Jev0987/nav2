# Nav2 模块学习计划

本文档给出一个按模块推进的 Nav2 学习计划。目标不是一次读完所有源码，而是先建立运行链路，再逐步深入接口、插件、算法和测试。

## 学习目标

完成后应能做到：

- 说清 Nav2 从 `NavigateToPose` 到 `cmd_vel` 的完整链路。
- 知道每个核心 package 的职责和边界。
- 能根据参数文件找到正在使用的 planner、controller、smoother、behavior 和 costmap plugin。
- 能阅读一个 task server 和一个 plugin 的源码。
- 能定位导航问题通常应从 BT、planner、controller、costmap、localization、lifecycle 中哪个层面入手。
- 能写出一个最小插件或改动一个现有插件，并知道应该补哪些测试。

## 推荐前置知识

| 主题 | 需要掌握到什么程度 |
|---|---|
| ROS 2 基础 | node、topic、service、action、parameter、launch。 |
| Lifecycle node | configure、activate、deactivate、cleanup、shutdown 的状态流。 |
| TF | `map`、`odom`、`base_link` 的关系，以及 transform 查询失败的常见影响。 |
| C++ 插件机制 | `pluginlib` 的接口、注册 XML、动态加载。 |
| 移动机器人基础 | occupancy grid、costmap、global planning、local control、里程计、激光雷达。 |
| Behavior Tree | Sequence、Fallback、Condition、Action、Decorator 的基本概念。 |

## 模块到学习阶段索引

| 阶段 | Package |
|---|---|
| 阶段 0 | `navigation2`、`nav2_bringup` |
| 阶段 1 | `nav2_msgs`、`nav2_core`、`nav2_common`、`nav2_util`、`nav2_ros_common`、`nav2_lifecycle_manager` |
| 阶段 2 | `nav2_bt_navigator`、`nav2_behavior_tree` |
| 阶段 3 | `nav2_amcl`、`nav2_map_server`、`nav2_costmap_2d`、`nav2_voxel_grid` |
| 阶段 4 | `nav2_planner`、`nav2_navfn_planner`、`nav2_smac_planner`、`nav2_theta_star_planner`、`nav2_route` |
| 阶段 5 | `nav2_smoother`、`nav2_constrained_smoother` |
| 阶段 6 | `nav2_controller`、`nav2_regulated_pure_pursuit_controller`、`nav2_mppi_controller`、`nav2_rotation_shim_controller`、`nav2_graceful_controller`、`nav2_dwb_controller`、`dwb_core`、`dwb_plugins`、`dwb_critics`、`dwb_msgs`、`costmap_queue`、`nav_2d_msgs`、`nav_2d_utils` |
| 阶段 7 | `nav2_behaviors`、`nav2_collision_monitor`、`nav2_velocity_smoother`、`nav2_waypoint_follower`、`opennav_docking`、`opennav_docking_core`、`opennav_docking_bt`、`nav2_rviz_plugins`、`nav2_simple_commander`、`nav2_loopback_sim` |
| 阶段 8 | `nav2_system_tests` |

## 阶段 0: 建立项目地图

| 项目 | 内容 |
|---|---|
| 目标 | 先知道仓库里有什么，不深入算法细节。 |
| 模块 | `navigation2`、`nav2_bringup`、`nav2_msgs`、`nav2_core`。 |
| 阅读入口 | `README.md`、`NAV2_MODULES.md`、`navigation2/package.xml`、`nav2_bringup/params/nav2_params.yaml`。 |
| 产出 | 能画出 Nav2 主要模块图：BT Navigator -> Planner/Smoother/Controller -> Costmap/Map/AMCL。 |
| 练习 | 找出默认参数里配置了哪些 planner、controller、smoother、behavior plugin。 |

## 阶段 1: 接口和生命周期

| 项目 | 内容 |
|---|---|
| 目标 | 理解 Nav2 模块之间靠什么接口通信，以及生命周期如何统一管理。 |
| 模块 | `nav2_msgs`、`nav2_core`、`nav2_lifecycle_manager`、`nav2_util`。 |
| 阅读入口 | `nav2_msgs/action/*.action`、`nav2_msgs/srv/*.srv`、`nav2_core/include/nav2_core/*.hpp`、`nav2_lifecycle_manager/src/`。 |
| 重点 | `NavigateToPose`、`ComputePathToPose`、`FollowPath`、`SmoothPath`、`ManageLifecycleNodes`。 |
| 产出 | 能解释 action/service 和 plugin interface 的区别。 |
| 练习 | 从 `nav2_core/include/nav2_core/controller.hpp` 找到 controller 插件必须实现的方法。 |

## 阶段 2: Bringup、参数和行为树主流程

| 项目 | 内容 |
|---|---|
| 目标 | 理解系统如何启动，默认导航任务如何被行为树编排。 |
| 模块 | `nav2_bringup`、`nav2_bt_navigator`、`nav2_behavior_tree`。 |
| 阅读入口 | `nav2_bringup/launch/bringup_launch.py`、`nav2_bringup/launch/navigation_launch.py`、`nav2_bt_navigator/behavior_trees/navigate_to_pose_w_replanning_and_recovery.xml`。 |
| 重点 | 行为树 XML 如何调用 planner、controller、smoother、recovery behavior。 |
| 产出 | 能按顺序讲清默认 BT 中规划、控制、恢复行为何时触发。 |
| 练习 | 选一个 BT XML，列出其中用到的 action node 和 condition node。 |

## 阶段 3: 地图、定位和 Costmap

| 项目 | 内容 |
|---|---|
| 目标 | 理解规划和控制所依赖的环境表达。 |
| 模块 | `nav2_map_server`、`nav2_amcl`、`nav2_costmap_2d`、`nav2_voxel_grid`。 |
| 阅读入口 | `nav2_map_server/src/`、`nav2_amcl/src/`、`nav2_costmap_2d/plugins/`、`nav2_costmap_2d/costmap_plugins.xml`。 |
| 重点 | static layer、obstacle layer、inflation layer、voxel layer、global/local costmap 的差异。 |
| 产出 | 能解释为什么定位、TF 或 costmap 异常会导致规划或控制失败。 |
| 练习 | 在 `nav2_bringup/params/nav2_params.yaml` 中找到 global costmap 和 local costmap 的插件配置。 |

## 阶段 4: 全局规划

| 项目 | 内容 |
|---|---|
| 目标 | 理解 planner server 和具体规划算法插件的分工。 |
| 模块 | `nav2_planner`、`nav2_navfn_planner`、`nav2_smac_planner`、`nav2_theta_star_planner`、`nav2_route`。 |
| 阅读入口 | `nav2_planner/src/`、`nav2_core/include/nav2_core/global_planner.hpp`、各 planner 的 plugin XML。 |
| 重点 | planner server 负责 action、参数、插件加载；planner plugin 负责路径生成算法。 |
| 产出 | 能比较 NavFn、Smac、Theta*、Route Graph 的适用场景。 |
| 练习 | 选一个 planner plugin，沿着 `createPlan()` 读到它访问 costmap 的位置。 |

## 阶段 5: 路径平滑

| 项目 | 内容 |
|---|---|
| 目标 | 理解平滑在规划之后、控制之前的作用。 |
| 模块 | `nav2_smoother`、`nav2_constrained_smoother`。 |
| 阅读入口 | `nav2_smoother/src/`、`nav2_core/include/nav2_core/smoother.hpp`、`nav2_smoother/plugins.xml`。 |
| 重点 | smoother server 与 smoother plugin 的边界，平滑失败时行为树如何处理。 |
| 产出 | 能说明什么时候需要平滑，什么时候原始全局路径已经足够。 |
| 练习 | 找出默认参数中 smoother 的启用方式和插件名。 |

## 阶段 6: 局部控制

| 项目 | 内容 |
|---|---|
| 目标 | 理解路径如何变成速度命令。 |
| 模块 | `nav2_controller`、`nav2_regulated_pure_pursuit_controller`、`nav2_mppi_controller`、`nav2_rotation_shim_controller`、`nav2_graceful_controller`、`nav2_dwb_controller/*`。 |
| 阅读入口 | `nav2_controller/src/`、`nav2_core/include/nav2_core/controller.hpp`、各 controller plugin XML。 |
| 重点 | `FollowPath` action、goal checker、progress checker、controller frequency、speed limit。 |
| 产出 | 能比较 RPP、MPPI、DWB 的基本思路和调参重点。 |
| 练习 | 从 controller server 读到一个具体 controller 的 `computeVelocityCommands()`。 |

## 阶段 7: 行为、安全、航点和 Docking

| 项目 | 内容 |
|---|---|
| 目标 | 理解导航主链路之外的任务能力和安全能力。 |
| 模块 | `nav2_behaviors`、`nav2_collision_monitor`、`nav2_velocity_smoother`、`nav2_waypoint_follower`、`opennav_docking`、`opennav_docking_core`、`opennav_docking_bt`。 |
| 阅读入口 | `nav2_behaviors/plugins/`、`nav2_collision_monitor/src/`、`nav2_waypoint_follower/src/`、`nav2_docking/README.md`。 |
| 重点 | recovery behavior、速度后处理、安全区域、waypoint task executor、dock plugin。 |
| 产出 | 能判断某个需求应该通过 BT、behavior、waypoint task、collision monitor 还是 docking server 实现。 |
| 练习 | 找出 `Spin` 或 `BackUp` behavior 的 action 接口、插件注册和实现类。 |

## 阶段 8: 测试和二次开发

| 项目 | 内容 |
|---|---|
| 目标 | 学会用测试理解模块边界，并能做小规模扩展。 |
| 模块 | `nav2_system_tests`、各 package 的 `test/`、`tools/`。 |
| 阅读入口 | `nav2_system_tests/src/system/`、`nav2_system_tests/src/planning/`、`nav2_system_tests/src/dummy_controller/`、`tools/run_test_suite.bash`。 |
| 重点 | 单元测试、launch test、system test、dummy plugin、benchmark 工具。 |
| 产出 | 能给一个插件改动设计最小测试集合。 |
| 练习 | 阅读一个 dummy planner 或 dummy controller，理解系统测试如何替换真实插件。 |

## 建议学习顺序

### 应用集成优先

适合需要快速把 Nav2 跑起来、接入机器人或排查部署问题的人：

1. `nav2_bringup`
2. `nav2_simple_commander`
3. `nav2_bt_navigator`
4. `nav2_map_server`、`nav2_amcl`
5. `nav2_costmap_2d`
6. `nav2_planner`、`nav2_controller`
7. `nav2_velocity_smoother`、`nav2_collision_monitor`
8. `nav2_system_tests`

### 算法开发优先

适合要改 planner/controller/smoother 或写新插件的人：

1. `nav2_core`
2. `nav2_msgs`
3. `nav2_planner` + 一个 planner plugin
4. `nav2_controller` + 一个 controller plugin
5. `nav2_costmap_2d`
6. `nav2_smoother`
7. `nav2_behavior_tree`
8. 对应模块的 `test/`

### 系统调试优先

适合需要定位导航失败、卡住、路径异常、速度异常的人：

1. `nav2_bringup/params/nav2_params.yaml`
2. `nav2_bt_navigator/behavior_trees/`
3. `nav2_lifecycle_manager`
4. `nav2_costmap_2d`
5. `nav2_amcl` 和 TF 链路
6. `nav2_planner`
7. `nav2_controller`
8. `nav2_collision_monitor` 和 `nav2_velocity_smoother`

## 每周计划示例

| 周期 | 学习内容 | 检查点 |
|---|---|---|
| 第 1 周 | 项目结构、bringup、参数、消息/action/service。 | 能解释默认启动会拉起哪些核心节点。 |
| 第 2 周 | Lifecycle、BT Navigator、Behavior Tree XML。 | 能读懂默认 NavigateToPose 行为树。 |
| 第 3 周 | Map Server、AMCL、Costmap。 | 能解释 global/local costmap 的输入和用途。 |
| 第 4 周 | Planner Server 和 2 个 planner 插件。 | 能追踪一次 `ComputePathToPose` 到具体算法。 |
| 第 5 周 | Controller Server 和 2 个 controller 插件。 | 能追踪一次 `FollowPath` 到 `cmd_vel`。 |
| 第 6 周 | Smoother、Behaviors、Velocity Smoother、Collision Monitor。 | 能判断问题发生在路径、控制、安全还是恢复行为层。 |
| 第 7 周 | Waypoint、Route、Docking。 | 能说明这些模块与主导航链路的关系。 |
| 第 8 周 | System tests、dummy plugins、benchmark。 | 能为一个插件改动列出验证方法。 |

## 模块学习检查表

学习每个模块时，用同一套检查表避免只看实现细节：

- 这个模块对外提供什么 action、service、topic 或 plugin？
- 它依赖哪些上游数据，比如 TF、map、costmap、odom、scan、path？
- 它输出什么结果，失败时怎么反馈？
- 它是否是 lifecycle node？生命周期状态切换时做了什么？
- 它的参数在哪里配置？默认值在哪里？
- 它有哪些插件注册 XML？
- 它的单元测试或系统测试覆盖了哪些行为？
- 如果要替换或扩展它，最小改动点在哪里？

## 推荐实践任务

1. 用 `nav2_bringup/params/nav2_params.yaml` 画一张当前默认配置的模块连接图。
2. 修改默认 BT XML，增加或删除一个恢复行为，然后说明行为变化。
3. 选一个 planner plugin，写出它的输入、输出、主要参数和失败条件。
4. 选一个 controller plugin，写出它如何使用 path、odom、costmap 输出速度。
5. 阅读一个 `nav2_system_tests/src/dummy_*` 插件，理解测试如何隔离真实算法。
6. 为一个参数改动设计验证清单：单元测试、launch test、仿真测试各验证什么。
