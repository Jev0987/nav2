# Nav2 `use_composition` 处理说明

本文说明 Navigation2 中 `use_composition` launch 参数的处理路径，以及它对节点启动方式、进程模型和 `respawn` 行为的影响。

## 一句话结论

`use_composition` 控制 Nav2 使用哪种 bringup 方式：

| 值 | 启动方式 | 进程形态 |
|---|---|---|
| `True` | 启动 `rclcpp_components` 容器，然后把 Nav2 节点作为 `ComposableNode` 加载进去 | 多个 Nav2 节点运行在同一个 container 进程中 |
| `False` | 每个 Nav2 节点用普通 `launch_ros.actions.Node` 启动 | 每个 Nav2 节点是独立进程 |

`nav2_bringup` 默认使用 composed bringup。可以用下面的方式关闭：

```bash
ros2 launch nav2_bringup bringup_launch.py use_composition:=False
```

## 参数规范化

多数 `nav2_bringup` launch 文件不是直接使用 `LaunchConfiguration('use_composition')`，而是使用：

```py
use_composition = LaunchConfigAsBool('use_composition')
```

定义在 [`nav2_common/nav2_common/launch/launch_config_as_bool.py`](../../nav2_common/nav2_common/launch/launch_config_as_bool.py)。

它会把命令行传入值标准化成 launch 条件能稳定识别的字符串：

| 输入 | 结果 |
|---|---|
| `true`, `True`, `TRUE`, `1`, `yes`, `on` | `True` |
| `false`, `False`, `0`, `no`, `off`, 空字符串，其他未知字符串 | `False` |

这样 `IfCondition(use_composition)` 和 `PythonExpression(['not ', use_composition])` 可以可靠工作。

## 顶层处理流程

主要入口是 [`nav2_bringup/launch/bringup_launch.py`](../../nav2_bringup/launch/bringup_launch.py)。

```mermaid
flowchart TD
    A["ros2 launch nav2_bringup bringup_launch.py"] --> B["声明 use_composition<br/>默认 True"]
    B --> C["LaunchConfigAsBool 标准化"]
    C --> D{"use_composition ?"}

    D -- True --> E["启动 /nav2_container<br/>rclcpp_components/component_container_isolated"]
    D -- False --> F["不启动 nav2_container"]

    E --> G["Include localization_launch.py<br/>传 use_composition=True<br/>container_name=nav2_container"]
    E --> H["Include navigation_launch.py<br/>传 use_composition=True<br/>container_name=nav2_container"]
    E --> I["Include keepout/speed zone launch<br/>传 use_composition=True<br/>container_name=nav2_container"]

    F --> J["Include 子 launch<br/>传 use_composition=False"]

    G --> K["LoadComposableNodes 到 /namespace/nav2_container"]
    H --> K
    I --> K
    J --> L["普通 Node 独立启动"]
```

顶层文件里最关键的几处是：

| 位置 | 作用 |
|---|---|
| [`bringup_launch.py`](../../nav2_bringup/launch/bringup_launch.py#L44) | 创建 `use_composition = LaunchConfigAsBool('use_composition')` |
| [`bringup_launch.py`](../../nav2_bringup/launch/bringup_launch.py#L134) | 声明 launch 参数，默认值是 `True` |
| [`bringup_launch.py`](../../nav2_bringup/launch/bringup_launch.py#L151) | 当 `use_composition=True` 时启动 `nav2_container` |
| [`bringup_launch.py`](../../nav2_bringup/launch/bringup_launch.py#L177) | 把 `use_composition` 和 `container_name` 传给 localization |
| [`bringup_launch.py`](../../nav2_bringup/launch/bringup_launch.py#L226) | 把 `use_composition` 和 `container_name` 传给 navigation |

## 两种模式的进程视图

```mermaid
flowchart LR
    subgraph OFF["use_composition=False"]
        O1["controller_server 进程"]
        O2["planner_server 进程"]
        O3["bt_navigator 进程"]
        O4["map_server 进程"]
        O5["amcl 进程"]
        O6["lifecycle_manager 进程"]
    end

    subgraph ON["use_composition=True"]
        C["nav2_container 进程<br/>component_container_isolated"]
        C --> C1["nav2_controller::ControllerServer"]
        C --> C2["nav2_planner::PlannerServer"]
        C --> C3["nav2_bt_navigator::BtNavigator"]
        C --> C4["nav2_map_server::MapServer"]
        C --> C5["nav2_amcl::AmclNode"]
        C --> C6["nav2_lifecycle_manager::LifecycleManager"]
    end
```

## 子 launch 的分支结构

子 launch 一般都写成两组互斥 `GroupAction`：

```py
load_nodes = GroupAction(
    condition=IfCondition(PythonExpression(['not ', use_composition])),
    actions=[
        Node(...),
        Node(...),
    ],
)

load_composable_nodes = GroupAction(
    condition=IfCondition(use_composition),
    actions=[
        LoadComposableNodes(
            target_container=container_name_full,
            composable_node_descriptions=[
                ComposableNode(...),
                ComposableNode(...),
            ],
        ),
    ],
)
```

`navigation_launch.py` 中：

| `use_composition` | 行为 |
|---|---|
| `False` | 启动 `nav2_controller/controller_server`、`nav2_planner/planner_server`、`nav2_bt_navigator/bt_navigator` 等普通进程 |
| `True` | 加载 `nav2_controller::ControllerServer`、`nav2_planner::PlannerServer`、`nav2_bt_navigator::BtNavigator` 等组件到 container |

对应代码在 [`nav2_bringup/launch/navigation_launch.py`](../../nav2_bringup/launch/navigation_launch.py)：

| 位置 | 作用 |
|---|---|
| [`navigation_launch.py`](../../nav2_bringup/launch/navigation_launch.py#L150) | 非 composition 分支 `load_nodes` |
| [`navigation_launch.py`](../../nav2_bringup/launch/navigation_launch.py#L275) | composition 分支 `load_composable_nodes` |
| [`navigation_launch.py`](../../nav2_bringup/launch/navigation_launch.py#L280) | `LoadComposableNodes(target_container=container_name_full)` |

`localization_launch.py` 中：

| `use_composition` | 行为 |
|---|---|
| `False` | 普通进程启动 `map_server`、`amcl`、`lifecycle_manager_localization` |
| `True` | 加载 `nav2_map_server::MapServer`、`nav2_amcl::AmclNode`、`nav2_lifecycle_manager::LifecycleManager` 到 container |

对应代码在 [`nav2_bringup/launch/localization_launch.py`](../../nav2_bringup/launch/localization_launch.py)：

| 位置 | 作用 |
|---|---|
| [`localization_launch.py`](../../nav2_bringup/launch/localization_launch.py#L110) | 非 composition 分支 |
| [`localization_launch.py`](../../nav2_bringup/launch/localization_launch.py#L169) | composition 分支 |

keepout/speed zone launch 也是同样模式。它们在 composition 模式下把 mask server、costmap filter info server 和对应 lifecycle manager 作为组件加载到同一个 container。

## `container_name_full` 和 namespace

子 launch 里一般有：

```py
container_name = LaunchConfiguration('container_name')
container_name_full = (namespace, '/', container_name)
```

这表示目标容器是：

```text
/<namespace>/<container_name>
```

如果 `namespace` 为空，目标通常就是：

```text
/nav2_container
```

顶层 `bringup_launch.py` 启动 container 时也使用同一个 `namespace` 和 `name='nav2_container'`，所以子 launch 的 `LoadComposableNodes` 能找到它。

## C++ component 注册

composition 模式依赖每个节点注册为 ROS 2 component。以 controller server 为例：

| 文件 | 作用 |
|---|---|
| [`nav2_controller/CMakeLists.txt`](../../nav2_controller/CMakeLists.txt#L184) | `rclcpp_components_register_nodes(... "nav2_controller::ControllerServer")` |
| [`nav2_controller/src/controller_server.cpp`](../../nav2_controller/src/controller_server.cpp#L875) | `RCLCPP_COMPONENTS_REGISTER_NODE(nav2_controller::ControllerServer)` |

所以 launch 中的：

```py
ComposableNode(
    package='nav2_controller',
    plugin='nav2_controller::ControllerServer',
    name='controller_server',
)
```

会按注册名把对应类加载到已经运行的 component container。

## LifecycleManager 如何管理 ComposableNode

`use_composition=True` 时，Nav2 节点虽然作为 component 运行在 `nav2_container` 进程里，但它们本身仍然是 ROS 2 lifecycle node。也就是说，composition 只改变进程模型，不改变 lifecycle 管理模型。

LifecycleManager 管理这些 component 的方式仍然是 ROS service 调用，而不是直接拿 C++ 对象指针调用生命周期回调。

```mermaid
flowchart TD
    A["LoadComposableNodes"] --> B["在 nav2_container 中创建 Nav2 components"]
    B --> C["每个 Nav2 component 仍是 LifecycleNode"]
    C --> D["暴露 /node_name/change_state"]
    C --> E["暴露 /node_name/get_state"]
    B --> F["加载 LifecycleManager component"]
    F --> G["读取 node_names 参数"]
    G --> H["为每个 node_name 创建 LifecycleServiceClient"]
    H --> I["调用 change_state: configure"]
    I --> J["调用 get_state 校验 inactive"]
    J --> K["调用 change_state: activate"]
    K --> L["调用 get_state 校验 active"]
    L --> M["建立 bond 心跳监控"]
```

对应的 launch 关系在 [`navigation_launch.py`](../../nav2_bringup/launch/navigation_launch.py) 中可以看到：普通 navigation server components 和 lifecycle manager component 被加载到同一个 `target_container`。

```py
ComposableNode(
    package='nav2_lifecycle_manager',
    plugin='nav2_lifecycle_manager::LifecycleManager',
    name='lifecycle_manager_navigation',
    parameters=[
        {'autostart': autostart, 'node_names': lifecycle_nodes}
    ],
)
```

这里的 `node_names` 就是该 manager 负责管理的 lifecycle node 列表。例如 navigation 组中包含：

```py
lifecycle_nodes = [
    'controller_server',
    'smoother_server',
    'planner_server',
    'route_server',
    'behavior_server',
    'velocity_smoother',
    'collision_monitor',
    'bt_navigator',
    'waypoint_follower',
    'docking_server',
]
```

LifecycleManager 启动时读取 `node_names` 和 `autostart` 参数，然后为每个 node name 创建 `LifecycleServiceClient`。核心代码在 [`nav2_lifecycle_manager/src/lifecycle_manager.cpp`](../../nav2_lifecycle_manager/src/lifecycle_manager.cpp)：

| 位置 | 作用 |
|---|---|
| [`lifecycle_manager.cpp`](../../nav2_lifecycle_manager/src/lifecycle_manager.cpp#L51) | 读取 `node_names` 和 `autostart` |
| [`lifecycle_manager.cpp`](../../nav2_lifecycle_manager/src/lifecycle_manager.cpp#L85) | 初始化 timer，延后创建 clients/services，避免构造期使用 `shared_from_this()` |
| [`lifecycle_manager.cpp`](../../nav2_lifecycle_manager/src/lifecycle_manager.cpp#L191) | 为每个 `node_name` 创建 lifecycle service client |
| [`lifecycle_manager.cpp`](../../nav2_lifecycle_manager/src/lifecycle_manager.cpp#L201) | 创建 `manage_nodes` 和 `is_active` 服务 |
| [`lifecycle_manager.cpp`](../../nav2_lifecycle_manager/src/lifecycle_manager.cpp#L329) | `autostart=True` 时执行 `startup()` |

`LifecycleServiceClient` 调用的服务名由 node name 拼出来，见 [`nav2_util/include/nav2_util/lifecycle_service_client.hpp`](../../nav2_util/include/nav2_util/lifecycle_service_client.hpp#L45)：

```cpp
lifecycle_node_name + "/change_state"
lifecycle_node_name + "/get_state"
```

所以即使两个对象都在同一个 container 进程里，管理链路仍然是：

```text
lifecycle_manager_navigation
  -> /controller_server/change_state
  -> /controller_server/get_state
  -> /planner_server/change_state
  -> /planner_server/get_state
  -> ...
```

如果使用 namespace，例如 `namespace:=robot1`，服务名会落在对应 namespace 下：

```text
/robot1/controller_server/change_state
/robot1/controller_server/get_state
```

### 状态迁移顺序

LifecycleManager 的 `startup()` 做两轮状态迁移：

```mermaid
sequenceDiagram
    participant LM as lifecycle_manager_navigation
    participant CS as controller_server
    participant PS as planner_server
    participant BTN as bt_navigator

    LM->>CS: change_state(CONFIGURE)
    LM->>CS: get_state == inactive
    LM->>PS: change_state(CONFIGURE)
    LM->>PS: get_state == inactive
    LM->>BTN: change_state(CONFIGURE)
    LM->>BTN: get_state == inactive

    LM->>CS: change_state(ACTIVATE)
    LM->>CS: get_state == active
    LM->>CS: bond handshake
    LM->>PS: change_state(ACTIVATE)
    LM->>PS: get_state == active
    LM->>PS: bond handshake
    LM->>BTN: change_state(ACTIVATE)
    LM->>BTN: get_state == active
    LM->>BTN: bond handshake
```

代码上是：

| 操作 | 顺序 |
|---|---|
| `CONFIGURE` | 按 `node_names` 正序 |
| `ACTIVATE` | 按 `node_names` 正序 |
| `DEACTIVATE` | 按 `node_names` 反序 |
| `CLEANUP` | 按 `node_names` 反序 |
| `SHUTDOWN` | 按 `node_names` 反序 |

这个顺序在 [`lifecycle_manager.cpp`](../../nav2_lifecycle_manager/src/lifecycle_manager.cpp#L282) 里实现。`startup()` 先 configure 再 activate，见 [`lifecycle_manager.cpp`](../../nav2_lifecycle_manager/src/lifecycle_manager.cpp#L329)。

每次迁移单个节点时，manager 会先调用 `change_state()`，再调用 `get_state()` 验证目标状态，见 [`lifecycle_manager.cpp`](../../nav2_lifecycle_manager/src/lifecycle_manager.cpp#L260)。

### Bond 心跳监控

Nav2 的 lifecycle server 在 `on_activate()` 中创建 bond，在 `on_deactivate()` 中销毁 bond。例如 controller server：

| 位置 | 作用 |
|---|---|
| [`controller_server.cpp`](../../nav2_controller/src/controller_server.cpp#L257) | `on_activate()` |
| [`controller_server.cpp`](../../nav2_controller/src/controller_server.cpp#L278) | 激活后 `createBond()` |
| [`controller_server.cpp`](../../nav2_controller/src/controller_server.cpp#L284) | `on_deactivate()` |
| [`controller_server.cpp`](../../nav2_controller/src/controller_server.cpp#L310) | 停用时 `destroyBond()` |

`createBond()` 和 `destroyBond()` 来自 Nav2 的 lifecycle node 基类 [`nav2_ros_common/include/nav2_ros_common/lifecycle_node.hpp`](../../nav2_ros_common/include/nav2_ros_common/lifecycle_node.hpp#L325)。

manager 在每个节点激活后也会建立对应 bond 连接，见 [`lifecycle_manager.cpp`](../../nav2_lifecycle_manager/src/lifecycle_manager.cpp#L230)。全部启动成功后，它创建 timer 定期检查 bond，见 [`lifecycle_manager.cpp`](../../nav2_lifecycle_manager/src/lifecycle_manager.cpp#L441) 和 [`lifecycle_manager.cpp`](../../nav2_lifecycle_manager/src/lifecycle_manager.cpp#L494)。

如果某个 managed node 的 bond 断开，manager 会认为该组 server 失联，执行 hard reset，把相关节点整体降下来。若启用了 `attempt_respawn_reconnection`，它会在配置的时间窗口内检查节点是否重新出现，并尝试重新 `startup()`。这段逻辑在 [`lifecycle_manager.cpp`](../../nav2_lifecycle_manager/src/lifecycle_manager.cpp#L494) 和 [`lifecycle_manager.cpp`](../../nav2_lifecycle_manager/src/lifecycle_manager.cpp#L534)。

### 和 component container 生命周期的边界

LifecycleManager 管的是 lifecycle state machine：

```text
unconfigured -> inactive -> active
active -> inactive -> unconfigured -> finalized
```

它不负责把 component 从 `nav2_container` 中 unload。也就是说：

| 行为 | LifecycleManager 是否负责 |
|---|---|
| 调用 `configure` / `activate` / `deactivate` / `cleanup` / `shutdown` | 是 |
| 校验 lifecycle node 当前状态 | 是 |
| 维护 managed nodes 的 bond 心跳 | 是 |
| 创建 `nav2_container` 进程 | 否，由 launch 文件负责 |
| 把 `ComposableNode` load 到 container | 否，由 `LoadComposableNodes` 负责 |
| 从 container unload component | 否 |
| 单个 component 进程级 respawn | 否，composition 模式下没有单节点 OS 进程 |

因此在 composition 模式下，某个 lifecycle transition 失败时，manager 可以报告失败并按逻辑 reset；但如果某个 component 导致整个 container 崩溃，manager 本身通常也在同一个 container 里，整个进程会退出，这和非 composition 模式下单节点进程崩溃后 `respawn` 的模型不同。

## 默认值差异

这里有一个容易混淆的点：不同 launch 文件单独运行时默认值不完全一样。

| Launch 文件 | `use_composition` 默认值 | 说明 |
|---|---:|---|
| [`nav2_bringup/launch/bringup_launch.py`](../../nav2_bringup/launch/bringup_launch.py#L134) | `True` | 完整 bringup 默认使用 composition，并负责启动 `nav2_container` |
| [`nav2_bringup/launch/tb3_simulation_launch.py`](../../nav2_bringup/launch/tb3_simulation_launch.py#L106) | `True` | 仿真入口，传给 `bringup_launch.py` |
| [`nav2_bringup/launch/tb4_simulation_launch.py`](../../nav2_bringup/launch/tb4_simulation_launch.py#L139) | `True` | 仿真入口，传给 `bringup_launch.py` |
| [`nav2_bringup/launch/navigation_launch.py`](../../nav2_bringup/launch/navigation_launch.py#L118) | `False` | 单独运行该子 launch 时默认普通 Node，因为它自己不创建 container |
| [`nav2_bringup/launch/localization_launch.py`](../../nav2_bringup/launch/localization_launch.py#L88) | `False` | 单独运行该子 launch 时默认普通 Node |
| [`nav2_collision_monitor/launch/collision_monitor_node.launch.py`](../../nav2_collision_monitor/launch/collision_monitor_node.launch.py#L66) | `True` | 独立 collision monitor launch 默认 composition；使用时需要确保目标 container 存在 |

## 对 `respawn` 的影响

`use_respawn` 只在非 composition 模式下对普通 `Node` 生效：

```py
Node(
    respawn=use_respawn,
    respawn_delay=2.0,
)
```

composition 模式下，Nav2 节点是 container 内的 component，不是独立 OS 进程，因此这些 `ComposableNode` 描述里没有逐节点 `respawn` 配置。顶层 launch 的参数说明也写明了 `use_respawn` 是在 composition disabled 时应用。

## SLAM 分支

`bringup_launch.py` 会根据 `slam` 和 `use_localization` 决定是否 include [`slam_launch.py`](../../nav2_bringup/launch/slam_launch.py)。

需要注意：

| 情况 | 处理 |
|---|---|
| `slam=True` 且 `use_localization=True` | include `slam_launch.py` |
| `slam=False` 且 `use_localization=True` | include `localization_launch.py` |

`slam_launch.py` 本身不接收 `use_composition`，它按自己的逻辑启动 map saver 和 `slam_toolbox`。

## 总结

`use_composition` 只在 launch 层选择启动策略，不改变 Nav2 节点本身的业务逻辑：

```mermaid
flowchart TD
    A["同一套 Nav2 参数<br/>configured_params"] --> B{"use_composition"}
    B -- False --> C["Node(executable=...)<br/>独立进程<br/>可用 use_respawn"]
    B -- True --> D["ComposableNode(plugin=...)<br/>加载到 nav2_container<br/>共享 container 进程"]
    C --> E["LifecycleManager 管理 lifecycle nodes"]
    D --> E
```

从调试角度看：

| 目标 | 建议 |
|---|---|
| 想看每个节点独立进程、方便单独崩溃恢复 | `use_composition:=False` |
| 想减少进程数量、优化嵌入式资源占用 | `use_composition:=True` |
| 单独运行 `navigation_launch.py` 并设置 `use_composition:=True` | 需要先启动匹配 namespace 的 `nav2_container` |
| 系统测试或问题定位 | 很多测试 launch 会显式设置 `use_composition:=False`，便于隔离和 respawn |
