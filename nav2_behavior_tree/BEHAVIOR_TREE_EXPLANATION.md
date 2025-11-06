# Nav2 行为树使用详解

## 1. 整体架构

Nav2 使用行为树（Behavior Tree）来实现灵活的导航逻辑。行为树是一种用于控制机器人行为的决策树结构，它比传统的状态机更加灵活和可扩展。

### 1.1 架构层次

```
┌─────────────────────────────────────────────────────────┐
│               ROS2 Action Client (用户)                  │
│          (发送 NavigateToPose 等导航请求)                 │
└────────────────────┬────────────────────────────────────┘
                     │
┌────────────────────▼────────────────────────────────────┐
│            BtNavigator (导航器)                          │
│    - 继承自 BehaviorTreeNavigator                       │
│    - 管理导航生命周期                                   │
└────────────────────┬────────────────────────────────────┘
                     │
┌────────────────────▼────────────────────────────────────┐
│         BtActionServer (行为树动作服务器)                │
│    - 创建和管理 BehaviorTreeEngine                       │
│    - 处理 Action 请求和响应                              │
│    - 加载和执行 XML 行为树                               │
└────────────────────┬────────────────────────────────────┘
                     │
┌────────────────────▼────────────────────────────────────┐
│        BehaviorTreeEngine (行为树引擎)                  │
│    - 加载插件库                                         │
│    - 解析 XML 文件                                      │
│    - 创建行为树实例                                     │
│    - 执行行为树 (tickOnce)                              │
└────────────────────┬────────────────────────────────────┘
                     │
┌────────────────────▼────────────────────────────────────┐
│         BT::BehaviorTreeFactory (工厂)                   │
│    - 注册节点类型                                       │
│    - 从 XML 创建节点实例                                │
└────────────────────┬────────────────────────────────────┘
                     │
┌────────────────────▼────────────────────────────────────┐
│            BT Nodes (行为树节点)                         │
│    - Action Nodes (动作节点)                             │
│    - Condition Nodes (条件节点)                          │
│    - Control Nodes (控制节点)                            │
│    - Decorator Nodes (装饰器节点)                        │
└─────────────────────────────────────────────────────────┘
```

## 2. 核心组件详解

### 2.1 BehaviorTreeEngine

**职责**：行为树引擎，负责创建、加载和执行行为树。

**关键方法**：

```cpp
// 构造函数：加载插件库
BehaviorTreeEngine(plugin_libraries, node);

// 从文件创建树
BT::Tree createTreeFromFile(file_path, blackboard);

// 执行行为树
BtStatus run(tree, onLoop, cancelRequested, loopTimeout);
```

**执行流程**：

```49:87:nav2_behavior_tree/src/behavior_tree_engine.cpp
BtStatus
BehaviorTreeEngine::run(
  BT::Tree * tree,
  std::function<void()> onLoop,
  std::function<bool()> cancelRequested,
  std::chrono::milliseconds loopTimeout)
{
  nav2_behavior_tree::LoopRate loopRate(loopTimeout, tree);
  BT::NodeStatus result = BT::NodeStatus::RUNNING;

  // Loop until something happens with ROS or the node completes
  try {
    while (rclcpp::ok() && result == BT::NodeStatus::RUNNING) {
      if (cancelRequested()) {
        tree->haltTree();
        return BtStatus::CANCELED;
      }

      result = tree->tickOnce();

      onLoop();

      if (!loopRate.sleep()) {
        RCLCPP_DEBUG_THROTTLE(
          rclcpp::get_logger("BehaviorTreeEngine"),
          *clock_, 1000,
          "Behavior Tree tick rate %0.2f was exceeded!",
          1.0 / (loopRate.period().count() * 1.0e-9));
      }
    }
  } catch (const std::exception & ex) {
    RCLCPP_ERROR(
      rclcpp::get_logger("BehaviorTreeEngine"),
      "Behavior tree threw exception: %s. Exiting with failure.", ex.what());
    return BtStatus::FAILED;
  }

  return (result == BT::NodeStatus::SUCCESS) ? BtStatus::SUCCEEDED : BtStatus::FAILED;
}
```

### 2.2 BtActionServer

**职责**：连接 ROS2 Action 和行为树引擎，管理行为树的加载和执行。

**关键步骤**：

1. **配置阶段 (on_configure)**：
   - 创建 BehaviorTreeEngine
   - 创建 Blackboard（黑板）
   - 在 Blackboard 中存储共享数据

```189:200:nav2_behavior_tree/include/nav2_behavior_tree/bt_action_server_impl.hpp
  // Create the blackboard that will be shared by all of the nodes in the tree
  blackboard_ = BT::Blackboard::create();

  // Put items on the blackboard
  blackboard_->set<nav2::LifecycleNode::SharedPtr>("node", client_node_);  // NOLINT
  blackboard_->set<std::chrono::milliseconds>("server_timeout", default_server_timeout_);  // NOLINT
  blackboard_->set<std::chrono::milliseconds>("bt_loop_duration", bt_loop_duration_);  // NOLINT
  blackboard_->set<std::chrono::milliseconds>(
    "wait_for_service_timeout",
    wait_for_service_timeout_);
```

2. **激活阶段 (on_activate)**：
   - 加载行为树 XML 文件

3. **执行回调 (executeCallback)**：
   - 运行行为树直到完成、失败或取消

```326:360:nav2_behavior_tree/include/nav2_behavior_tree/bt_action_server_impl.hpp
template<class ActionT, class NodeT>
void BtActionServer<ActionT, NodeT>::executeCallback()
{
  if (!on_goal_received_callback_(action_server_->get_current_goal())) {
    // Give server an opportunity to populate the result message
    // if the goal is not accepted
    auto result = std::make_shared<typename ActionT::Result>();
    populateErrorCode(result);
    action_server_->terminate_current(result);
    cleanErrorCodes();
    return;
  }

  auto is_canceling = [&]() {
      if (action_server_ == nullptr) {
        RCLCPP_DEBUG(logger_, "Action server unavailable. Canceling.");
        return true;
      }
      if (!action_server_->is_server_active()) {
        RCLCPP_DEBUG(logger_, "Action server is inactive. Canceling.");
        return true;
      }
      return action_server_->is_cancel_requested();
    };

  auto on_loop = [&]() {
      if (action_server_->is_preempt_requested() && on_preempt_callback_) {
        on_preempt_callback_(action_server_->get_pending_goal());
      }
      topic_logger_->flush();
      on_loop_callback_();
    };

  // Execute the BT that was previously created in the configure step
  nav2_behavior_tree::BtStatus rc = bt_->run(&tree_, on_loop, is_canceling, bt_loop_duration_);
```

### 2.3 Blackboard（黑板）

**作用**：行为树节点之间共享数据的存储空间。

**存储的常用数据**：
- `node`: ROS2 节点指针
- `tf_buffer`: TF 变换缓冲区
- `goal`: 导航目标
- `path`: 规划路径
- `selected_planner`: 选中的规划器
- `selected_controller`: 选中的控制器
- `error_code`: 错误码
- `odom_smoother`: 里程计平滑器

## 3. 节点类型

### 3.1 Action Nodes（动作节点）

执行具体动作的节点，通常对应 ROS2 Action 客户端。

**常见动作节点**：
- `ComputePathToPose`: 计算路径到目标位置
- `FollowPath`: 跟随路径
- `BackUp`: 后退
- `Spin`: 旋转
- `Wait`: 等待
- `ClearEntireCostmap`: 清除代价地图

**示例**：

```cpp
// 定义动作节点
class ComputePathToPoseAction : public BtActionNode<nav2_msgs::action::ComputePathToPose>
{
  // 实现 tick() 方法
  BT::NodeStatus tick() override;
};
```

### 3.2 Condition Nodes（条件节点）

检查条件，返回 SUCCESS 或 FAILURE。

**常见条件节点**：
- `GoalReached`: 是否到达目标
- `IsStuck`: 是否卡住
- `GoalUpdated`: 目标是否更新
- `TimeExpired`: 是否超时
- `DistanceTraveled`: 是否行驶了指定距离

### 3.3 Control Nodes（控制节点）

控制子节点的执行顺序和逻辑。

**常见控制节点**：
- `Sequence`: 顺序执行，所有子节点成功才成功
- `Fallback`: 顺序执行，任一子节点成功就成功
- `Parallel`: 并行执行
- `ReactiveSequence`: 响应式序列
- `ReactiveFallback`: 响应式回退
- `PipelineSequence`: 流水线序列（用于规划+控制）
- `RecoveryNode`: 恢复节点（失败时重试）
- `RoundRobin`: 轮询执行

### 3.4 Decorator Nodes（装饰器节点）

修改子节点行为的节点。

**常见装饰器节点**：
- `RateController`: 控制执行频率
- `DistanceController`: 基于距离控制执行
- `SpeedController`: 基于速度控制执行
- `GoalUpdater`: 更新目标
- `SingleTrigger`: 单次触发

## 4. 执行流程

### 4.1 完整执行流程

```mermaid
graph TD
    A[用户发送导航目标] --> B[BtActionServer::executeCallback]
    B --> C[加载行为树 XML]
    C --> D[创建 BT::Tree 实例]
    D --> E[BehaviorTreeEngine::run]
    E --> F{循环执行}
    F --> G[tree->tickOnce]
    G --> H[从根节点开始执行]
    H --> I{节点状态}
    I -->|RUNNING| F
    I -->|SUCCESS| J[返回成功]
    I -->|FAILURE| K[执行恢复逻辑]
    K --> L{重试次数}
    L -->|未超限| F
    L -->|超限| M[返回失败]
    J --> N[发送 Action 结果]
    M --> N
    
    style A fill:#4a90e2,stroke:#2c5aa0,color:#fff
    style E fill:#7b68ee,stroke:#483d8b,color:#fff
    style G fill:#50c878,stroke:#2d8659,color:#fff
    style N fill:#ff6b6b,stroke:#c92a2a,color:#fff
```

### 4.2 节点执行状态

行为树节点有三种状态：

1. **SUCCESS**: 节点成功完成
2. **FAILURE**: 节点执行失败
3. **RUNNING**: 节点正在执行中（异步动作）

### 4.3 tickOnce 执行机制

```mermaid
graph LR
    A[tickOnce 调用] --> B[从根节点开始]
    B --> C{节点类型}
    C -->|Control Node| D[根据逻辑执行子节点]
    C -->|Action Node| E[执行动作]
    C -->|Condition Node| F[检查条件]
    D --> G[返回状态]
    E --> G
    F --> G
    G --> H{状态}
    H -->|RUNNING| I[继续运行]
    H -->|SUCCESS/FAILURE| J[向上传播]
    
    style A fill:#4a90e2,stroke:#2c5aa0,color:#fff
    style E fill:#50c878,stroke:#2d8659,color:#fff
    style F fill:#ffa500,stroke:#cc7700,color:#fff
```

## 5. 实际示例解析

### 5.1 导航行为树示例

以 `navigate_to_pose_w_replanning_and_recovery.xml` 为例：

```xml
<RecoveryNode number_of_retries="6" name="NavigateRecovery">
  <PipelineSequence name="NavigateWithReplanning">
    <!-- 选择控制器和规划器 -->
    <ControllerSelector .../>
    <PlannerSelector .../>
    
    <!-- 以 1Hz 频率重新规划路径 -->
    <RateController hz="1.0">
      <RecoveryNode number_of_retries="1" name="ComputePathToPose">
        <ComputePathToPose .../>
        <Sequence>
          <WouldAPlannerRecoveryHelp .../>
          <ClearEntireCostmap .../>
        </Sequence>
      </RecoveryNode>
    </RateController>
    
    <!-- 跟随路径 -->
    <RecoveryNode number_of_retries="1" name="FollowPath">
      <FollowPath .../>
      <Sequence>
        <WouldAControllerRecoveryHelp .../>
        <ClearEntireCostmap .../>
      </Sequence>
    </RecoveryNode>
  </PipelineSequence>
  
  <!-- 恢复行为 -->
  <Sequence>
    <Fallback>
      <WouldAControllerRecoveryHelp .../>
      <WouldAPlannerRecoveryHelp .../>
    </Fallback>
    <ReactiveFallback name="RecoveryFallback">
      <GoalUpdated/>
      <RoundRobin name="RecoveryActions">
        <Sequence name="ClearingActions">
          <ClearEntireCostmap .../>
          <ClearEntireCostmap .../>
        </Sequence>
        <Spin .../>
        <Wait .../>
        <BackUp .../>
      </RoundRobin>
    </ReactiveFallback>
  </Sequence>
</RecoveryNode>
```

### 5.2 执行逻辑解析

1. **外层 RecoveryNode**: 最多重试 6 次
2. **PipelineSequence**: 流水线执行，规划和控制可以并行
3. **RateController**: 1Hz 频率重新规划路径
4. **内层 RecoveryNode**: 规划失败时清除代价地图重试
5. **恢复行为**: 如果主流程失败，执行恢复动作（清除代价地图、旋转、等待、后退）

### 5.3 节点执行顺序

```
NavigateRecovery (RecoveryNode)
├─ NavigateWithReplanning (PipelineSequence)
│  ├─ ControllerSelector (选择控制器)
│  ├─ PlannerSelector (选择规划器)
│  ├─ RateController (1Hz 频率)
│  │  └─ ComputePathToPose (RecoveryNode)
│  │     ├─ ComputePathToPose (计算路径)
│  │     └─ Recovery (规划失败时清除代价地图)
│  └─ FollowPath (RecoveryNode)
│     ├─ FollowPath (跟随路径)
│     └─ Recovery (控制失败时清除代价地图)
└─ RecoveryActions (恢复行为)
   └─ RoundRobin (轮询执行恢复动作)
      ├─ ClearCostmaps (清除代价地图)
      ├─ Spin (旋转)
      ├─ Wait (等待)
      └─ BackUp (后退)
```

## 6. 配置和使用

### 6.1 XML 文件配置

行为树以 XML 格式定义，存储在 `nav2_bt_navigator/behavior_trees/` 目录下。

### 6.2 参数配置

在 ROS2 参数文件中配置：

```yaml
bt_navigator:
  ros__parameters:
    default_bt_loop_duration: 10  # 行为树循环周期（毫秒）
    default_server_timeout: 20     # 服务器超时时间（秒）
    enable_groot_monitoring: true  # 启用 Groot 监控
    groot_zmq_publisher_port: 1666 # Groot 发布端口
    groot_zmq_server_port: 1667    # Groot 服务器端口
    plugin_lib_names:              # 插件库列表
      - nav2_compute_path_to_pose_action_bt_node
      - nav2_follow_path_action_bt_node
      # ... 其他插件
    default_nav_to_pose_bt_xml: "navigate_to_pose_w_replanning_and_recovery.xml"
```

### 6.3 自定义行为树

1. 创建 XML 文件
2. 放置在 `behavior_trees` 目录
3. 通过参数或 Action Goal 指定使用

## 7. 总结

Nav2 的行为树系统提供了：

1. **灵活性**: 通过 XML 配置轻松修改导航逻辑
2. **可扩展性**: 易于添加新的节点类型
3. **可维护性**: 清晰的节点结构和执行流程
4. **可调试性**: 支持 Groot 可视化工具

行为树使得导航逻辑不再是硬编码的状态机，而是可以通过配置文件灵活调整的决策树，这大大提高了系统的适应性和可维护性。

