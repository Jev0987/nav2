# follow_point.xml 行为树详细分析

## 1. 行为树结构概览

```xml
<PipelineSequence>
  ├─ ControllerSelector (选择控制器)
  ├─ PlannerSelector (选择规划器)
  ├─ RateController (1Hz 频率控制)
  │   └─ Sequence
  │       ├─ GoalUpdater (动态目标更新)
  │       │   └─ ComputePathToPose (计算路径)
  │       └─ TruncatePath (截断路径到1米)
  └─ KeepRunningUntilFailure
      └─ FollowPath (跟随路径)
```

## 2. 节点详细分析

### 2.1 PipelineSequence（流水线序列）

**文件位置**: `nav2_behavior_tree/plugins/control/pipeline_sequence.cpp`

**核心逻辑**:

```cpp
BT::NodeStatus PipelineSequence::tick()
{
  for (std::size_t i = 0; i < children_nodes_.size(); ++i) {
    auto status = children_nodes_[i]->executeTick();
    switch (status) {
      case BT::NodeStatus::FAILURE:
        ControlNode::haltChildren();
        return status;  // 任何子节点失败，整个序列失败
      case BT::NodeStatus::RUNNING:
        if (i >= last_child_ticked_) {
          last_child_ticked_ = i;
          return status;  // 返回 RUNNING，下次会重新执行所有子节点
        }
        break;
      case BT::NodeStatus::SUCCESS:
        // 继续执行下一个子节点
        break;
    }
  }
  return BT::NodeStatus::SUCCESS;
}
```

**关键特性**:
- **并行执行**: 所有子节点在每次 tick 时都会被执行
- **流水线特性**: 即使前面的节点返回 RUNNING，后面的节点也会继续执行
- **失败传播**: 任何子节点失败，整个序列立即失败

**在 follow_point.xml 中的作用**:
- 允许路径规划（RateController 分支）和路径跟随（FollowPath）并行执行
- 当规划器在计算新路径时，控制器可以继续跟随当前路径

### 2.2 GoalUpdater（目标更新器）

**文件位置**: `nav2_behavior_tree/plugins/decorator/goal_updater_node.cpp`

**核心逻辑**:

```cpp
BT::NodeStatus GoalUpdater::tick()
{
  // 1. 获取输入目标
  getInput("input_goal", goal);
  
  // 2. 处理回调（检查是否有新目标发布）
  callback_group_executor_.spin_all(std::chrono::milliseconds(49));
  
  // 3. 如果有新目标且时间戳更新，使用新目标
  if (last_goal_received_set_) {
    if (last_goal_received_time >= goal_time) {
      setOutput("output_goal", last_goal_received_);  // 使用新目标
    } else {
      setOutput("output_goal", goal);  // 使用原始目标
    }
  } else {
    setOutput("output_goal", goal);  // 没有新目标，使用原始目标
  }
  
  // 4. 执行子节点（ComputePathToPose）
  return child_node_->executeTick();
}
```

**订阅机制**:

```cpp
void GoalUpdater::createROSInterfaces()
{
  // 订阅 goal_update 话题
  goal_sub_ = node_->create_subscription<geometry_msgs::msg::PoseStamped>(
    "goal_update",  // 默认话题名
    std::bind(&GoalUpdater::callback_updated_goal, this, _1),
    nav2::qos::StandardTopicQoS(),
    callback_group_);
}

void GoalUpdater::callback_updated_goal(const geometry_msgs::msg::PoseStamped::SharedPtr msg)
{
  last_goal_received_ = *msg;
  last_goal_received_set_ = true;
}
```

**关键特性**:
- **动态订阅**: 订阅 `goal_update` 话题接收实时更新的目标
- **时间戳比较**: 只接受时间戳更新的目标，避免使用过期目标
- **装饰器模式**: 作为装饰器节点，包装 ComputePathToPose，在子节点执行前更新目标

**在 follow_point.xml 中的作用**:
- 允许外部通过发布 `goal_update` 话题动态更新导航目标
- 实现"跟随点"的核心功能

### 2.3 ComputePathToPose（计算路径到目标）

**文件位置**: `nav2_behavior_tree/plugins/action/compute_path_to_pose_action.cpp`

**核心逻辑**:

```cpp
void ComputePathToPoseAction::on_tick()
{
  // 从 Blackboard 获取目标
  getInput("goal", goal_.goal);
  getInput("planner_id", goal_.planner_id);
  
  // 发送 Action 请求到规划器服务器
  // (实际发送在 BtActionNode 基类中处理)
}

BT::NodeStatus ComputePathToPoseAction::on_success()
{
  // 规划成功，将路径输出到 Blackboard
  setOutput("path", result_.result->path);
  setOutput("error_code_id", ActionResult::NONE);
  return BT::NodeStatus::SUCCESS;
}
```

**继承关系**:
- 继承自 `BtActionNode<nav2_msgs::action::ComputePathToPose>`
- 使用 ROS2 Action 客户端与规划器服务器通信

**关键特性**:
- **异步执行**: 通过 ROS2 Action 异步调用规划器
- **状态管理**: 返回 RUNNING 直到规划完成
- **错误处理**: 规划失败时返回 FAILURE 并设置错误码

**在 follow_point.xml 中的作用**:
- 根据更新后的目标计算完整路径
- 输出路径到 Blackboard 供后续节点使用

### 2.4 TruncatePath（截断路径）

**文件位置**: `nav2_behavior_tree/plugins/action/truncate_path_action.cpp`

**核心逻辑**:

```cpp
BT::NodeStatus TruncatePath::tick()
{
  getInput("distance", distance_);  // 默认 1.0 米
  getInput("input_path", input_path);
  
  geometry_msgs::msg::PoseStamped final_pose = input_path.poses.back();
  
  // 从路径末尾向前移除点，直到剩余部分距离目标 >= distance_
  while (distance_to_goal < distance_ && input_path.poses.size() > 2) {
    input_path.poses.pop_back();
    distance_to_goal = euclidean_distance(
      input_path.poses.back(), final_pose);
  }
  
  // 计算最后一个点的朝向（指向目标）
  double final_angle = atan2(dy, dx);
  input_path.poses.back().pose.orientation = 
    nav2_util::geometry_utils::orientationAroundZAxis(final_angle);
  
  setOutput("output_path", input_path);
  return BT::NodeStatus::SUCCESS;
}
```

**关键特性**:
- **距离截断**: 从路径末尾移除点，直到剩余路径距离目标 >= 指定距离
- **方向调整**: 调整最后一个点的朝向，使其指向目标
- **保持最小长度**: 确保路径至少保留 2 个点

**在 follow_point.xml 中的作用**:
- 将完整路径截断到距离目标 1.0 米的位置
- 实现"保持安全距离"的功能，避免机器人过于接近目标

### 2.5 RateController（频率控制器）

**文件位置**: `nav2_behavior_tree/plugins/decorator/rate_controller.cpp`

**核心逻辑**:

```cpp
BT::NodeStatus RateController::tick()
{
  // 计算周期（1.0 / hz = 1.0 秒）
  period_ = 1.0 / hz;
  
  auto elapsed = now - start_;
  auto seconds = std::chrono::duration_cast<float_seconds>(elapsed);
  
  // 在以下情况执行子节点：
  // 1. 第一次执行
  // 2. 子节点正在运行
  // 3. 周期已到
  if (first_time_ || 
      (child_node_->status() == BT::NodeStatus::RUNNING) ||
      seconds.count() >= period_)
  {
    const BT::NodeStatus child_state = child_node_->executeTick();
    
    if (child_state == BT::NodeStatus::SUCCESS) {
      start_ = std::chrono::high_resolution_clock::now();  // 重置计时器
    }
    
    return child_state;
  }
  
  return status();  // 周期未到，返回当前状态
}
```

**关键特性**:
- **频率控制**: 以指定频率（1Hz = 每秒一次）执行子节点
- **运行中持续执行**: 如果子节点返回 RUNNING，会持续执行直到完成
- **成功重置**: 子节点成功时重置计时器

**在 follow_point.xml 中的作用**:
- 以 1Hz 频率触发路径规划流程
- 确保路径定期更新，适应动态目标

### 2.6 FollowPath（跟随路径）

**文件位置**: `nav2_behavior_tree/plugins/action/follow_path_action.cpp`

**核心逻辑**:

```cpp
void FollowPathAction::on_tick()
{
  getInput("path", goal_.path);
  getInput("controller_id", goal_.controller_id);
  // 发送 Action 请求到控制器服务器
}

void FollowPathAction::on_wait_for_result(std::shared_ptr<const Action::Feedback> feedback)
{
  // 检查路径是否更新
  nav_msgs::msg::Path new_path;
  getInput("path", new_path);
  
  if (goal_.path != new_path && new_path != nav_msgs::msg::Path()) {
    goal_.path = new_path;
    goal_updated_ = true;  // 标记目标已更新，会重新发送
  }
}
```

**关键特性**:
- **动态路径更新**: 在执行过程中可以检测路径更新并重新发送
- **异步执行**: 通过 ROS2 Action 异步调用控制器
- **持续运行**: 在 KeepRunningUntilFailure 包装下持续运行

**在 follow_point.xml 中的作用**:
- 跟随截断后的路径
- 持续运行直到失败（KeepRunningUntilFailure）

## 3. 数据流分析

### 3.1 Blackboard 数据流

```
goal (输入)
  ↓
GoalUpdater
  ↓ (订阅 goal_update 话题更新)
updated_goal
  ↓
ComputePathToPose
  ↓
path (完整路径)
  ↓
TruncatePath
  ↓
truncated_path (距离目标1米的路径)
  ↓
FollowPath
```

### 3.2 执行流程

```mermaid
sequenceDiagram
    participant User as 用户/话题
    participant PS as PipelineSequence
    participant RC as RateController
    participant GU as GoalUpdater
    participant CP as ComputePathToPose
    participant TP as TruncatePath
    participant FP as FollowPath

    Note over PS: 每次 tick 执行所有子节点
    
    PS->>RC: executeTick() (1Hz)
    RC->>GU: executeTick()
    GU->>User: spin_all() 检查新目标
    alt 有新目标
        User-->>GU: goal_update 话题
        GU->>GU: 更新 output_goal
    end
    GU->>CP: executeTick()
    CP->>CP: 发送 Action 请求
    CP-->>GU: RUNNING/SUCCESS
    GU-->>RC: 返回状态
    RC-->>PS: 返回状态
    
    alt CP 返回 SUCCESS
        PS->>TP: executeTick()
        TP->>TP: 截断路径
        TP-->>PS: SUCCESS
    end
    
    PS->>FP: executeTick()
    FP->>FP: 发送 Action 请求
    FP-->>PS: RUNNING
    
    Note over PS: 返回 RUNNING，下次继续执行
```

## 4. 关键机制说明

### 4.1 PipelineSequence 的并行特性

**为什么需要 PipelineSequence？**

在传统的 Sequence 中，节点按顺序执行，只有前一个节点成功才会执行下一个。但在导航场景中：

1. **路径规划**需要时间（可能几百毫秒）
2. **路径跟随**需要持续运行
3. 我们希望：规划新路径的同时，控制器继续跟随当前路径

**PipelineSequence 的解决方案**:

```cpp
// 每次 tick 都会执行所有子节点
for (std::size_t i = 0; i < children_nodes_.size(); ++i) {
  auto status = children_nodes_[i]->executeTick();
  // 即使前面的节点返回 RUNNING，后面的节点也会执行
}
```

这样，即使 `RateController` 分支返回 RUNNING（正在规划），`FollowPath` 也会继续执行（跟随当前路径）。

### 4.2 动态目标更新机制

**GoalUpdater 的工作流程**:

1. **订阅话题**: 创建订阅者监听 `goal_update` 话题
2. **回调处理**: 在 `tick()` 中调用 `spin_all()` 处理回调
3. **时间戳比较**: 只接受时间戳更新的目标
4. **输出更新**: 将更新后的目标输出到 Blackboard

**使用示例**:

```cpp
// 外部代码可以发布新目标
auto publisher = node->create_publisher<geometry_msgs::msg::PoseStamped>("goal_update", 10);
geometry_msgs::msg::PoseStamped new_goal;
new_goal.header.stamp = node->now();
new_goal.pose.position.x = 5.0;
new_goal.pose.position.y = 3.0;
publisher->publish(new_goal);
```

### 4.3 路径截断算法

**TruncatePath 的截断逻辑**:

```cpp
// 从路径末尾向前移除点
while (distance_to_goal < distance_ && input_path.poses.size() > 2) {
  input_path.poses.pop_back();
  distance_to_goal = euclidean_distance(
    input_path.poses.back(), final_pose);
}
```

**示例**:
- 原始路径: [A, B, C, D, E, Goal]
- 目标距离: 1.0 米
- 假设 D 到 Goal 的距离是 0.8 米，E 到 Goal 的距离是 1.2 米
- 截断后: [A, B, C, D, E]（E 距离 Goal 1.2 米 > 1.0 米）

### 4.4 KeepRunningUntilFailure

**标准行为树节点**（来自 BehaviorTree.CPP 库）

**作用**: 让子节点持续运行，即使返回 SUCCESS 也会继续运行，直到返回 FAILURE

**在 follow_point.xml 中的作用**:
- `FollowPath` 即使到达路径终点也会继续运行
- 等待新的路径更新（通过 PipelineSequence 的并行特性）
- 实现"持续跟随"的功能

## 5. 完整执行示例

### 场景：跟随移动目标

**时间线**:

```
T=0.0s: 初始目标 (5.0, 3.0)
  ├─ GoalUpdater: 使用初始目标
  ├─ ComputePathToPose: 计算路径 [A→B→C→D→(5.0,3.0)]
  ├─ TruncatePath: 截断到 [A→B→C→D] (距离目标1米)
  └─ FollowPath: 开始跟随路径

T=0.5s: 目标更新到 (6.0, 4.0)
  ├─ GoalUpdater: 检测到新目标，更新
  ├─ ComputePathToPose: 计算新路径 [D→E→F→(6.0,4.0)]
  ├─ TruncatePath: 截断到 [D→E→F] (距离目标1米)
  └─ FollowPath: 检测到路径更新，切换到新路径

T=1.0s: RateController 触发（1Hz）
  ├─ GoalUpdater: 检查是否有新目标（无）
  ├─ ComputePathToPose: 重新规划（目标未变，可能返回相同路径）
  ├─ TruncatePath: 重新截断
  └─ FollowPath: 继续跟随

T=1.5s: 目标再次更新到 (7.0, 5.0)
  └─ 重复上述流程...
```

## 6. 关键设计决策

### 6.1 为什么使用 1Hz 的 RateController？

- **平衡响应性和性能**: 
  - 太频繁（如 10Hz）会浪费计算资源
  - 太慢（如 0.1Hz）响应不够及时
  - 1Hz 是合理的折中

### 6.2 为什么截断到 1 米？

- **安全距离**: 避免机器人过于接近目标
- **动态适应**: 如果目标移动，机器人可以快速调整
- **可配置**: 可以通过修改 XML 中的 `distance` 参数调整

### 6.3 为什么使用 KeepRunningUntilFailure？

- **持续运行**: 实现"跟随"而非"到达"的行为
- **动态更新**: 允许路径在运行时更新
- **失败处理**: 只有在路径跟随失败时才停止

## 7. 使用建议

### 7.1 适用场景

- ✅ 跟随移动目标（人、车辆等）
- ✅ 保持安全距离的跟随
- ✅ 需要持续运行的任务

### 7.2 不适用场景

- ❌ 精确到达固定目标（应使用 `navigate_to_pose`）
- ❌ 需要恢复机制的场景（此行为树无恢复逻辑）
- ❌ 需要到达目标后停止的场景

### 7.3 配置参数

```xml
<!-- 调整重新规划频率 -->
<RateController hz="2.0">  <!-- 改为 2Hz -->

<!-- 调整安全距离 -->
<TruncatePath distance="2.0">  <!-- 改为 2 米 -->
```

## 8. 总结

`follow_point.xml` 实现了一个**动态目标跟随系统**，核心特点：

1. **动态目标更新**: 通过 GoalUpdater 订阅话题接收实时目标
2. **并行执行**: PipelineSequence 允许规划和控制并行
3. **安全距离**: TruncatePath 保持与目标的距离
4. **持续运行**: KeepRunningUntilFailure 实现持续跟随

这个设计非常适合需要跟随移动目标的场景，如人机跟随、车队跟随等应用。

