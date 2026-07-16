# planner：路径规划使用与填充教程

`planner` 读取 `map` 包生成的 PGM，将其恢复为标准
`nav_msgs/msg/OccupancyGrid`，接收 RViz 给定的起点和终点，并把算法成功结果发布为
`nav_msgs/msg/Path`。PGM 解析和 ROS 接口已经实现，路径搜索算法刻意留空。

## 1. 数据流程

```text
data/occmap/map.pgm ──▶ PGM解析 ──▶ /map (OccupancyGrid)
                                         │
/initialpose（起点）─────────────────────┤
/goal_pose（终点）───────────────────────┤
                                         ▼
                              PathPlanner::Plan()
                                         │
                                         ▼
                              /planner/path (Path)
```

只有地图、起点、终点都存在且 frame 一致时才调用规划接口。

## 2. 构建和运行

确保 `map.pgm` 已经生成：

```bash
ls "$(ros2 pkg prefix data)/share/data/occmap/map.pgm"
```

启动：

```bash
ros2 launch planner planner.launch.py
```

使用其他地图：

```bash
ros2 launch planner planner.launch.py map_file:=/absolute/path/to/map.pgm
```

默认文件不存在时，节点会报告错误但保持存活。生成地图后需要重新启动节点加载文件。

## 3. RViz 操作

启动 RViz：

```bash
rviz2
```

配置：

1. Fixed Frame 设为 `map`；
2. 添加 `Map`，Topic 设为 `/map`；
3. 添加 `Path`，Topic 设为 `/planner/path`；
4. 用 **2D Pose Estimate** 指定起点 `/initialpose`；
5. 用 **2D Goal Pose** 指定终点 `/goal_pose`。

起点和终点可以任意点击，但算法必须判断它们是否位于地图内部、是否落在障碍格、
是否可达。节点不会替算法修改非法起终点。

## 4. 话题

| 方向 | 默认话题 | 类型 | 说明 |
| --- | --- | --- | --- |
| 输入 | `/initialpose` | `geometry_msgs/msg/PoseWithCovarianceStamped` | RViz 起点 |
| 输入 | `/goal_pose` | `geometry_msgs/msg/PoseStamped` | RViz 终点 |
| 输出 | `/map` | `nav_msgs/msg/OccupancyGrid` | 从 PGM 恢复的地图 |
| 输出 | `/planner/path` | `nav_msgs/msg/Path` | 算法最终路径 |

地图和路径发布器使用 Transient Local QoS，新启动的 RViz 也能收到最近一次成功结果。

## 5. PGM 转地图规则

PGM 读取器已经支持 `P5` 二进制和 `P2` ASCII 格式，并跳过 `#` 注释。

默认像素转换：

- `pixel <= 65` → 占据 `100`；
- `pixel >= 250` → 空闲 `0`；
- 中间灰度 → 未知 `-1`。

读取时会把 PGM 左上原点翻转回 OccupancyGrid 左下原点。

> PGM 不保存地图物理元数据。`planner.yaml` 的分辨率和原点必须与生成 PGM 的
> `map` 算法一致，否则点击坐标会映射到错误栅格。

## 6. 参数

参数文件：`config/planner.yaml`。

| 参数 | 默认值 | 说明 |
| --- | --- | --- |
| `map_file` | `map.pgm` | `data/occmap` 下文件名或绝对路径 |
| `resolution` | `0.05` | 米/格 |
| `origin_x` | `0.0` | 地图左下角世界 X |
| `origin_y` | `0.0` | 地图左下角世界 Y |
| `origin_yaw` | `0.0` | 地图栅格相对世界的旋转，弧度 |
| `frame_id` | `map` | 地图坐标系 |
| `map_topic` | `map` | 地图输出 |
| `path_topic` | `planner/path` | 路径输出 |
| `initial_pose_topic` | `/initialpose` | RViz 起点 |
| `goal_topic` | `/goal_pose` | RViz 终点 |

## 7. 待填充接口

接口：`include/nautilus_planner/path_planner.hpp`。

```cpp
virtual PlanStatus Plan(
  const PlanRequest & request,
  nav_msgs::msg::Path * output) = 0;
```

请求包含完整副本：

```cpp
struct PlanRequest {
  nav_msgs::msg::OccupancyGrid map;
  geometry_msgs::msg::PoseStamped start;
  geometry_msgs::msg::PoseStamped goal;
};
```

状态含义：

- `kSuccess`：返回非空、有限的路径；
- `kNotImplemented`：占位状态；
- `kInvalidInput`：地图、frame、起终点非法；
- `kNoPath`：输入合法但不可达；
- `kFailure`：算法内部异常。

`kNoPath` 和 `kInvalidInput` 不应混用，这有助于测试和 UI 给出正确提示。

## 8. 推荐填充步骤

### 8.1 世界坐标转栅格

若 `origin_yaw == 0`：

```text
gx = floor((world_x - origin_x) / resolution)
gy = floor((world_y - origin_y) / resolution)
```

若原点有旋转，应先用原点姿态的逆变换把世界点转换到地图局部坐标，再除以分辨率。

检查：

```text
0 <= gx < width
0 <= gy < height
```

### 8.2 定义可通行格

建议第一版采用：

```text
data[index] == 0 才可通行
```

未知格 `-1` 默认不可通行。后续可参数化允许未知空间。若机器人有半径，应先对障碍
做膨胀，不能只规划质点路径。

### 8.3 搜索

可按课程顺序实现：

1. 四邻域 Dijkstra；
2. 八邻域 A*；
3. JPS 或其他加速方法；
4. 路径剪枝和平滑。

搜索需要保存：

- 每格最优代价；
- 父节点；
- open/closed 状态；
- 起点到邻居的实际代价；
- 启发函数。

对角移动时应阻止“穿墙角”，即两个相邻正交格被占据时不能从其夹角斜穿。

### 8.4 重建路径

从终点沿父节点回溯到起点，再反转。格中心转世界坐标的无旋转形式：

```text
x = origin_x + (gx + 0.5) * resolution
y = origin_y + (gy + 0.5) * resolution
```

有 `origin_yaw` 时再施加原点正向旋转和平移。

### 8.5 填写 nav_msgs/Path

至少保证：

```cpp
output->header.frame_id = request.map.header.frame_id;
output->header.stamp = ...;
output->poses[i].header = output->header;
output->poses[i].pose.position = ...;
```

每个路径点都应填写 `orientation`。可以根据相邻点方向设置 yaw；最后一点可继承目标
姿态。不能留下全零四元数，单位四元数应至少设置 `w = 1.0`。

只有完成全部输出后才返回 `kSuccess`。

## 9. 接入学生实现

简单方式：填写 `src/path_planner.cpp` 中
`InterfaceOnlyPathPlanner::Plan()`。

推荐方式：新建 `StudentPathPlanner : public PathPlanner`，然后在 `src/main.cpp`
注入：

```cpp
auto planner = std::make_shared<nautilus_planner::StudentPathPlanner>();
auto node = std::make_shared<nautilus_planner::PlannerNode>(
  rclcpp::NodeOptions{}, planner);
rclcpp::spin(node);
```

把新增源文件加入 `planner_core`。

## 10. 输出验收

- 路径非空；
- 第一点接近输入起点，最后一点接近输入终点；
- 所有点使用 `map` frame；
- 坐标和四元数为有限数；
- 每个路径段不穿越占据或未知格；
- 同一地图和起终点重复运行得到确定结果；
- 无路径时返回 `kNoPath`，不发布旧路径冒充新结果。

## 11. 测试

```bash
colcon test --packages-select planner
colcon test-result --verbose
```

已有测试覆盖：

- P5/P2 PGM 读取；
- 注释、像素阈值和 Y 轴恢复；
- 缺失地图拒绝；
- 占位 planner 返回 `kNotImplemented`。

实现后修改 `test_path_planner.cpp`，建议增加以下小地图：

- 全空 `5×5`；
- 中间单墙但有出口；
- 完全阻断；
- 起点或终点在障碍内；
- 负原点、非零分辨率；
- 起点等于终点；
- 对角墙角不能穿越。

## 12. 常见问题

### 地图显示正常，但点击后路径偏移

优先检查 `resolution/origin_x/origin_y/origin_yaw` 是否与 PGM 生成时一致。

### 收到起终点但没有路径

日志如果显示 `planner='interface_only'` 或 `not_implemented`，说明节点和 RViz 通信
正常，路径算法尚未接入。

### RViz 发布的 frame 不对

将 RViz Fixed Frame 设置为 `map`，并确认 `/initialpose`、`/goal_pose` 的
`header.frame_id` 与地图一致。
