# map：点云占据栅格建图使用与填充教程

`map` 将 PCL 点云交给占据栅格算法，发布标准
`nav_msgs/msg/OccupancyGrid`，并把成功结果保存为 PGM。点云读取、ROS/PCL 转换、
地图校验和 PGM 写盘已经实现；点云如何变成栅格是刻意挖空的教学内容。

## 1. 两种运行模式

### 离线模式

```text
data/pcd/1.pcd ──▶ PCL读取 ──▶ OccupancyGridBuilder::Build()
```

启动：

```bash
ros2 launch map map.launch.py mode:=offline
```

默认读取安装后的 `data/pcd/1.pcd`。`pcd_file` 可以在 `config/map.yaml` 中改成
另一个文件名或绝对路径。

### 在线模式

```text
cloud_registered ──▶ PointCloud2→PCL ──▶ OccupancyGridBuilder::Build()
```

启动：

```bash
ros2 launch map map.launch.py mode:=online
```

在线算法需要自行决定每帧独立建图还是跨帧累积。如果需要维护地图状态，应把状态
保存在 builder 实例成员中，而不是节点回调的局部变量中。

## 2. 输出

算法返回 `kSuccess` 后，节点会：

1. 校验 `width/height/resolution/data.size()`；
2. 使用 Reliable + Transient Local QoS 发布 `/map`；
3. 根据配置将地图保存为二进制 PGM；
4. PGM 图像写入时自动翻转 Y 轴。

话题：

| 方向 | 默认话题 | 类型 |
| --- | --- | --- |
| 输入（在线） | `cloud_registered` | `sensor_msgs/msg/PointCloud2` |
| 输出 | `map` | `nav_msgs/msg/OccupancyGrid` |

PGM 像素约定：

- 占据概率 `>= 65`：黑色 `0`；
- 占据概率 `<= 25`：白色 `254`；
- 其他或 `-1`：灰色 `205`。

## 3. 参数

参数文件：`config/map.yaml`。

| 参数 | 默认值 | 说明 |
| --- | --- | --- |
| `mode` | `offline` | `online` 或 `offline`，launch 参数会覆盖它 |
| `input_cloud_topic` | `cloud_registered` | 在线点云输入 |
| `output_map_topic` | `map` | 标准栅格输出 |
| `pcd_file` | `1.pcd` | 离线 PCD 文件名或绝对路径 |
| `output_pgm_file` | `map.pgm` | PGM 文件名或绝对路径 |
| `save_pgm` | `true` | 成功后是否保存 PGM |
| `frame_id` | `map` | 地图坐标系 |
| `resolution` | `0.05` | 栅格分辨率，米/格 |
| `min_z` | `0.10` | 点云高度下限，米 |
| `max_z` | `1.50` | 点云高度上限，米 |

相对 `pcd_file` 从 `data/pcd` 查找；相对 `output_pgm_file` 写到安装后的
`data/occmap`。确认实际路径：

```bash
echo "$(ros2 pkg prefix data)/share/data/occmap/map.pgm"
```

## 4. 待填充接口

接口：`include/nautilus_map/occupancy_grid_builder.hpp`。

```cpp
virtual BuildStatus Build(
  const PointCloud::ConstPtr & cloud,
  const builtin_interfaces::msg::Time & stamp,
  const OccupancyGridConfig & config,
  nav_msgs::msg::OccupancyGrid * output) = 0;
```

输入 `cloud` 已经是：

```cpp
pcl::PointCloud<pcl::PointXYZ>
```

配置包含：

```cpp
resolution
min_z
max_z
frame_id
```

状态含义：

- `kSuccess`：输出地图完整有效；
- `kNotImplemented`：占位状态；
- `kInvalidInput`：空点云、非法分辨率或高度范围；
- `kFailure`：运行失败，不发布也不写 PGM。

## 5. 推荐填充步骤

### 5.1 过滤点云

- 删除 NaN/Inf；
- 只保留 `min_z <= z <= max_z`；
- 可按 `resolution` 或更小叶大小做体素降采样；
- 过滤后为空时返回 `kInvalidInput` 或 `kFailure`。

### 5.2 计算二维范围

从有效点得到 `min_x/max_x/min_y/max_y`。可增加若干格 padding，随后计算：

```text
width  = ceil((max_x - origin_x) / resolution) + 1
height = ceil((max_y - origin_y) / resolution) + 1
```

必须限制最大宽高和总格数，避免异常点导致分配数 GB 内存。

### 5.3 世界坐标转栅格

无旋转地图的基本形式：

```text
gx = floor((x - origin_x) / resolution)
gy = floor((y - origin_y) / resolution)
index = gy * width + gx
```

每次写入前检查 `0 <= gx < width` 和 `0 <= gy < height`。

### 5.4 定义空闲和占据

至少明确一种一致策略：

- 简化静态地图：初始化为空闲 `0`，点落入的格设为占据 `100`；
- 传感器模型：初始化未知 `-1`，沿传感器到测量点做 ray casting 更新空闲，终点
  更新占据；
- 多帧概率地图：维护 log-odds，达到阈值后转换到 `0..100`。

不要把未观测空间直接当成空闲，除非课程明确采用简化模型。

### 5.5 填写标准 OccupancyGrid

成功前必须填写：

```cpp
output->header.stamp = stamp;
output->header.frame_id = config.frame_id;
output->info.map_load_time = stamp;
output->info.resolution = config.resolution;
output->info.width = width;
output->info.height = height;
output->info.origin.position.x = origin_x;
output->info.origin.position.y = origin_y;
output->info.origin.orientation.w = 1.0;
output->data = occupancy;
```

并保证：

```text
data.size() == width * height
所有格值处于 [-1, 100]
```

## 6. 接入学生实现

入门方式是填写 `src/occupancy_grid_builder.cpp` 中的
`InterfaceOnlyOccupancyGridBuilder::Build()`。

推荐方式是新建：

```cpp
class StudentOccupancyGridBuilder : public OccupancyGridBuilder { ... };
```

并在 `src/main.cpp` 注入：

```cpp
auto builder = std::make_shared<nautilus_map::StudentOccupancyGridBuilder>();
auto node = std::make_shared<nautilus_map::MapNode>(
  rclcpp::NodeOptions{}, builder);
rclcpp::spin(node);
```

若新增 `.cpp`，需要加入 `map_core` 或新建并链接算法库。

## 7. 运行和检查

```bash
ros2 launch map map.launch.py mode:=offline
```

在另一个已 source 的终端检查：

```bash
ros2 topic echo /map --once
```

查看地图元数据：

```bash
ros2 topic echo /map --once --field info
```

在 RViz 中：

1. Fixed Frame 设为 `map`；
2. 添加 `Map`；
3. Topic 选择 `/map`。

检查 PGM：

```bash
file "$(ros2 pkg prefix data)/share/data/occmap/map.pgm"
```

## 8. 与 planner 的契约

`planner` 从 PGM 恢复占据值，但 PGM 不含分辨率和原点。完成建图后，必须把以下值
同步到 `planner/config/planner.yaml`：

```text
resolution
origin_x
origin_y
origin_yaw
frame_id
```

否则 RViz 点击的世界坐标和搜索使用的格坐标会错位。

## 9. 测试

```bash
colcon test --packages-select data map
colcon test-result --verbose
```

已有测试覆盖：

- 实际 `1.pcd` 的 PCL 加载；
- `PointCloud2` 转换辅助接口；
- PGM 二进制写入、颜色映射和 Y 轴翻转；
- 占位 builder 返回 `kNotImplemented`。

实现后修改 `test_occupancy_grid_builder.cpp`，至少加入：

- 四周有已知边界的小型合成点云；
- 高度过滤；
- 负坐标和原点；
- 空点云与异常大范围；
- `width * height == data.size()`；
- PGM 写入后再由 `planner` 读回，栅格值一致。

## 10. 常见问题

### 日志显示加载 PCD 成功，但没有 `/map` 数据

若同时显示 `builder='interface_only'` 或 `not_implemented`，说明输入层正常，核心
栅格算法尚未接入。

### 生成的地图上下颠倒

`OccupancyGrid` 原点在左下，PGM 第一行在左上。`pgm_writer` 已负责写盘翻转；算法
只需按 ROS 栅格顺序填写 `data`，不要再手动翻转一次。

### PCL 报 `libusb_set_option`

主机 MVS 相机 SDK 的旧 `libusb` 与 PCL IO 冲突。使用提供的
`map.launch.py`，它会只为地图子进程过滤 `/opt/MVS/lib/64` 和 `/opt/MVS/lib/32`。
