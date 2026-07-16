# location：在线/离线定位使用与填充教程

`location` 使用先验 PCD 和一帧局部雷达点云估计机器人在 `map` 中的位姿。包已经
实现先验 PCD 加载、Livox 点转换、离线表面采样、人工偏移、ROS 输出和 RViz
可视化；粗定位、ICP/GICP 等定位算法刻意留空。

## 1. 两种模式的语义

### 离线模式

```text
RViz /initialpose = 参考/实际位姿（红色）
        │
        ├──▶ 从先验 PCD 采样局部可见表面点云
        └──▶ 加人工偏移 = 初始猜测（橙色）
                              │
                              ▼
                   LocationAlgorithm::Locate()
                              │
                              ▼
                    最终估计（绿色，仅成功时）
```

启动：

```bash
ros2 launch location location.launch.py mode:=offline rviz:=true
```

使用 RViz **2D Pose Estimate** 选择参考位置和朝向。离线模式适合教学，因为算法
看不到 `reference_pose`，但测试者可以用它计算定位误差。

### 在线模式

```text
data/pcd/1.pcd = 全局先验
livox/lidar = 当前局部扫描
/initialpose = 初始猜测（可随时更新）
```

启动驱动和定位：

```bash
ros2 launch livox_ros_driver2 msg_MID360_launch.py
ros2 launch location location.launch.py mode:=online rviz:=true
```

在线模式不会发布参考/真值位姿。`/initialpose` 直接表示算法初值，而不是地面真值。

## 2. 离线表面采样已经实现什么

表面采样参考原 `new_naw/relocation` 测试方式：

1. 以 RViz 指定位姿为中心，选择一定半径和高度范围的先验点；
2. 按方位角和高度分桶；
3. 每个桶记录最近深度；
4. 保留最近深度加 `thickness` 范围内的表面点；
5. 使用参考 yaw 把点从 `map` 转到传感器局部坐标。

这部分是测试数据生成器，不是定位算法。定位算法只接收生成后的局部查询点云。

## 3. 构建和运行

```bash
cd ~/NautilusDH
source /opt/ros/humble/setup.bash
colcon build --symlink-install --packages-up-to location
source install/setup.bash
```

离线：

```bash
ros2 launch location location.launch.py mode:=offline rviz:=true
```

在线：

```bash
ros2 launch location location.launch.py mode:=online rviz:=true
```

不启动 RViz：

```bash
ros2 launch location location.launch.py mode:=offline rviz:=false
```

## 4. 话题与可视化

| 方向 | 话题 | 类型 | 含义 |
| --- | --- | --- | --- |
| 输入 | `/initialpose` | `geometry_msgs/msg/PoseWithCovarianceStamped` | 离线真值或在线初值 |
| 输入（在线） | `livox/lidar` | `livox_ros_driver2/msg/CustomMsg` | 实时局部扫描 |
| 输出 | `location/prior_map` | `sensor_msgs/msg/PointCloud2` | 灰色先验 PCD |
| 输出 | `location/query_cloud` | `sensor_msgs/msg/PointCloud2` | 放在初值处的橙色查询点云 |
| 输出 | `location/aligned_cloud` | `sensor_msgs/msg/PointCloud2` | 放在终值处的绿色点云 |
| 输出 | `location/initial_pose` | `geometry_msgs/msg/PoseStamped` | 初始/偏移位姿 |
| 输出（离线） | `location/reference_pose` | `geometry_msgs/msg/PoseStamped` | 参考/实际位姿 |
| 输出（成功） | `location/final_pose` | `geometry_msgs/msg/PoseStamped` | 算法最终估计 |
| 输出 | `location/markers` | `visualization_msgs/msg/MarkerArray` | 位姿箭头与文字 |

颜色约定：

- 橙色：初始猜测；
- 红色：离线参考/实际位姿；
- 绿色：算法最终结果。

默认算法不会伪造绿色结果。

## 5. 参数

参数文件：`config/location.yaml`。

### 公共参数

| 参数 | 默认值 | 说明 |
| --- | --- | --- |
| `mode` | `offline` | `online` 或 `offline` |
| `pcd_file` | `1.pcd` | `data/pcd` 下文件名或绝对路径 |
| `frame_id` | `map` | 全局先验和位姿 frame |
| `sensor_frame_id` | `livox_frame` | 传感器局部 frame 说明 |
| `livox_topic` | `livox/lidar` | 在线原始扫描 |
| `initial_pose_topic` | `/initialpose` | RViz 位姿输入 |

### 在线初值

`initial_x/y/z/yaw` 是启动时的在线默认猜测，之后可由 `/initialpose` 覆盖。

### 离线人工偏移

```yaml
manual_offset_x: 0.5
manual_offset_y: -0.8
manual_offset_yaw: 0.0
```

偏移沿 `map` 坐标轴直接相加，`manual_offset_yaw` 单位为弧度。它不是沿机器人本体
朝向旋转后的局部偏移。

### 表面采样

| 参数 | 默认值 | 说明 |
| --- | --- | --- |
| `sampling.max_distance` | `10.0` | 采样半径，米 |
| `sampling.min_z` | `0.2` | 高度下限，米 |
| `sampling.max_z` | `2.5` | 高度上限，米 |
| `sampling.thickness` | `0.2` | 最近表面后允许厚度，米 |
| `sampling.yaw_bins` | `720` | 方位角桶数 |
| `sampling.z_bins` | `50` | 高度桶数 |

桶数越大表面模拟越细，但内存和计算开销越高。

## 6. 待填充接口

接口：`include/nautilus_location/location_algorithm.hpp`。

```cpp
virtual LocationStatus Locate(
  const LocationRequest & request,
  LocationResult * output) = 0;
```

输入契约：

```cpp
struct LocationRequest {
  PointCloud::ConstPtr prior_map;   // map 坐标系全局点云
  PointCloud::ConstPtr query_cloud; // 传感器局部坐标点云
  geometry_msgs::msg::PoseStamped initial_pose; // map 中的初值
};
```

输出：

```cpp
struct LocationResult {
  geometry_msgs::msg::PoseStamped final_pose; // map 中最终传感器位姿
};
```

状态含义：

- `kSuccess`：最终位姿有效；
- `kNotImplemented`：占位状态；
- `kInvalidInput`：空地图、空扫描、非法初值；
- `kNoMatch`：输入合法但没有可信匹配；
- `kFailure`：算法内部失败。

## 7. 推荐填充顺序

### 阶段 1：仅做已知初值的精配准

先实现 ICP 或 GICP：

- 使用 `initial_pose` 把局部查询点变换到 `map`；
- 从先验地图裁剪初值附近的目标子图；
- 建立最近邻；
- 求解位姿增量；
- 设置最大迭代次数、距离阈值和收敛阈值；
- 匹配点过少或误差过大时返回 `kNoMatch`。

先在离线模式使用小偏移验证，避免一开始同时处理全局粗定位。

### 阶段 2：增加质量判断

至少统计：

- 有效对应点数和比例；
- 最终均方误差；
- 位姿增量大小；
- Hessian/协方差是否退化；
- 迭代是否收敛。

不要仅因为迭代结束就返回成功。

### 阶段 3：增加粗定位

如果初值可能很差，再增加 IRIS、Scan Context、特征数据库或多初值搜索：

1. 从查询点云生成描述子；
2. 在历史关键帧中检索若干候选；
3. 为候选构造初始姿态；
4. 分别进行精配准；
5. 根据匹配质量和候选间分离度选择最终结果。

### 阶段 4：在线连续定位

- 保存上一帧成功位姿；
- 可用速度模型预测下一帧初值；
- 连续失败时回退到人工初值或触发粗定位；
- 时间戳倒退时重置状态；
- 不要把离线 `reference_pose` 用进真实算法。

## 8. 填写输出

成功时必须填写：

```cpp
output->final_pose.header.frame_id = "map";
output->final_pose.header.stamp = ...;
output->final_pose.pose.position = ...;
output->final_pose.pose.orientation = normalized_quaternion;
return LocationStatus::kSuccess;
```

位置、四元数必须为有限数，四元数必须归一化。节点随后会发布最终位姿、把查询点云
放到最终位姿处显示，并添加绿色标记。

## 9. 接入学生实现

简单方式：填写 `src/location_algorithm.cpp` 中
`InterfaceOnlyLocationAlgorithm::Locate()`。

推荐方式：新建 `StudentLocationAlgorithm : public LocationAlgorithm`，在
`src/main.cpp` 注入：

```cpp
auto algorithm = std::make_shared<nautilus_location::StudentLocationAlgorithm>();
auto node = std::make_shared<nautilus_location::LocationNode>(
  rclcpp::NodeOptions{}, algorithm);
rclcpp::spin(node);
```

把新增源文件加入 `location_core`。描述子数据库、KD-tree 和跨帧状态都应保存在算法
对象成员中，避免每帧重新构建。

## 10. 离线验收方法

离线模式已发布参考位姿与最终位姿，可以计算：

```text
position_error = hypot(final.x - reference.x, final.y - reference.y)
yaw_error = abs(normalize(final.yaw - reference.yaw))
```

建议分阶段设定测试：

- 偏移 `(0.1, 0.1, 2°)`；
- 偏移 `(0.5, -0.8, 10°)`；
- 稀疏点云；
- 对称场景；
- 参考点靠近地图边界；
- 无法匹配时必须拒绝结果。

## 11. 测试

```bash
colcon test --packages-select location
colcon test-result --verbose
```

已有测试覆盖：

- 实际先验 PCD 加载；
- Livox 有限点转换；
- 方位/高度最近表面提取；
- 局部点云按位姿变换到 map；
- 人工平移和航向偏移；
- 占位算法返回 `kNotImplemented`。

实现后修改 `test_location_algorithm.cpp`，加入可解析的合成刚体变换点云，并测试
成功误差、空输入、无匹配和异常初值。

## 12. 常见问题

### 能看到红色和橙色，但没有绿色

若日志显示 `algorithm='interface_only'` 或 `not_implemented`，说明输入和可视化正常，
定位算法尚未接入。

### 离线采样点云为空

检查 RViz 点击位置是否在先验地图范围内，并调整 `max_distance/min_z/max_z`。

### 在线点云位置明显不对

`query_cloud` 输入是 Livox 局部坐标。算法返回的应是传感器在 `map` 下的位姿；如果
返回的是底盘位姿，还需要显式处理 LiDAR 到底盘的外参。

### PCL 报 `libusb_set_option`

使用提供的 `location.launch.py`。它会只为 location 子进程过滤 MVS 旧版
`libusb` 路径，不影响相机 SDK 的全局环境。
