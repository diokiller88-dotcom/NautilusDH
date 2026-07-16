# lio：激光惯性里程计使用与填充教程

`lio` 提供 LiDAR-Inertial Odometry 的 ROS 2 外壳。节点已经完成 Livox 点云和
IMU 的订阅、缓存和时间配对，但没有实现去畸变、状态估计、点云配准或地图维护。

## 1. 已实现的数据通路

```text
livox/lidar ──▶ 雷达缓存 ─┐
                          ├──▶ MeasurementSynchronizer ──▶ LioAlgorithm::Process()
livox/imu ─────▶ IMU缓存 ─┘                                      │
                                                               ├──▶ Odometry
                                                               └──▶ fused PointCloud2
```

同步器使用每个 Livox 点的 `offset_time` 计算一帧扫描的结束时刻，只有 IMU 数据
覆盖到该时刻后才产生 `LioInput`。算法层不需要自己订阅 ROS 话题。

## 2. 构建和运行

```bash
cd ~/NautilusDH
source /opt/ros/humble/setup.bash
colcon build --symlink-install --packages-up-to lio
source install/setup.bash
```

先启动 Livox 驱动：

```bash
ros2 launch livox_ros_driver2 msg_MID360_launch.py
```

再启动 LIO：

```bash
ros2 launch lio lio.launch.py
```

默认算法未实现时，节点会打印 `algorithm='interface_only'` 和
`not_implemented`，且不会发布假的里程计或融合点云。

## 3. 话题

| 方向 | 默认话题 | 类型 | 含义 |
| --- | --- | --- | --- |
| 输入 | `livox/lidar` | `livox_ros_driver2/msg/CustomMsg` | 含逐点时间偏移的 Livox 扫描 |
| 输入 | `livox/imu` | `sensor_msgs/msg/Imu` | MID360 IMU |
| 输出 | `aft_mapped_to_init` | `nav_msgs/msg/Odometry` | 融合后的里程计 |
| 输出 | `cloud_registered` | `sensor_msgs/msg/PointCloud2` | 配准/融合后的点云 |

输出名称兼容原 Point-LIO 接口，后续 `map` 可以直接订阅 `cloud_registered`。

检查输入：

```bash
ros2 topic info /livox/lidar --verbose
ros2 topic hz /livox/lidar
ros2 topic hz /livox/imu
```

算法完成后检查输出：

```bash
ros2 topic hz /aft_mapped_to_init
ros2 topic hz /cloud_registered
ros2 topic echo /aft_mapped_to_init --once
```

## 4. 参数

参数文件：`config/lio.yaml`。

| 参数 | 默认值 | 说明 |
| --- | --- | --- |
| `input_lidar_topic` | `livox/lidar` | Livox CustomMsg 输入 |
| `input_imu_topic` | `livox/imu` | IMU 输入 |
| `output_odometry_topic` | `aft_mapped_to_init` | 里程计输出 |
| `output_cloud_topic` | `cloud_registered` | 融合点云输出 |
| `odom_frame_id` | `camera_init` | 里程计父坐标系 |
| `base_frame_id` | `aft_mapped` | 里程计子坐标系 |
| `max_imu_buffer_size` | `4000` | 最大 IMU 缓存条数 |
| `max_lidar_buffer_size` | `10` | 最大雷达帧缓存数 |

缓存过小会丢弃旧数据；缓存持续增长或一直没有输出时，应检查传感器时间戳是否单调，
以及 IMU 时间是否能覆盖雷达帧结束时刻。

## 5. 待填充接口

接口定义：`include/lio/lio_algorithm.hpp`。

```cpp
virtual ProcessStatus Process(
  const LioInput & input,
  LioOutput * output) = 0;
```

输入：

```cpp
struct LioInput {
  livox_ros_driver2::msg::CustomMsg::ConstSharedPtr lidar;
  std::vector<sensor_msgs::msg::Imu::ConstSharedPtr> imu_samples;
};
```

输出：

```cpp
struct LioOutput {
  nav_msgs::msg::Odometry odometry;
  sensor_msgs::msg::PointCloud2 fused_cloud;
};
```

状态含义：

- `kSuccess`：两个输出均有效，节点将发布；
- `kNotImplemented`：占位状态；
- `kInvalidInput`：输入为空、时间不合法等；
- `kFailure`：算法运行失败，当前帧不发布结果。

## 6. 推荐填充顺序

### 阶段 1：Livox 点预处理

- 把 `CustomPoint` 转成内部点类型；
- 保留 `offset_time`，其单位为纳秒；
- 删除 NaN/Inf 和明显无效点；
- 明确 LiDAR 到 IMU 的外参；
- 不要在这一步假装所有点同时采样。

### 阶段 2：IMU 初始化和传播

- 检查 IMU 时间严格递增；
- 静止初始化重力方向和零偏；
- 用相邻 IMU 时间差传播姿态、速度和位置；
- 持久保存滤波器状态，不能每帧在 `Process()` 内重新初始化。

### 阶段 3：扫描去畸变

- 根据逐点 `offset_time` 获得点的采样时刻；
- 使用 IMU 传播状态将一帧点云补偿到统一时刻；
- 对时间越界或缺少 IMU 覆盖的帧返回失败，不要强行外推过长时间。

### 阶段 4：点云配准和状态更新

- 建立局部地图或体素索引；
- 查找对应平面/邻域；
- 构造点面残差和雅可比；
- 更新位姿、速度和偏置；
- 对退化、匹配点过少和残差过大的情况显式失败。

### 阶段 5：填写 ROS 输出

成功时至少填写：

```text
odometry.pose.pose
odometry.twist.twist
odometry.pose.covariance（若能估计）
fused_cloud.fields/data/width/height/point_step/row_step
```

节点会在输出头为空时补默认 frame 和雷达时间戳，但算法最好主动填写准确值。点云应
说明是在 `camera_init`、`aft_mapped` 还是其他坐标系下表达，并与
`fused_cloud.header.frame_id` 一致。

## 7. 两种实现接入方式

### 直接实现占位类

修改 `src/lio_algorithm.cpp` 中：

```cpp
ProcessStatus InterfaceOnlyLioAlgorithm::Process(...)
```

适合第一版练习。完成后把类名改成更准确的名称会更清晰。

### 新建实现类（推荐）

新建 `StudentLioAlgorithm : public LioAlgorithm`，并在 `src/main.cpp` 注入：

```cpp
auto algorithm = std::make_shared<lio::StudentLioAlgorithm>();
auto node = std::make_shared<lio::LioNode>(
  rclcpp::NodeOptions{}, algorithm);
rclcpp::spin(node);
```

把新 `.cpp` 加入 `lio_core` 或新增库目标，并在头文件中保存跨帧状态。

## 8. 输出验收约束

- 位姿、速度和四元数必须为有限数；
- 四元数应归一化；
- 输出时间不能倒退；
- `fused_cloud` 不应为空且字段布局合法；
- 静止数据下速度和姿态不应持续发散；
- 输入回放重复运行时结果应基本可重复；
- 算法失败时返回非成功状态，不发布全零“有效”里程计。

## 9. 测试

```bash
colcon test --packages-select lio
colcon test-result --verbose
```

现有测试包括：

- 雷达结束时刻计算；
- IMU 覆盖不足时继续等待；
- 时间戳回退拒绝；
- 占位算法返回 `kNotImplemented`。

填充算法后，原 `test_lio_algorithm.cpp` 中期待 `kNotImplemented` 的断言必须更新。
建议新增：

- 静止 IMU + 简单点云；
- 恒速/恒角速度合成数据；
- 输入点为空、IMU 缺失和时间回退；
- 输出 frame、stamp、四元数和点云字段检查。

## 10. 常见问题

### 驱动有数据，LIO 一直不调用算法

检查 IMU 最新时间是否晚于雷达帧结束时间，以及两个话题是否来自同一时钟。

### 算法返回成功但下游看不到点云

检查 `fused_cloud.data`、`width`、`height`、`point_step` 和 `frame_id`，并确认
订阅话题是 `/cloud_registered`。

### 实现后测试反而失败

占位测试原本要求返回 `NotImplemented`。将其改成小型确定场景，并检查你的实现
返回 `kSuccess` 和有效输出。
