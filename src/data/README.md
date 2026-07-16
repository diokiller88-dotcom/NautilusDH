# data：公共数据与自定义消息教程

`data` 是 NautilusDH 的资源包，用于集中存放先验点云、生成的占据地图，以及未来
需要增加的自定义 ROS 2 消息。这个包不运行节点，也不包含导航算法。

## 1. 目录结构

```text
data/
├── pcd/
│   └── 1.pcd          # 先验全局点云
├── occmap/
│   └── README.md      # PGM 输出目录说明
├── msg/
│   └── README.md      # 自定义消息预留目录
├── test/
│   └── test_data_layout.py
├── CMakeLists.txt
└── package.xml
```

构建后资源安装到：

```bash
echo "$(ros2 pkg prefix data)/share/data"
```

其他包通过 `ament_index` 查找这个安装路径，不依赖某个用户的绝对主目录。

## 2. PCD 使用方法

当前 `pcd/1.pcd` 是从原工程迁移的先验地图。以下包会默认读取它：

- `map` 离线模式：点云生成占据栅格；
- `location` 在线/离线模式：作为全局先验点云。

增加新 PCD 时直接放入 `pcd/`：

```text
src/data/pcd/teaching_room.pcd
```

重新构建并指定文件名：

```bash
colcon build --symlink-install --packages-select data
source install/setup.bash
```

`map.launch.py` 当前只把 `mode` 暴露为 launch 参数。选择新 PCD 最简单的方法是修改
`src/map/config/map.yaml` 中的 `pcd_file`；也可以直接运行节点并覆盖参数：

```bash
ros2 run map map_node --ros-args \
  --params-file "$(ros2 pkg prefix map)/share/map/config/map.yaml" \
  -p mode:=offline \
  -p pcd_file:=teaching_room.pcd
```

`pcd_file` 也可以是绝对路径。

## 3. occmap 使用方法

`map` 包算法成功后，默认把二进制 PGM 写入安装空间：

```bash
echo "$(ros2 pkg prefix data)/share/data/occmap/map.pgm"
```

这个 PGM 随后由 `planner` 读取。PGM 只保存像素，不保存以下地图元数据：

- 分辨率；
- 世界坐标原点；
- 原点航向角；
- 坐标系名称。

因此必须在 `planner/config/planner.yaml` 中保存与建图时一致的元数据。

如果希望地图成为源码数据的一部分，生成后将其复制回：

```text
src/data/occmap/map.pgm
```

然后重新构建 `data`。不要假设删除 `build/install` 后运行时生成的文件仍然存在。

## 4. 如何增加自定义消息

当前没有定义自定义消息，`msg/` 只是接口占位。建议优先使用 ROS 官方消息；只有
多个模块确实需要同一个新数据契约时才增加自定义消息。

### 4.1 添加只含基础类型的消息

例如创建 `msg/AlgorithmStatus.msg`：

```text
bool valid
string module
string backend
string detail
float64 processing_time_ms
```

然后在 `CMakeLists.txt` 中加入：

```cmake
set(data_message_files
  "msg/AlgorithmStatus.msg"
)
```

重新构建：

```bash
colcon build --symlink-install --packages-select data
source install/setup.bash
ros2 interface show data/msg/AlgorithmStatus
```

### 4.2 消息引用标准消息

若消息包含：

```text
std_msgs/Header header
geometry_msgs/Pose pose
```

需要同时完成三处修改。

在 `CMakeLists.txt` 中查找依赖：

```cmake
find_package(std_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
```

生成接口时声明依赖：

```cmake
rosidl_generate_interfaces(${PROJECT_NAME}
  ${data_message_files}
  DEPENDENCIES std_msgs geometry_msgs
)
```

在 `package.xml` 中增加：

```xml
<depend>std_msgs</depend>
<depend>geometry_msgs</depend>
```

## 5. 消息设计约束

- 带传感器或状态时间的消息应包含 `std_msgs/Header`；
- 坐标数据必须说明 `frame_id`；
- 不要同时在多个消息中复制地图、位姿和路径定义，优先复用官方消息；
- 不要把大点云改成自定义数组，优先使用 `sensor_msgs/PointCloud2`；
- 新字段应写明单位，例如米、弧度、秒；
- 表示失败时应有明确 `valid/status`，不要用全零数据暗示失败。

## 6. 测试

```bash
colcon test --packages-select data
colcon test-result --verbose
```

现有测试会检查：

- 安装后的 `pcd/1.pcd` 存在且具有合法 PCD 头；
- `occmap/` 已安装；
- `msg/` 预留目录已安装。

增加消息后，建议新增测试检查 `rosidl` 生成结果或编写一个最小发布/订阅测试。

## 7. 完成标准

- 新资源能通过安装路径读取，而不是写死 `/home/用户名/...`；
- 新消息能用 `ros2 interface show` 查看；
- 使用该消息的包在 `package.xml` 和 `CMakeLists.txt` 中声明依赖；
- 清空 `build/install/log` 后仍能重新构建并找到资源。
