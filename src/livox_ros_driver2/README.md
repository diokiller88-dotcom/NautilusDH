# Livox ROS Driver 2

## NautilusDH 教学工程使用说明

本包是 NautilusDH 的传感器基础设施包，负责把 MID360 数据发布为 ROS 2 话题。
它包含预编译 Livox SDK2、驱动源码、自定义消息、配置和 launch。LIO、在线定位等
教学包依赖它，但核心课程通常不要求修改厂商通信代码。

### 1. 在 NautilusDH 中构建

```bash
cd ~/NautilusDH
source /opt/ros/humble/setup.bash
colcon build --symlink-install --packages-select livox_ros_driver2
source install/setup.bash
```

本仓库已经内置 `Livox-SDK2` 的 x86_64 和 aarch64 动态库，不需要另行克隆 SDK。

### 2. 配置 MID360 网络

配置文件：

```text
src/livox_ros_driver2/config/MID360_config.json
```

当前默认值：

| 项目 | 地址 |
| --- | --- |
| 上位机网卡 `host_net_info` | `192.168.8.50` |
| MID360 `lidar_configs.ip` | `192.168.8.69` |

运行前保证：

- 上位机有线网卡与 `host_net_info` 在同一网段；
- 雷达实际 IP 与 `lidar_configs.ip` 相同；
- 配置中的 point/imu 端口未被占用；
- 防火墙没有阻止 UDP 数据；
- 修改的是源码配置后已经重新构建，或直接修改当前安装空间对应配置。

检查网卡和连通性：

```bash
ip address
ping 192.168.8.69
```

### 3. 启动

NautilusDH 推荐使用：

```bash
ros2 launch livox_ros_driver2 msg_MID360_launch.py
```

这个内部修改版的 `msg_MID360_launch.py` 使用 `xfer_format = 4`，会同时发布
Livox CustomMsg 和 PointCloud2，便于算法和 RViz 使用。

默认话题：

| 话题 | 类型 | 下游用途 |
| --- | --- | --- |
| `/livox/lidar` | `livox_ros_driver2/msg/CustomMsg` | `lio`、`location` 在线模式 |
| `/livox/lidar/pointcloud` | `sensor_msgs/msg/PointCloud2` | RViz/通用工具 |
| `/livox/imu` | `sensor_msgs/msg/Imu` | `lio` |

检查：

```bash
ros2 topic list -t
ros2 topic hz /livox/lidar
ros2 topic hz /livox/imu
ros2 topic echo /livox/imu --once
```

在 RViz 查看点云：

1. Fixed Frame 设为 `livox_frame`；
2. 添加 `PointCloud2`；
3. Topic 选择 `/livox/lidar/pointcloud`。

### 4. 与教学包的接口约定

- `lio` 必须订阅 CustomMsg，因为其中 `offset_time` 用于逐点时间补偿；
- `location` 在线模式同样订阅 CustomMsg，但当前只转换 XYZ，精定位算法可按需使用
  反射率、tag、line 和逐点时间；
- 不要把 `/livox/lidar/pointcloud` 和 `/cloud_registered` 混淆：前者是雷达原始
  PointCloud2，后者是 LIO 算法输出的配准点云；
- 驱动 `frame_id` 默认是 `livox_frame`，外参和机器人坐标系转换应由上层算法明确处理。

### 5. 本包是否需要“填充算法”

本包没有刻意挖空的教学接口。推荐保持消息和话题兼容，只在以下场景修改：

- 更换雷达 IP 或上位机 IP；
- 调整 `publish_freq`；
- 多雷达时设置 `multi_topic`；
- 确认理解协议后增加诊断、时间同步或设备管理。

不要为了完成 LIO 或定位算法直接删除、修改 `CustomMsg.offset_time`，否则逐点去畸变
无法正确实现。驱动修改后至少验证消息频率、时间戳单调性、点数和 IMU 单位。

### 6. 常见问题

#### 能 ping 通但没有点云

检查 `MID360_config.json` 中所有 `host_net_info` IP 是否都是本机雷达网卡地址，
并检查 point/imu UDP 端口。

#### 有 PointCloud2，但没有 CustomMsg

确认启动的是 `msg_MID360_launch.py`，且其中 `xfer_format = 4`。其他 RViz launch
可能只发布一种格式。

#### 修改配置后仍使用旧 IP

重新构建并重新 source：

```bash
colcon build --symlink-install --packages-select livox_ros_driver2
source install/setup.bash
```

#### 下游提示时间回退

检查系统时间、雷达时间同步和 rosbag 是否循环播放。时间戳回退时 LIO 同步器会拒绝
该数据，以避免将不同时间段的测量混合。

---

以下为驱动原有说明。

Livox ROS Driver 2 is the 2nd-generation driver package used to connect LiDAR products produced by Livox, applicable for ROS2 (foxy or humble recommended).

## ATTENTION

本仓库为深圳北理莫斯科大学北极熊战队内部修改版，非原版 livox_ros_driver2 。

相较于原版，修改了消息发布机制和 ```MID360_config.json``` 的 ip

```ros2 launch msg_MID360_launch.py``` 时会同时发布 ```CustomMsg``` 和 ```PointCloud2``` 两种类型消息。

 **Topic name**           | **Type**                        | **Note**
:------------------------:|:-------------------------------:|:--------------:
 /livox/lidar             | livox_ros_driver2/msg/CustomMsg | mid360 自定义消息类型
 /livox/lidar/pointcloud | sensor_msgs/msg/PointCloud2     | ROS2 点云消息格式
 /livox/imu               | sensor_msgs/msg/Imu             | mid360 机内 imu

本功能包已内置预编译的 Livox SDK2，无需再次克隆编译安装。

## 1. Preparation

  **Note :**
  As a debugging tool, Livox ROS Driver is not recommended for mass production but limited to test scenarios. You should optimize the code based on the original source to meet your various needs.

### 1.1 OS requirements

* Ubuntu 22.04 for ROS2 Humble;

  **Tips:**

  Colcon is a build tool used in ROS2.

  How to install colcon: [Colcon installation instructions](https://docs.ros.org/en/foxy/Tutorials/Beginner-Client-Libraries/Colcon-Tutorial.html)

### 1.2 Install ROS2 Humble

For ROS2 Humble installation, please refer to:
[ROS Humble installation instructions](https://docs.ros.org/en/humble/Installation/Ubuntu-Install-Debians.html)

Desktop-Full installation is recommend.

## 2. Build & Run Livox ROS Driver 2

### 2.1 Clone Livox ROS Driver 2 source code

```shell
git clone https://github.com/SMBU-PolarBear-Robotics-Team/livox_ros_driver2.git
```

  **Note :**

  Be sure to clone the source code in a '[work_space]/src/' folder (as shown above), otherwise compilation errors will occur due to the compilation tool restriction.

### 2.2 Build & install the Livox-SDK2

  **Note :**

  Please follow the guidance of installation in the [Livox-SDK2/README.md](https://github.com/Livox-SDK/Livox-SDK2/blob/master/README.md)

### 2.3 Build the Livox ROS Driver 2

### For ROS2 Humble

```shell
colcon build --symlink-install
```

### 2.4 Run Livox ROS Driver 2

```shell
source install/setup.sh
ros2 launch livox_ros_driver2 [launch file]
```

in which,  

* **[launch file]** : is the ROS2 launch file you want to use; the 'launch_ROS2' folder contains several launch samples for your reference.

A rviz launch example for HAP LiDAR would be:

```shell
ros2 launch livox_ros_driver2 rviz_HAP_launch.py
```

## 3. Launch file and livox_ros_driver2 internal parameter configuration instructions

### 3.1 Launch file configuration instructions

Launch files of ROS are in the "ws_livox/src/livox_ros_driver2/launch_ROS1" directory and launch files of ROS2 are in the "ws_livox/src/livox_ros_driver2/launch_ROS2" directory. Different launch files have different configuration parameter values and are used in different scenarios:

| launch file name          | Description                                                  |
| ------------------------- | ------------------------------------------------------------ |
| rviz_HAP.launch   | Connect to HAP LiDAR device<br>Publish pointcloud2 format  data<br>Autoload rviz |
| msg_HAP.launch     | Connect to HAP LiDAR device<br>Publish livox customized pointcloud data|
| rviz_MID360.launch        | Connect to MID360 LiDAR device<br>Publish pointcloud2 format data <br>Autoload rviz|
| msg_MID360.launch          | Connect to MID360 LiDAR device<br>Publish livox customized pointcloud data |
| rviz_mixed.launch    | Connect to HAP and MID360 LiDAR device<br>Publish pointcloud2 format data <br>Autoload rviz|
| msg_mixed.launch      | Connect to HAP and MID360 LiDAR device<br>Publish livox customized pointcloud data |

### 3.2 Livox ros driver 2 internal main parameter configuration instructions

All internal parameters of Livox_ros_driver2 are in the launch file. Below are detailed descriptions of the three commonly used parameters :

| Parameter    | Detailed description                                         | Default |
| ------------ | ------------------------------------------------------------ | ------- |
| publish_freq | Set the frequency of point cloud publish <br>Floating-point data type, recommended values 5.0, 10.0, 20.0, 50.0, etc. The maximum publish frequency is 100.0 Hz.| 10.0    |
| multi_topic  | If the LiDAR device has an independent topic to publish pointcloud data<br>0 -- All LiDAR devices use the same topic to publish pointcloud data<br>1 -- Each LiDAR device has its own topic to publish point cloud data | 0       |
| xfer_format  | Set pointcloud format<br>0 -- Livox pointcloud2(PointXYZRTLT) pointcloud format<br>1 -- Livox customized pointcloud format<br>2 -- Standard pointcloud2 (pcl :: PointXYZI) pointcloud format in the PCL library (just for ROS) | 0       |

  **Note :**

  Other parameters not mentioned in this table are not suggested to be changed unless fully understood.

&ensp;&ensp;&ensp;&ensp;***Livox_ros_driver2 pointcloud data detailed description :***

1. Livox pointcloud2 (PointXYZRTLT) point cloud format, as follows :

    ```c
    float32 x               # X axis, unit:m
    float32 y               # Y axis, unit:m
    float32 z               # Z axis, unit:m
    float32 intensity       # the value is reflectivity, 0.0~255.0
    uint8   tag             # livox tag
    uint8   line            # laser number in lidar
    float64 timestamp       # Timestamp of point
    ```

      **Note :**

      The number of points in the frame may be different, but each point provides a timestamp.

2. Livox customized data package format, as follows :

    ```c
    std_msgs/Header header     # ROS standard message header
    uint64          timebase   # The time of first point
    uint32          point_num  # Total number of pointclouds
    uint8           lidar_id   # Lidar device id number
    uint8[3]        rsvd       # Reserved use
    CustomPoint[]   points     # Pointcloud data
    ```

    &ensp;&ensp;&ensp;&ensp;Customized Point Cloud (CustomPoint) format in the above customized data package :

    ```c
    uint32  offset_time     # offset time relative to the base time
    float32 x               # X axis, unit:m
    float32 y               # Y axis, unit:m
    float32 z               # Z axis, unit:m
    uint8   reflectivity    # reflectivity, 0~255
    uint8   tag             # livox tag
    uint8   line            # laser number in lidar
    ```

3. The standard pointcloud2 (pcl :: PointXYZI) format in the PCL library (only ROS can publish):

&ensp;&ensp;&ensp;&ensp;Please refer to the pcl :: PointXYZI data structure in the point_types.hpp file of the PCL library.

## 4. LiDAR config

LiDAR Configurations (such as ip, port, data type... etc.) can be set via a json-style config file. Config files for single HAP, Mid360 and mixed-LiDARs are in the "config" folder. The parameter naming *'user_config_path'* in launch files indicates such json file path.

1. Follow is a configuration example for HAP LiDAR (located in config/HAP_config.json):

    ```json
    {
      "lidar_summary_info" : {
        "lidar_type": 8  # protocol type index, please don't revise this value
      },
      "HAP": {
        "device_type" : "HAP",
        "lidar_ipaddr": "",
        "lidar_net_info" : {
          "cmd_data_port": 56000,  # command port
          "push_msg_port": 0,
          "point_data_port": 57000,
          "imu_data_port": 58000,
          "log_data_port": 59000
        },
        "host_net_info" : {
          "cmd_data_ip" : "192.168.1.5",  # host ip (it can be revised)
          "cmd_data_port": 56000,
          "push_msg_ip": "",
          "push_msg_port": 0,
          "point_data_ip": "192.168.1.5",  # host ip
          "point_data_port": 57000,
          "imu_data_ip" : "192.168.1.5",  # host ip
          "imu_data_port": 58000,
          "log_data_ip" : "",
          "log_data_port": 59000
        }
      },
      "lidar_configs" : [
        {
          "ip" : "192.168.1.100",  # ip of the LiDAR you want to config
          "pcl_data_type" : 1,
          "pattern_mode" : 0,
          "blind_spot_set" : 50,
          "extrinsic_parameter" : {
            "roll": 0.0,
            "pitch": 0.0,
            "yaw": 0.0,
            "x": 0,
            "y": 0,
            "z": 0
          }
        }
      ]
    }
    ```

    The parameter attributes in the above json file are described in the following table :

    LiDAR configuration parameter

    | Parameter                  | Type    | Description                                                  | Default         |
    | :------------------------- | ------- | ------------------------------------------------------------ | --------------- |
    | ip             | String  | Ip of the LiDAR you want to config | 192.168.1.100 |
    | pcl_data_type             | Int | Choose the resolution of the point cloud data to send<br>1 -- Cartesian coordinate data (32 bits)<br>2 -- Cartesian coordinate data (16 bits) <br>3 --Spherical coordinate data| 1           |
    | pattern_mode                | Int     | Space scan pattern<br>0 -- non-repeating scanning pattern mode<br>1 -- repeating scanning pattern mode <br>2 -- repeating scanning pattern mode (low scanning rate) | 0               |
    | blind_spot_set (Only for HAP LiDAR)                 | Int     | Set blind spot<br>Range from 50 cm to 200 cm               | 50               |
    | extrinsic_parameter |      | Set extrinsic parameter<br> The data types of "roll" "picth" "yaw" are float <br>  The data types of "x" "y" "z" are int<br>               |

    For more infomation about the HAP config, please refer to:
    [HAP Config File Description](https://github.com/Livox-SDK/Livox-SDK2/wiki/hap-config-file-description)

2. When connecting multiple LiDARs, add objects corresponding to different LiDARs to the "lidar_configs" array. Examples of mixed-LiDARs config file contents are as follows :

    ```json
    {
      "lidar_summary_info" : {
        "lidar_type": 8  # protocol type index, please don't revise this value
      },
      "HAP": {
        "lidar_net_info" : {  # HAP ports, please don't revise these values
          "cmd_data_port": 56000,  # HAP command port
          "push_msg_port": 0,
          "point_data_port": 57000,
          "imu_data_port": 58000,
          "log_data_port": 59000
        },
        "host_net_info" : {
          "cmd_data_ip" : "192.168.1.5",  # host ip
          "cmd_data_port": 56000,
          "push_msg_ip": "",
          "push_msg_port": 0,
          "point_data_ip": "192.168.1.5",  # host ip
          "point_data_port": 57000,
          "imu_data_ip" : "192.168.1.5",  # host ip
          "imu_data_port": 58000,
          "log_data_ip" : "",
          "log_data_port": 59000
        }
      },
      "MID360": {
        "lidar_net_info" : {  # Mid360 ports, please don't revise these values
          "cmd_data_port": 56100,  # Mid360 command port
          "push_msg_port": 56200,
          "point_data_port": 56300,
          "imu_data_port": 56400,
          "log_data_port": 56500
        },
        "host_net_info" : {
          "cmd_data_ip" : "192.168.1.5",  # host ip
          "cmd_data_port": 56101,
          "push_msg_ip": "192.168.1.5",  # host ip
          "push_msg_port": 56201,
          "point_data_ip": "192.168.1.5",  # host ip
          "point_data_port": 56301,
          "imu_data_ip" : "192.168.1.5",  # host ip
          "imu_data_port": 56401,
          "log_data_ip" : "",
          "log_data_port": 56501
        }
      },
      "lidar_configs" : [
        {
          "ip" : "192.168.1.100",  # ip of the HAP you want to config
          "pcl_data_type" : 1,
          "pattern_mode" : 0,
          "blind_spot_set" : 50,
          "extrinsic_parameter" : {
            "roll": 0.0,
            "pitch": 0.0,
            "yaw": 0.0,
            "x": 0,
            "y": 0,
            "z": 0
          }
        },
        {
          "ip" : "192.168.1.12",  # ip of the Mid360 you want to config
          "pcl_data_type" : 1,
          "pattern_mode" : 0,
          "extrinsic_parameter" : {
            "roll": 0.0,
            "pitch": 0.0,
            "yaw": 0.0,
            "x": 0,
            "y": 0,
            "z": 0
          }
        }
      ]
    }
    ```

3. when multiple nics on the host connect to multiple LiDARs, you need to add objects corresponding to different LiDARs to the lidar_configs array. Run different luanch files separately, and the following is an example of mixing lidar configuration file contents:

**MID360_config1:**

```json
{
  "lidar_summary_info" : {
    "lidar_type": 8  # protocol type index，please don't revise this value
  },
    "MID360": {
        "lidar_net_info": {
            "cmd_data_port": 56100, # command port
            "push_msg_port": 56200, 
            "point_data_port": 56300,
            "imu_data_port": 56400,
            "log_data_port": 56500
        },
        "host_net_info": [
            {
                "lidar_ip": ["192.168.1.100"], # Lidar ip
                "host_ip": "192.168.1.5", # host ip
                "cmd_data_port": 56101,
                "push_msg_port": 56201,
                "point_data_port": 56301,
                "imu_data_port": 56401,
                "log_data_port": 56501
            }
        ]
    },
    "lidar_configs": [
        {
            "ip": "192.168.1.100", # ip of the LiDAR you want to config
            "pcl_data_type": 1,
            "pattern_mode": 0,
            "extrinsic_parameter": {
                "roll": 0.0,
                "pitch": 0.0,
                "yaw": 0.0,
                "x": 0,
                "y": 0,
                "z": 0
            }
        }
    ]
}
```

**MID360_config2:**

```json
{
  "lidar_summary_info" : {
    "lidar_type": 8  # protocol type index，please don't revise this value
  },
    "MID360": {
        "lidar_net_info": {
            "cmd_data_port": 56100, # command port
            "push_msg_port": 56200, 
            "point_data_port": 56300,
            "imu_data_port": 56400,
            "log_data_port": 56500
        },
        "host_net_info": [
            {
                "lidar_ip": ["192.168.2.100"], # Lidar ip
                "host_ip": "192.168.2.5", # host ip
                "cmd_data_port": 56101,
                "push_msg_port": 56201,
                "point_data_port": 56301,
                "imu_data_port": 56401,
                "log_data_port": 56501
            }
        ]
    },
    "lidar_configs": [
        {
            "ip": "192.168.2.100", # ip of the LiDAR you want to config
            "pcl_data_type": 1,
            "pattern_mode": 0,
            "extrinsic_parameter": {
                "roll": 0.0,
                "pitch": 0.0,
                "yaw": 0.0,
                "x": 0,
                "y": 0,
                "z": 0
            }
        }
    ]
}
```

**Launch1:**

```xml
<launch>
    <!--user configure parameters for ros start-->
    <arg name="lvx_file_path" default="livox_test.lvx"/>
    <arg name="bd_list" default="100000000000000"/>
    <arg name="xfer_format" default="0"/>
    <arg name="multi_topic" default="1"/>
    <arg name="data_src" default="0"/>
    <arg name="publish_freq" default="10.0"/>
    <arg name="output_type" default="0"/>
    <arg name="rviz_enable" default="true"/>
    <arg name="rosbag_enable" default="false"/>
    <arg name="cmdline_arg" default="$(arg bd_list)"/>
    <arg name="msg_frame_id" default="livox_frame"/>
    <arg name="lidar_bag" default="true"/>
    <arg name="imu_bag" default="true"/>
    <!--user configure parameters for ros end--> 
    <param name="xfer_format" value="$(arg xfer_format)"/>
    <param name="multi_topic" value="$(arg multi_topic)"/>
    <param name="data_src" value="$(arg data_src)"/>
    <param name="publish_freq" type="double" value="$(arg publish_freq)"/>
    <param name="output_data_type" value="$(arg output_type)"/>
    <param name="cmdline_str" type="string" value="$(arg bd_list)"/>
    <param name="cmdline_file_path" type="string" value="$(arg lvx_file_path)"/>
    <param name="user_config_path" type="string" value="$(find livox_ros_driver2)/config/MID360_config1.json"/> # Mid360 MID360_config1 name
    <param name="frame_id" type="string" value="$(arg msg_frame_id)"/>
    <param name="enable_lidar_bag" type="bool" value="$(arg lidar_bag)"/>
    <param name="enable_imu_bag" type="bool" value="$(arg imu_bag)"/>
    <node name="livox_lidar_publisher2" pkg="livox_ros_driver2"
          type="livox_ros_driver2_node" required="true"
          output="screen" args="$(arg cmdline_arg)"/>
    <group if="$(arg rviz_enable)">
        <node name="livox_rviz" pkg="rviz" type="rviz" respawn="true"
                args="-d $(find livox_ros_driver2)/config/display_point_cloud_ROS1.rviz"/>
    </group>
    <group if="$(arg rosbag_enable)">
        <node pkg="rosbag" type="record" name="record" output="screen"
                args="-a"/>
    </group>
</launch>
```

**Launch2:**

```xml
<launch>
    <!--user configure parameters for ros start-->
    <arg name="lvx_file_path" default="livox_test.lvx"/>
    <arg name="bd_list" default="100000000000000"/>
    <arg name="xfer_format" default="0"/>
    <arg name="multi_topic" default="1"/>
    <arg name="data_src" default="0"/>
    <arg name="publish_freq" default="10.0"/>
    <arg name="output_type" default="0"/>
    <arg name="rviz_enable" default="true"/>
    <arg name="rosbag_enable" default="false"/>
    <arg name="cmdline_arg" default="$(arg bd_list)"/>
    <arg name="msg_frame_id" default="livox_frame"/>
    <arg name="lidar_bag" default="true"/>
    <arg name="imu_bag" default="true"/>
    <!--user configure parameters for ros end--> 
    <param name="xfer_format" value="$(arg xfer_format)"/>
    <param name="multi_topic" value="$(arg multi_topic)"/>
    <param name="data_src" value="$(arg data_src)"/>
    <param name="publish_freq" type="double" value="$(arg publish_freq)"/>
    <param name="output_data_type" value="$(arg output_type)"/>
    <param name="cmdline_str" type="string" value="$(arg bd_list)"/>
    <param name="cmdline_file_path" type="string" value="$(arg lvx_file_path)"/>
    <param name="user_config_path" type="string" value="$(find livox_ros_driver2)/config/MID360_config2.json"/> # Mid360 MID360_config2 name
    <param name="frame_id" type="string" value="$(arg msg_frame_id)"/>
    <param name="enable_lidar_bag" type="bool" value="$(arg lidar_bag)"/>
    <param name="enable_imu_bag" type="bool" value="$(arg imu_bag)"/>
    <node name="livox_lidar_publisher1" pkg="livox_ros_driver2"
          type="livox_ros_driver2_node" required="true"
          output="screen" args="$(arg cmdline_arg)"/>
    <group if="$(arg rviz_enable)">
        <node name="livox_rviz" pkg="rviz" type="rviz" respawn="true"
                args="-d $(find livox_ros_driver2)/config/display_point_cloud_ROS1.rviz"/>
    </group>
    <group if="$(arg rosbag_enable)">
        <node pkg="rosbag" type="record" name="record" output="screen"
                args="-a"/>
    </group>
</launch>
```

## 5. Supported LiDAR list

* HAP
* Mid360
* (more types are comming soon...)

## 6. FAQ

### 6.1 launch with "livox_lidar_rviz_HAP.launch" but no point cloud display on the grid?

Please check the "Global Options - Fixed Frame" field in the RViz "Display" pannel. Set the field value to "livox_frame" and check the "PointCloud2" option in the pannel.

### 6.2 launch with command "ros2 launch livox_lidar_rviz_HAP_launch.py" but cannot open shared object file "liblivox_sdk_shared.so" ?

Please add '/usr/local/lib' to the env LD_LIBRARY_PATH.

* If you want to add to current terminal:

  ```shell
  export LD_LIBRARY_PATH=${LD_LIBRARY_PATH}:/usr/local/lib
  ```

* If you want to add to current user:

  ```shell
  vim ~/.bashrc
  export LD_LIBRARY_PATH=${LD_LIBRARY_PATH}:/usr/local/lib
  source ~/.bashrc
  ```
