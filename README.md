# 说明

此工程为解析大陆 ARS408 / SRR308 毫米波雷达的 ros 驱动，只做三件事：

1. **协议解析**：解析 CAN 报文，发布 object、cluster、status 话题
2. **惯导输入**：接收自车惯导与底盘信息，向雷达发送 SpeedInformation(0x300) / YawRate(0x301)
3. **标定位姿**：按每个雷达的外参把目标/聚簇变换到车体坐标系，并广播静态 TF

有几个毫米波雷达、接在 can0 还是 can1、传感器 ID 是几、装在哪里朝向哪、发布什么话题，全部在 `config/config.yaml` 中配置（结构参考速腾 rslidar_sdk 的 config.yaml），有几个雷达就写几项，不需要改代码。

## 工程结构

| 文件 | 作用 |
| --- | --- |
| `config/config.yaml` | 配置文件：`common` 公共参数 + `radar` 雷达列表 |
| `src/ars408_protocol.cpp` | 纯协议解析与编码，不含任何 I/O |
| `src/extrinsic.cpp` | 外参（标定位姿）：雷达坐标系 → 车体坐标系的旋转/平移 |
| `src/ars408_driver.cpp` | 单个雷达驱动：CAN 套接字、接收线程、发布话题、发送自车运动信息 |
| `src/radar_candrive.cpp` | 节点：读取 config.yaml，按 `radar` 列表创建驱动，订阅惯导/底盘话题 |

## 配置说明

```yaml
common:
  setup_can_interface: true     # true：启动时把用到的 CAN 口 down/up 并设置波特率（需要 sudo 免密）
  can_bitrate: 500000           # CAN 波特率，ARS408/SRR308 为 500Kbps
  base_frame_id: base_link      # 车体坐标系，留空则不做坐标变换
  odom_topic: /odomData         # 自车惯导话题（radar_ros/Localization），提供角速度
  chassis_topic: /chassis       # 自车底盘话题（radar_ros/ChassisReport），提供车速与档位

radar:                          # 雷达列表，每一项对应一个雷达
  - driver:
      can_port: can0            # 接在 can0 还是 can1
      radar_id: 0               # 传感器 ID(0~7)，报文 ID = 0x600 + ID×16
      input_ego_motion: true    # 是否向该雷达输入自车速度/角速度，默认 false
    extrinsic:                  # 标定位姿，可省略（缺省全为 0）
      x: 0.3                    # 雷达原点在车体坐标系下的位置，单位 m
      y: 13.93
      z: -2.4
      roll: 0.0                 # 姿态，单位 deg，ZYX 顺序
      pitch: 0.0
      yaw: 91.673
    ros:
      ros_frame_id: radar_front
      ros_send_object_topic: /ars_40X/objects_front
      ros_send_cluster_topic: /ars_40X/clusters_front
      ros_send_status_topic: /ars_40X/status_can0id0
```

- 同一个 CAN 口可以挂多个雷达（`radar_id` 不同），每个雷达各占一个套接字和接收线程，互不影响
- 只有 `input_ego_motion: true` 的雷达会收到自车运动信息；列表中存在这样的雷达时，节点才会订阅 `odom_topic` 和 `chassis_topic`
- 配置有误（文件不存在、语法错误、缺键、`radar_id` 越界、同一 CAN 口上 ID 重复等）时节点直接退出，并在日志中指出出错的位置

## 标定位姿（外参）

每个雷达的 `extrinsic` 描述 **雷达坐标系 → 车体坐标系（`base_frame_id`）** 的位姿，与原滤波节点里 `RT_*` 矩阵的含义相同：

- `x y z`：雷达原点在车体坐标系下的位置，单位 m
- `roll pitch yaw`：雷达坐标系相对车体坐标系的旋转，单位 deg，`R = Rz(yaw)·Ry(pitch)·Rx(roll)`（与 tf2 的 RPY 约定一致）；`yaw` 即雷达朝向相对车体 x 轴的角度，逆时针为正

设置了 `base_frame_id` 后，驱动对发布的每个目标/聚簇做 `p_base = R·p_radar + t`：位置旋转加平移，速度（相对速度是自由向量）只旋转，朝向 `q_base = R·q_radar`，`orientation_angle` 同步为车体坐标系下的偏航角。同时广播静态 TF `base_frame ← 各雷达坐标系`（`/tf_static`），RViz 等可直接使用；此时各雷达的 `ros_frame_id` 不能重名，发布话题的 `frame_id` 为 `base_frame_id`。

留空 `base_frame_id` 则不做任何变换，话题按各雷达自身坐标系（`ros_frame_id`）发布，也不广播 TF。

`config/config.yaml` 里前/左/右三个雷达的数值由原 `cfg/params_candrive.yaml` 的 `RT_front / RT_left / RT_right` 换算而来（矩阵第 4 列为平移、`atan2(R[1][0], R[0][0])` 为偏航），仍表达在原来的车体坐标系（x 向右、y 向前）中，与原滤波节点的输出一致；后雷达原矩阵为单位阵，尚未标定。

## 惯导输入注意事项

依据《ARS408_ARS404_SRR308 通讯协议 V1.10》第 8 节与《德国大陆雷达使用说明》7.2.4：

- 雷达要求 `SpeedInformation(0x300)` / `YawRateInformation(0x301)` 的发送周期最佳 50ms、不要超过 100ms，超过 500ms 未收到则按 0 处理；节点以 20Hz 发送
- 偏航率**左转为正**、单位 deg/s，物理值 0 对应信号值 `0x8000`；`Ins.msg` 定义的角速度是顺时针为正，节点已取负
- 只有前向、朝向与车辆中轴线一致的雷达才应输入；角雷达/盲区雷达不要输入
- 雷达是否接受了输入，看状态话题 `RadarStatus.motion_rx_state`：0 正常，1 速度丢失，2 偏航率丢失，3 都丢失
- 输入自车运动后，雷达在内部完成补偿，`0x60B / 0x701` 里的速度是目标**对地的绝对速度**，驱动会减去自车车速换算回相对速度；没有输入时雷达认为自车静止，输出的就是相对速度，不做换算。两种情况下话题里的 `relative_velocity` 都是相对自车的速度
- 上一条是实车行为，以它为准；协议文档只是把这两个信号统一写作"相对速度"（`VrelLong / VrelLat`）
- 换算只扣除纵向车速，没有扣除偏航率带来的自车横向速度，转弯时横向速度会有残差；需要更精确的话要结合偏航率补上

# Radar 准备工作

```bash
sudo apt-get install can-utils
candump can0 // 观察can总线是否收到毫米波雷达数据
```

配置工作模式为cluster或object模式
```bash
cansend can0 200#F8000000089C0000 // Objects detection with all extended properties
cansend can0 200#F8000000109C0000 // Clusters detection with all extended properties
```
配置id
```bash
cansend can0 200#8200000001800000 // Objects id 1
cansend can0 200#8200000002800000 // Objects id 2
cansend can0 200#8200000003800000 // Objects id 3
cansend can0 200#8200000004800000 // Objects id 4
cansend can0 200#8200000005800000 // Objects id 5
cansend can0 200#8200000006800000 // Objects id 6
cansend can0 200#8200000007800000 // Objects id 7
```

其它配置，根据协议确定
```bash
cansend can0 202#8C0000012C // Maximum distance of objects detected 30 meters
cansend can0 202#AE06800FFF // Minimum value of object RCS -10 dBm2
cansend can0 202#C600030007 // Minimum value of objects probability of existence 75%
```
# 使用方法

依赖 `yaml-cpp`：
```bash
sudo apt-get install libyaml-cpp-dev
```

编译并启动（默认读取 `config/config.yaml`）：
```bash
catkin_make
source devel/setup.bash
roslaunch radar_ros start.launch
```

指定其它配置文件：
```bash
roslaunch radar_ros start.launch config_path:=/path/to/your_config.yaml
```

注意：若终端自动激活了 Anaconda，`catkin_make` 会抓到 conda 的 python 而报 `Unable to find either executable 'empy'`，需显式指定系统 python：
```bash
catkin_make -DPYTHON_EXECUTABLE=/usr/bin/python3
```

# 致谢
部分源码改编自 https://github.com/Project-MANAS/ars_40X 工程
配置文件结构参考 https://github.com/RoboSense-LiDAR/rslidar_sdk 工程
