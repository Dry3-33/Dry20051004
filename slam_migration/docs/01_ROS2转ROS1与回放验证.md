# ROS 2 Humble → ROS 1 Noetic 录包转换与回放说明

日期：2026-12-22
环境：WSL2 的 **Ubuntu 20.04.6 LTS**（用户 `dry`）+ **ROS Noetic**，Python 3.8，rosbags 0.9.23。

## 1. 结果先说

已经转换完成，并在这台 Ubuntu 20.04 的 ROS Noetic 里按 **1 倍速实时完整回放了 193.7 秒**。
真实 ROS 1 订阅者通过 topic 网络收到了全部 **50,623** 条消息，五个话题的条数逐项精确匹配，没有丢失。

### 转换后的录包

| 项目 | 值 |
|---|---|
| Windows 路径 | `E:\download\indoor_slam_mapping\converted_ros1_noetic\indoor_slam_mapping_ros1.bag` |
| WSL 路径 | `/mnt/e/download/indoor_slam_mapping/converted_ros1_noetic/indoor_slam_mapping_ros1.bag` |
| 格式 | ROS 1 rosbag **v2.0**，`compression: none`，3454 chunks |
| 大小 | 4,190,281,854 字节（约 4.19 GB） |
| 消息总数 | 50,623 |
| 时长 / 起止 | 193.693 s；2026-11-07 14:54:14.44 → 14:57:28.13（UTC+8） |
| SHA-256 | `5105435035a56ea9e19ebf16b0e63b507747bb6286f3ce8a1465f2c59c6d2046` |

> 原始目录 `E:\download\indoor_slam_mapping\indoor_slam_mapping\` 没有被本次转换覆盖或修改。
> 提醒：它截止现在仍然把 `/livox/lidar` 标的 `sensor_msgs/msg/PointCloud2`（应是 `livox_ros_driver2/msg/CustomMsg`）。以后如果要给 ROS 2 Humble/Docker 用，仍需修类型；本次是用已有的正确标注副本建的暂存目录 `~/slam_work/ros2_fixed`。

### 话题清单与回放实测

| 话题 | 转换后 ROS 1 类型 | md5sum | 源/袋内条数 | 1× 回放订阅者收到 |
|---|---|---|---:|---:|
| `/camera_info` | `sensor_msgs/CameraInfo` | `c9a58c1b0b154e0e6da7578cb991d214` | 4,970 | 4,970 |
| `/image_raw` | `sensor_msgs/Image` | `060021388200f6f0f447d0fcd9c64743` | 4,970 | 4,970 |
| `/livox/imu` | `sensor_msgs/Imu` | `6a62c6daae103f4ff57a132d6f95cec2` | 38,744 | 38,744 |
| `/livox/lidar` | `livox_ros_driver2/CustomMsg` | `e4d6829bdfe657cb6c21a746c86b21a6` | 1,937 | 1,937 |
| `/tf_static` | `tf2_msgs/TFMessage` | `94810edda583a504dfda3829e70d7eec` | 2 | 2 |
| **合计** | | | **50,623** | **50,623** |

- `/tf_static` 在袋内正确保留为 latched（durability=1），回放时订阅者收到了开头的两条静态变换：`base_link → livox_frame`、`livox_frame → camera_optical_frame`。
- 图像：640×360、`rgb8`、`step=1920`、每帧 691,200 字节；`/camera_info` 为 `plumb_bob`，K = `[883.662968, 0, 313.630546, 0, 886.538719, 177.91595, 0, 0, 1]`。
- 点云：`lidar_id=192`、`frame_id=livox_frame`，首帧 19,968 点，首点 `(x=-1.489, y=0.436, z=1.579, reflectivity=87, tag=0, line=0)`；官方 `CustomPoint` 的 `reflectivity` 是 `uint8`（不是 float）。
- `rosbag play` 退出码 0；脚本记录的实际墙钟耗时 195.47 s（含启动/连接等待）。回放完成后 roscore、订阅者进程均已正常停止，没有残留 ROS 进程。

## 2. 做了什么转换、避开了什么坑

1. **ROS 2 Humble `.db3` → ROS 1 Noetic `.bag`**
   - `rosbags` 的 `cdr_to_ros1()` 做字节级反序列化/重打包，时间戳保持原纳秒值。
   - 原用的 `rosbags-convert 0.9.23` 命令行没有自定义 typestore 选项；之前留下的 `~/catkin_ws/indoor_slam_real.bag` 只有 18.5 KB、19 条消息，是碰到 Livox 自定义类型前的残缺输出，不能用。
2. **注册 Livox 自定义消息**
   - `CustomMsg.msg`、`CustomPoint.msg` 来自官方 `Livox-SDK/livox_ros_driver2` 的 `msg/`；转换脚本把它们注册进 rosbags 的 ROS 2 Humble typestore。
   - 源载荷实测确实是 `CustomMsg`：如首帧 `point_num=19968 == len(points)`，可逐字段解码。
3. **连接头的 ROS 1 md5 用原生 ROS 1 定义生成**
   - 一开始沿用常见做法（ROS 2 定义仅替换 Header）时，`sensor_msgs/CameraInfo` 被写成 md5 `b5aff...`，而真实 Noetic 消息类是 `c9a58c...`，ROS 1 订阅者直接拒连 `/camera_info`（“datatype/md5sum … Dropping connection”）。
   - 最终改用 `Stores.ROS1_NOETIC` 的原生定义生成连接头（CameraInfo 的字段是 ROS 1 的大写 `K/D/R/P`），五个 md5 都与实际编译出的 ROS 1 消息类一致。
   - `Header.seq`：ROS 2 Header 没有 seq，转成 ROS 1 后统一为 0（rosbags 官方转换器同样如此）；Noetic 订阅和回放不受影响。
4. **验证**
   - 逐条比较源/目标：50,623 条的消息顺序、时间戳（ns）完全一致，逐话题数量完全一致。
   - 抽样语义比较 **22 条**（每话题 5 条，`/tf_static` 2 条全量）：5 张图像逐字节一致；5 帧 Livox 点云的全部点、全部字段一致；CameraInfo、IMU、TF 字段一致。
   - 真实 ROS 1 topic 联调：`rosbag play --clock` + `rospy` 订阅五个话题，完整回放后五个计数精确等于上表。

## 3. 如何自己运行

### 方式 A：一键回放并自检（本次用的脚本）

在 Ubuntu-20.04 终端 / WSL 里：

```bash
# 完整 1× 实时回放（约 3 分 15 秒），结束时自动清理 roscore
bash slam_migration/conversion/run_bag_playback_probe.sh 1.0 full

# 只看前 10 秒的快速联调
bash slam_migration/conversion/run_bag_playback_probe.sh 1.0 short
```

脚本会临时启动 roscore、订阅者 probe，回放转换后的 bag，最后打印每个话题的 PASS/FAIL。
若你已经有 roscore 在运行，它会复用而不会关掉你的 master。

### 方式 B：自己开终端回放

终端 1：

```bash
source /opt/ros/noetic/setup.bash
roscore
```

终端 2：

```bash
source /opt/ros/noetic/setup.bash
# 可选但推荐：提供 livox_ros_driver2/CustomMsg 消息类，否则 rostopic echo 点云/查看自定义消息会报找不到消息类
source ~/slam_work/ros1_msg_ws/devel/setup.bash
rosbag play --clock /mnt/e/download/indoor_slam_mapping/converted_ros1_noetic/indoor_slam_mapping_ros1.bag
```

如果想确认消息在发布（在终端 2 的另一个窗口执行）：

```bash
source /opt/ros/noetic/setup.bash
source ~/slam_work/ros1_msg_ws/devel/setup.bash
rostopic hz /image_raw
rostopic echo -n 1 /livox/lidar/point_num
rosbag info /mnt/e/download/indoor_slam_mapping/converted_ros1_noetic/indoor_slam_mapping_ros1.bag
```

说明：`~/slam_work/ros1_msg_ws` 是本次编译的**仅消息定义** overlay（包名 `livox_ros_driver2`，md5 已核对为 `e4d6829b...`），不是 Livox 雷达驱动；接真实 Mid-360S 硬件时仍需按官方流程编译真正的 `livox_ros_driver2` 驱动。

## 4. 工作区里的文件

归档说明：本文是开发机（WSL2 Ubuntu 20.04）上的实际操作记录；仓库中对应文件在 `slam_migration/` 下，下面列表已按仓库路径更新。

- `conversion/convert_ros2_to_ros1.py`：本次实际使用的转换脚本（支持 Livox CustomMsg、原生 ROS1 md5、进度日志）。
- `conversion/verify_conversion.py`：源/目标全量时间戳+数量、md5、22 条抽样内容验证。
- `conversion/verification_report.txt`：验证脚本生成的完整报告。
- `conversion/ros1_playback_probe.py`：真实 ROS 1 订阅者计数 probe。
- `conversion/run_bag_playback_probe.sh`：一键启停 roscore + 回放 + 计数自检。
- `conversion/msg_defs/livox_ros_driver2/`：官方 CustomMsg/CustomPoint 定义原文。
- `ros1_ws/src/livox_ros_driver2/`：消息 overlay 的源码（构建产物在 WSL 的 `~/slam_work/ros1_msg_ws`）。
- `conversion/results/`：
  - `rosbag_info_ros1.txt`、`indoor_slam_mapping_ros1.conversion.json`、`*.sha256`
  - `full_playback_transcript.txt`：完整回放脚本输出（含五个 PASS）
  - `full_playback_probe.json`：订阅者收到的计数与解码详情
  - `full_playback_probe_node.log`、`full_playback_rosbag_play.log`
- WSL 中间文件：`~/slam_work/ros2_fixed/`（修正类型标注的 ROS 2 暂存目录），`~/slam_work/ros1_msg_ws/`（消息 overlay），`~/slam_work/playback_logs/`（回放日志）。


## 5. 边界：这次“运行”指什么

本次完成的是：**数据格式转换 + ROS 1 Noetic 回放 + 话题/消息可订阅可解码的验证**。

这**不等于 FAST-LIVO2 已在本机跑通建图**：当前 WSL 的 `~/catkin_ws` 里只有 LV-DOT（且它需要深度图和位姿，当前数据没有）；没有发现已部署的 FAST-LIVO2。若目标是视觉-激光融合 SLAM，下一步还需要部署/编译 FAST-LIVO2，并把它的 LiDAR 输入适配到本袋的 `livox_ros_driver2/CustomMsg`（官方 ROS 1 版 FAST-LIVO2 通常用旧 `livox_ros_driver/CustomMsg`，驱动/消息类型要对应处理），之后再谈轨迹和点云输出。
