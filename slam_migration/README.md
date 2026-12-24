# 视觉-激光录包迁移与可视化成果（ROS 2 Humble → ROS 1 Noetic）

本目录是本仓库在原始 **LV-DOT** 源码之外新增的完整工作记录，方便老师、同学和以后的自己查阅。
内容包括：把一份 Ubuntu 22.04 / ROS 2 Humble 的室内录包转换成 Ubuntu 20.04 / ROS 1 Noetic 可回放的 `.bag`，全量校验，离线回放自检，以及 RViz 点云/相机/YOLOv11 2D 识别框查看器。

> **数据包本体不在 GitHub 仓库中**：原始 ROS 2 包约 4.24 GB、转换后的 ROS 1 包约 4.19 GB，体积不适合普通 git 仓库。
> 转换后的包保留在原机的 `E:\download\indoor_slam_mapping\converted_ros1_noetic\indoor_slam_mapping_ros1.bag`，
> 其 SHA-256 与全部验证记录见 [`conversion/results/`](conversion/results/)。

## 一页结论

- **源数据**：ROS 2 Humble `rosbag2` sqlite3 录包，193.693 s，50,623 条消息。
  5 个话题：`/camera_info`、`/image_raw`、`/livox/imu`、`/livox/lidar`、`/tf_static`。
- **输出**：ROS 1 rosbag **v2.0**，4,190,281,854 字节（约 4.19 GB），50,623 条消息，`compression: none`。
  SHA-256：`5105435035a56ea9e19ebf16b0e63b507747bb6286f3ce8a1465f2c59c6d2046`。
- **验证结果**：
  - 源/目标逐条比对：**50,623 条的先后顺序、纳秒时间戳、逐话题数量 100% 一致**；
  - 22 条语义抽样（每话题 5 条，`/tf_static` 2 条全量）：图像像素逐字节一致，Livox 点云逐点逐字段一致，CameraInfo/IMU/TF 字段一致；
  - 在 Ubuntu 20.04 + ROS Noetic 中用真实 ROS 1 订阅者 **1× 实时完整回放**（墙钟 195.47 s）：五个话题的接收计数与源包逐项完全一致（下表）。
- **RViz**：新增 `slam_view_tools` 包，把 Livox `CustomMsg` 实时转成 `PointCloud2`，在 RViz 中同时显示三维 LiDAR 点云与相机画面；相机画面叠加 **YOLOv11n 的红色 2D 识别框、类别名与置信度**。
- **边界**：这是**数据格式迁移 + 回放 + RGB 2D 目标检测可视化**，**不是** FAST-LIVO2 建图，也不是 LV-DOT 的 3D 动态障碍检测。原因与后续事项见[下面的边界说明](#六边界与后续工作)。

## 转换与回放实测

| 话题 | 转换后的 ROS 1 类型 | md5sum | 源/袋内条数 | 1× 回放订阅者收到 |
|---|---|---|---:|---:|
| `/camera_info` | `sensor_msgs/CameraInfo` | `c9a58c1b0b154e0e6da7578cb991d214` | 4,970 | 4,970 |
| `/image_raw` | `sensor_msgs/Image` | `060021388200f6f0f447d0fcd9c64743` | 4,970 | 4,970 |
| `/livox/imu` | `sensor_msgs/Imu` | `6a62c6daae103f4ff57a132d6f95cec2` | 38,744 | 38,744 |
| `/livox/lidar` | `livox_ros_driver2/CustomMsg` | `e4d6829bdfe657cb6c21a746c86b21a6` | 1,937 | 1,937 |
| `/tf_static` | `tf2_msgs/TFMessage` | `94810edda583a504dfda3829e70d7eec` | 2 | 2 |
| **合计** | | | **50,623** | **50,623** |

其他实测细节：

- `/tf_static` 保留为 latched（durability=1），包含 `base_link → livox_frame`、`livox_frame → camera_optical_frame` 两条静态变换；
- 图像为 640×360、`rgb8`、`step=1920`、每帧 691,200 字节；
- `/camera_info` 畸变模型 `plumb_bob`，`fx≈883.663, fy≈886.539, cx≈313.631, cy≈177.916`；
- `/livox/lidar` 为 `lidar_id=192`、`frame_id=livox_frame`，首帧 19,968 点；
  首点 `(x=-1.489, y=0.436, z=1.579, reflectivity=87, tag=0, line=0)`；
- 原始 `CustomMsg`/`CustomPoint` 定义中 `reflectivity` 是 **uint8**（不是 float）；
- 原包中 `/livox/lidar` 曾在 `metadata.yaml` 和数据库 `topics` 表里被标成 `sensor_msgs/msg/PointCloud2`，但每一条消息的真实二进制载荷都是 `livox_ros_driver2/msg/CustomMsg`。本次转换使用了一个已校正标注的暂存源目录（`~/slam_work/ros2_fixed`，数据库副本 `~/catkin_ws/indoor_slam_mapping_0.db3` 的 `topics` 表已正确，配合 `conversion/results/corrected_ros2_metadata.yaml`）。**原始目录未被本次覆盖**，以后给 ROS 2 使用时仍要修该类型。

### 转换中的三个关键点

1. **Livox 自定义消息不在 rosbags 内置类型库里**
   转换脚本从 `conversion/msg_defs/livox_ros_driver2/` 读取官方 `CustomMsg.msg` / `CustomPoint.msg`，注册进 ROS 2 Humble typestore。直接运行上游 `rosbags-convert 0.9.23` 会在 `/livox/lidar` 处报错并留下残缺输出（旧尝试留下过一个仅 18.5 KB、19 条消息的废 `.bag`）。
2. **ROS 1 连接头的 md5sum 必须用原生 ROS 1 定义生成**
   一开始只把 ROS 2 Header 换成 ROS 1 Header 时，`sensor_msgs/CameraInfo` 被写成 md5 `b5aff042...`，而 Ubuntu 20.04 上真实 Noetic 消息类是 `c9a58c1b0b154e0e6da7578cb991d214`（ROS 1 字段名为大写 `K/D/R/P`）。真实订阅者会报 “datatype/md5sum … Dropping connection”。最终改用 `rosbags.typesys.Stores.ROS1_NOETIC` 的原生定义生成连接头，五个 md5 与真实编译出的 ROS 1 消息类完全一致。
3. **ROS 2 Header 没有 `seq`**
   转成 ROS 1 后所有消息 `Header.seq = 0`（rosbags 官方转换器行为一致），回放和接收验证均正常。

## RViz 点云、相机与 YOLOv11 2D 识别框

`ros1_ws/src/slam_view_tools` 是一个额外的 ROS 1 catkin 包（纯显示用途，不改 `.bag`、不依赖 LV-DOT 的 3D 检测器）：

- `scripts/livox_to_pointcloud2.py`：订阅 `/livox/lidar` (`livox_ros_driver2/CustomMsg`)，实时发布 `/livox/lidar_cloud` (`sensor_msgs/PointCloud2`)。
  点结构 24 字节：`x,y,z,intensity(=reflectivity),tag,line,offset_time`；为了显示过滤了 `(0,0,0)` 无效点。实测 6 s 回放收到 56 帧、结构全部正确。
- `scripts/yolo_overlay.py`：用和 LV-DOT 同一份 `yolo11n.pt` 权重对 `/image_raw` 做 **RGB-only 2D YOLOv11n 检测**，画红色框、类别和置信度，发布 `/slam_view_tools/detected_image`（`bgr8`）。
  默认只保留室内相关 COCO 类（person、chair、couch、tv、laptop、mouse、keyboard、cell phone、book、cup、bottle、backpack、handbag、suitcase、dining table），约 10 Hz 处理、置信度阈值 0.30。640×360 画面下不是每一帧都有框，约 **2:01** 处有稳定的 `chair` 红框。
- `rviz/converted_bag_yolo.rviz`：`Fixed Frame = livox_frame`；主视图显示彩色 `Livox PointCloud2`，左下角 `RGB Image` 显示带红框的 `/slam_view_tools/detected_image`。
- `launch/view_converted_bag.launch`：一条 `roslaunch` 同时启动点云转发、YOLO overlay、RViz 和 `rosbag play`。

![RViz：LiDAR 点云与原始相机画面](previews/rviz_converted_bag_preview.webp)

![RViz：左下角相机画面叠加 YOLOv11 红色识别框](previews/rviz_converted_bag_yolo_preview.webp)

录包内容抽样（14 帧，主要是办公室的桌椅、电脑、散热器等，没有稳定的行人）：

![录包相机画面抽样](previews/contact_sheet.jpg)

### 怎么运行

开发机（WSL2 Ubuntu 20.04 + ROS Noetic）上的实际布局是：

- 本仓库的 LV-DOT 代码在 `~/catkin_ws/src/LV-DOT`；
- 从本目录复制出的两个包放在一个小 overlay 工作区 `~/slam_work/ros1_msg_ws/src/` 并执行过 `catkin_make`；
- 转换后的 `.bag` 在 `/mnt/e/download/indoor_slam_mapping/converted_ros1_noetic/indoor_slam_mapping_ros1.bag`；
- Windows 上先打开 XLaunch（VcXsrv，display 0，Disable access control）。

在 Ubuntu 20.04 终端：

```bash
source /opt/ros/noetic/setup.bash
source ~/slam_work/ros1_msg_ws/devel/setup.bash
export DISPLAY="$(ip route list default | awk '{print $3}'):0.0"   # WSL2 使用 XLaunch 时
roslaunch slam_view_tools view_converted_bag.launch
```

如果 `.bag` 或源目录在别的位置：

```bash
roslaunch slam_view_tools view_converted_bag.launch \
  bag:=/path/to/indoor_slam_mapping_ros1.bag
# 可选参数：use_yolo:=false 关闭红框；play_bag:=false 只开 RViz+转发节点，自己另开终端 rosbag play
```

从零重建并运行（假设在 `slam_migration/` 目录）：

```bash
# 1) 把 ros1_ws/src 下的两个包放到一个 catkin 工作区
mkdir -p ~/slam_work/ros1_msg_ws/src
cp -r ros1_ws/src/* ~/slam_work/ros1_msg_ws/src/
cd ~/slam_work/ros1_msg_ws && catkin_make
source devel/setup.bash

# 2) 转换（需要正确标注的 ROS 2 源目录；见“关键点”和 docs/01）
python3 /path/to/slam_migration/conversion/convert_ros2_to_ros1.py \
  /path/to/corrected_ros2_dir /path/to/indoor_slam_mapping_ros1.bag

# 3) 校验（全量时间戳/数量/md5 + 22 条抽样内容）
python3 /path/to/slam_migration/conversion/verify_conversion.py \
  /path/to/corrected_ros2_dir /path/to/indoor_slam_mapping_ros1.bag \
  --report /path/to/verification_report_new.txt

# 4) 回放并自检
bash /path/to/slam_migration/conversion/run_bag_playback_probe.sh 1.0 full
# 或仅快速冒烟：... 1.0 short
```

> `ros1_ws/src/livox_ros_driver2` 是**仅消息定义**的兼容包（md5 `e4d6829b...`），不是硬件驱动。接真实 Mid-360S 时应使用官方完整 `livox_ros_driver2` 驱动，二选一，避免同名包覆盖冲突。`run_bag_playback_probe.sh` 的开头可用环境变量 `BAG=... MSG_WS=... TOOLS_DIR=... LOG_DIR=...` 覆盖默认路径。

## 官方 LV-DOT corridor_demo 与图中的 3D 动态框

用户之前看到的两张图的区别：

- 左下角只有相机原图的 RViz，是上面 `slam_view_tools` 的早期版本；
- 带 **3D 包围框、Dynamic Pointcloud、Tracked BBoxes** 的 RViz 是 LV-DOT 的官方演示，对应 E 盘的 **`corridor_demo.bag`**（12 GB），不是我们转换的室内包。

`corridor_demo.bag` 同时具备 LV-DOT 需要的 `/camera/depth/image_rect_raw`、`/mavros/local_position/pose`、`/pointcloud`（PointCloud2）、`/camera/color/image_raw`。而转换后的室内包只有 RGB、LiDAR、IMU 和 TF：

| LV-DOT 需要的输入 | corridor_demo.bag | 转换后的 indoor_slam_mapping_ros1.bag |
|---|---|---|
| 深度图 `/camera/depth/image_rect_raw` | 有 | **没有** |
| 位姿 `/mavros/local_position/pose`（或 odom） | 有 | **没有** |
| PointCloud2 `/pointcloud` | 有 | **没有**（只有 `CustomMsg`） |
| 彩色图 | 有 | 有 `/image_raw` |

因此 LV-DOT 的 3D 动态检测/跟踪**不能**在这个转换包上得到真实结果；LV-DOT 的 3D 框、`dynamic_bboxes` 等都没有在转换包上跑。可用的替代是：

1. 用官方 `corridor_demo.bag` 复现 3D 演示（新增了 [`onboard_detector/launch/run_corridor_demo.launch`](../onboard_detector/launch/run_corridor_demo.launch) 和 [`detector_param_corridor_demo.yaml`](../onboard_detector/cfg/detector_param_corridor_demo.yaml)；实测话题有非空输出）；
2. 在我们转换的包上，用 `slam_view_tools` 看 **RGB-only 的 2D YOLOv11 红框**（不依赖深度/位姿）。

官方 demo 实际操作（三个 Ubuntu 20.04 终端；完整说明见 [`docs/03_LV-DOT官方演示复现.md`](docs/03_LV-DOT官方演示复现.md)）：

```bash
# 终端 1
source /opt/ros/noetic/setup.bash
source ~/catkin_ws/devel/setup.bash
roscore
# 终端 2
source /opt/ros/noetic/setup.bash
source ~/catkin_ws/devel/setup.bash
rosbag play -l /mnt/e/download/corridor_demo.bag
# 终端 3（已设好 XLaunch 的 DISPLAY）
source /opt/ros/noetic/setup.bash
source ~/catkin_ws/devel/setup.bash
export DISPLAY="$(ip route list default | awk '{print $3}'):0.0"
roslaunch onboard_detector run_corridor_demo.launch
```

此外修复了上游 `onboard_detector/scripts/yolo_detector/yolov11_detector.py` 的一个可视化 bug：本机 ROS Noetic `cv_bridge.cv2_to_imgmsg` 与 OpenCV 5.0 的 type code 不兼容（`KeyError: 16`），导致 `detected_image` 不发布、RViz 左下角检测图不更新。改为直接构建 `sensor_msgs/Image` 后，官方 demo 的 `tracked_bboxes`、`dynamic_bboxes`、`/yolo_detector/detected_image` 等都有非空输出。

## 仓库内新增/修改的文件

| 路径 | 说明 |
|---|---|
| `slam_migration/README.md` | 本入口文档 |
| `slam_migration/conversion/convert_ros2_to_ros1.py` | ROS 2 Humble → ROS 1 Noetic 转换器（支持 Livox CustomMsg、原生 ROS1 md5） |
| `slam_migration/conversion/verify_conversion.py`、`verification_report.txt` | 全量时间戳/数量/md5 + 抽样内容校验及报告 |
| `slam_migration/conversion/ros1_playback_probe.py`、`run_bag_playback_probe.sh` | 真实 ROS 1 订阅者计数 probe 与一键回放自检脚本 |
| `slam_migration/conversion/msg_defs/livox_ros_driver2/` | 官方 `CustomMsg` / `CustomPoint` 定义 |
| `slam_migration/conversion/results/` | `rosbag info`、转换 JSON、SHA-256、全量回放日志、probe 计数、修正的 ROS 2 metadata |
| `slam_migration/ros1_ws/src/slam_view_tools/` | ROS 1 RViz 查看器 catkin 包（点云转发 + YOLOv11 红框 + launcher + rviz 配置） |
| `slam_migration/ros1_ws/src/livox_ros_driver2/` | 仅消息定义的 ROS 1 overlay（`CustomMsg`/`CustomPoint`） |
| `slam_migration/docs/` | 分步操作记录与背景调研 |
| `slam_migration/previews/` | RViz 实测截图与录包画面抽样 |
| `onboard_detector/scripts/yolo_detector/yolov11_detector.py` | 修复 `vis_callback` 的 OpenCV5/cv_bridge 兼容性 |
| `onboard_detector/launch/run_corridor_demo.launch`、`onboard_detector/cfg/detector_param_corridor_demo.yaml` | 复现官方 corridor_demo 3D 演示的专用 launch/配置（`use_rviz:=false` 可无界面测试） |

`onboard_detector/cfg/detector_param.yaml` 保持上游仓库版本；复现官方 demo 使用专用的 `detector_param_corridor_demo.yaml`。

## 已知边界与后续工作

- **没有在 Ubuntu 上安装/编译/跑通 FAST-LIVO2**，因此没有轨迹、SLAM 地图或定量精度结论；目标若为 FAST-LIVO2 建图，需要另行部署，并把它的 LiDAR 输入适配到本转换包的 `livox_ros_driver2/CustomMsg`。
- **没有用转换包跑通 LV-DOT 的 3D 动态障碍检测**：数据缺少深度图、位姿/odom，且 LiDAR 为 `CustomMsg`；YOLO overlay 只是 2D 红框，不等同于 3D 跟踪。
- 原录包是手持/移动相机视角的办公室内景，640×360 分辨率，包含桌、椅、显示器等；YOLOv11 检测框只在模型有足够置信度时出现，小目标和模糊帧可能漏检/误分类。
- 转换包体积 4.19 GB，未提交到 git；仅保留在本机 E 盘。原始 4.24 GB 录包也不在仓库。

## 参考

- LV-DOT 上游：<https://github.com/Zhefan-Xu/LV-DOT>
- Livox ROS Driver 2（`CustomMsg`/`CustomPoint` 定义来源）：<https://github.com/Livox-SDK/livox_ros_driver2>
- `rosbags`：<https://github.com/ternaris/rosbags>
- Ultralytics YOLO：<https://github.com/ultralytics/ultralytics>
