# 在 RViz 中查看转换后的 indoor_slam_mapping_ros1.bag

## 准备

1. 先停掉之前官方 corridor_demo 的终端进程（`rosbag play -l ...`、`roslaunch ...`、`roscore` 都可 Ctrl+C）。
2. 启动 XLaunch（Multiple windows / Display number 0 / Start no client / 勾 Disable access control）。
3. 打开 Ubuntu 20.04 终端（Win+R → `wsl -d Ubuntu-20.04`）。

## 一条命令启动（推荐）

在 Ubuntu 20.04 终端执行：

```bash
source /opt/ros/noetic/setup.bash
source ~/slam_work/ros1_msg_ws/devel/setup.bash
export DISPLAY="$(ip route list default | awk '{print $3}'):0.0"
roslaunch slam_view_tools view_converted_bag.launch
```

它会自动启动：
- `livox_to_pointcloud2`：订阅 `/livox/lidar` (`livox_ros_driver2/CustomMsg`)，实时发布 `/livox/lidar_cloud` (`sensor_msgs/PointCloud2`)；
- `slam_view_yolo_overlay`：YOLOv11n 对 `/image_raw` 做 2D 视觉识别（家具/电子设备/person 等 COCO 类别），把带红色框、类别名和置信度的图发布到 `/slam_view_tools/detected_image`；
- RViz：配置 `converted_bag_yolo.rviz`，显示 LiDAR 点云 + 带红色识别框的相机画面；
- `rosbag play`：回放转换后的 `indoor_slam_mapping_ros1.bag`（默认先等 2 秒再开始，1×，约 193.7 秒）。

如果当前没有 roscore，roslaunch 会自动启动一个；如果已有 roscore 会直接复用。

## 预期界面

- 左侧 Displays：`Grid`、`Axes`、`Livox PointCloud2`、`RGB Image`
- 主窗口：按 `intensity` 彩虹着色的三维 LiDAR 点云
- 左下角：`RGB Image` 显示 `/slam_view_tools/detected_image`，即带**红色 2D 识别框**的相机画面（框上会写类别和置信度）
- Global Status: Ok

已实测截图：`previews/rviz_converted_bag_preview.webp`
带红框的实测截图：`previews/rviz_converted_bag_yolo_preview.webp`（约 2:01 处 chair 0.91 / chair 0.58）

## 手动控制（可选）

只启动转发节点 + RViz，自己另开终端控制回放：

```bash
# 终端 A
source /opt/ros/noetic/setup.bash
source ~/slam_work/ros1_msg_ws/devel/setup.bash
export DISPLAY="$(ip route list default | awk '{print $3}'):0.0"
roslaunch slam_view_tools view_converted_bag.launch play_bag:=false
```

```bash
# 终端 B（另开的 Ubuntu 20.04 终端）
source /opt/ros/noetic/setup.bash
source ~/slam_work/ros1_msg_ws/devel/setup.bash
rosbag play /mnt/e/download/indoor_slam_mapping/converted_ros1_noetic/indoor_slam_mapping_ros1.bag
```

想循环播放时在终端 B 用 `rosbag play -l ...`。

## 说明

- 这是**只读查看**，不会改转换后的 `.bag`。
- 转发节点只为显示，过滤了 Livox 的 `(0,0,0)` 无效点；PointCloud2 字段为 `x,y,z,intensity(=reflectivity),tag,line,offset_time`。
- 相机上的红色框是 **RGB-only 的 2D YOLO 识别**（用的是 LV-DOT 同款 `yolo11n.pt` 权重，单独封装成 `yolo_overlay.py`），不是 LV-DOT 的 3D 动态障碍检测；不会出现 `dynamic_bboxes` 等 3D 框。
- YOLO 约 10 Hz 处理，不是每一帧都出框；640×360 画质下只对置信度 ≥0.30 的室内相关类别画框，所以有些时段没有红框，约 2:01 附近能看到稳定的 chair 框。
- 新包在 WSL：`~/slam_work/ros1_msg_ws/src/slam_view_tools`（已 catkin_make 编译到同一 overlay 的 devel）；仓库中对应 `ros1_ws/src/slam_view_tools/`。命令里的 `~/slam_work/ros1_msg_ws` 可按你的工作区路径替换。
- 仓库中对应包：`ros1_ws/src/slam_view_tools/`。
