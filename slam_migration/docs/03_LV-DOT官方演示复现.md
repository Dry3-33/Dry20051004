# LV-DOT 图片 2 效果复现步骤（官方 corridor_demo.bag）

前提：XLaunch 已启动并在 Ubuntu 20.04 终端里执行过 `export DISPLAY="$(ip route list default | awk '{print $3}'):0.0"`。

仓库中已包含（在开发机 `~/catkin_ws/src/LV-DOT/` 下）：
- LV-DOT 原版配置副本：`onboard_detector/cfg/detector_param_corridor_demo.yaml`
- 新的 launch：`onboard_detector/launch/run_corridor_demo.launch`
- 修复了 `onboard_detector/scripts/yolo_detector/yolov11_detector.py` 的 `vis_callback`（原来的 `cv_bridge.cv2_to_imgmsg` 与本机 OpenCV 5 不兼容，会 KeyError: 16，导致检测图不发布）。

## 三个 Ubuntu 20.04 终端

终端 1（你现在已经开着的那个，保持 `roscore` 运行；如果关了则重新执行）：

```bash
source /opt/ros/noetic/setup.bash
source ~/catkin_ws/devel/setup.bash
roscore
```

终端 2（回放官方 12 GB 演示包，循环播放）：

```bash
source /opt/ros/noetic/setup.bash
source ~/catkin_ws/devel/setup.bash
rosbag play -l /mnt/e/download/corridor_demo.bag
```

终端 3（启动 LV-DOT + YOLOv11 + RViz）：

```bash
source /opt/ros/noetic/setup.bash
source ~/catkin_ws/devel/setup.bash
export DISPLAY="$(ip route list default | awk '{print $3}'):0.0"
roslaunch onboard_detector run_corridor_demo.launch
```

等待几秒，XLaunch 上会弹出 RViz，就是图片 2 那套检测视图（蓝/黄 bounding box、dynamic_point_cloud 等）。
关闭：分别在终端 2、3 按 Ctrl+C；roscore 的终端 1 也可 Ctrl+C。

## 为什么不能直接用转换后的 indoor_slam_mapping_ros1.bag

它缺少 LV-DOT 实际需要的输入：
- 没有 `/camera/depth/image_rect_raw` 深度图；
- 没有 `/mavros/local_position/pose` 或 odom 位姿；
- `/livox/lidar` 是 `livox_ros_driver2/CustomMsg`，而 LV-DOT 订阅的是 `sensor_msgs/PointCloud2`；
- 画面主要是空椅子、桌子，没有稳定行人。

因此 LV-DOT 无法在这个转换包上产生图片 2 的真实 3D 动态检测效果。
用官方 corridor_demo.bag（含深度、位姿、PointCloud2）才能复现图片 2。
