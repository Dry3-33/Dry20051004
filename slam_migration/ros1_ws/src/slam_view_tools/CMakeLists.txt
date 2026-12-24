cmake_minimum_required(VERSION 3.0.2)
project(slam_view_tools)

find_package(catkin REQUIRED COMPONENTS
  rospy
  sensor_msgs
)

catkin_package()

catkin_install_python(PROGRAMS
  scripts/livox_to_pointcloud2.py
  scripts/yolo_overlay.py
  DESTINATION ${CATKIN_PACKAGE_BIN_DESTINATION}
)

install(FILES launch/view_converted_bag.launch
  DESTINATION ${CATKIN_PACKAGE_SHARE_DESTINATION}/launch)

install(FILES rviz/converted_bag.rviz
  DESTINATION ${CATKIN_PACKAGE_SHARE_DESTINATION}/rviz)

install(FILES models/yolo11n.pt
  DESTINATION ${CATKIN_PACKAGE_SHARE_DESTINATION}/models)
