cd /ros2_ws

. /opt/ros/humble/setup.bash
. install/setup.bash

ros2 run hardware_controller_linux_driver hardware_controller_linux_driver --ros-args --log-level debug