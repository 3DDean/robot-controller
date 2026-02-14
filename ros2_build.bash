cd /ros2_ws
. /opt/ros/humble/setup.bash

MAKEFLAGS="-j 4"
colcon build --cmake-args -DCMAKE_EXPORT_COMPILE_COMMANDS=ON -DCMAKE_BUILD_TYPE=Debug