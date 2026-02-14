FROM osrf/ros:humble-desktop-full

RUN sudo apt update

RUN sudo apt install -y clang-format gcc

WORKDIR /ros2_ws/src