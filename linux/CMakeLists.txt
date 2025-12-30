cmake_minimum_required(VERSION 3.10.0)
project(hardware_controller_linux_driver VERSION 0.1.0 LANGUAGES C CXX)

set(SOURCE_FILES 
	main.cpp
	libusb.cpp
	checksum.cpp
	robot_hardware.cpp
	gamepad.cpp
	)

list(TRANSFORM SOURCE_FILES PREPEND src/)

add_executable(hardware_controller_linux_driver ${SOURCE_FILES})

target_include_directories(hardware_controller_linux_driver PRIVATE include	../include_public)

target_link_libraries(hardware_controller_linux_driver usb-1.0)