cmake_minimum_required(VERSION 3.10.0)
project(hardware_controller_linux_driver VERSION 0.1.0 LANGUAGES C CXX)

set(ROS_BUILD 1)

if(ROS_BUILD)
	find_package(ament_cmake REQUIRED)
	find_package(rclcpp REQUIRED)
	find_package(geometry_msgs REQUIRED)
	find_package(robot_control_interfaces REQUIRED)

	find_package(rclcpp_action REQUIRED)
	find_package(rclcpp_components REQUIRED)
	find_package(robot_controller_firmware REQUIRED)
endif()

set(SOURCE_FILES 
	main.cpp
	libusb.cpp
	checksum.cpp
	interfaces/pico_robot_controller.cpp
	interfaces/motor_firmware.cpp
	robot_usb_communication.cpp
	robot_control_node.cpp
	robot_control_handler.cpp
	robot_motor_handler.cpp
	robot_communication_handler.cpp
	robot_motor_node.cpp
	)

list(TRANSFORM SOURCE_FILES PREPEND src/)

add_executable(hardware_controller_linux_driver ${SOURCE_FILES})

target_include_directories(hardware_controller_linux_driver PRIVATE include	../include_public)

set_property(TARGET hardware_controller_linux_driver PROPERTY CXX_STANDARD 20)
target_link_libraries(hardware_controller_linux_driver usb-1.0)

if(ROS_BUILD)
	ament_target_dependencies(
		hardware_controller_linux_driver
		rclcpp
		geometry_msgs
		robot_control_interfaces
		rclcpp_action
  		rclcpp_components
		robot_controller_firmware)

	target_include_directories(hardware_controller_linux_driver PUBLIC
		$<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
		$<INSTALL_INTERFACE:include>)

	target_compile_features(hardware_controller_linux_driver PUBLIC c_std_99 cxx_std_17)  # Require C99 and C++17

	install(TARGETS hardware_controller_linux_driver
		DESTINATION lib/${PROJECT_NAME})

	install(DIRECTORY
		launch
		DESTINATION share/${PROJECT_NAME}
	)

	if(BUILD_TESTING)
		find_package(ament_lint_auto REQUIRED)
		# the following line skips the linter which checks for copyrights
		# comment the line when a copyright and license is added to all source files
		set(ament_cmake_copyright_FOUND TRUE)
		# the following line skips cpplint (only works in a git repo)
		# comment the line when this package is in a git repo and when
		# a copyright and license is added to all source files
		set(ament_cmake_cpplint_FOUND TRUE)
		ament_lint_auto_find_test_dependencies()
	endif()
	ament_package()

endif()