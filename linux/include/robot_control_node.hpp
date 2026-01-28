#pragma once

#include <chrono>
#include <functional>
#include <memory>
#include <string>

#include "libusb.hpp"
#include <geometry_msgs/msg/twist.hpp>
#include <rclcpp/logger.hpp>
#include <rclcpp/rclcpp.hpp>

#include "interfaces/pico_robot_controller.hpp"
#include "robot_command.hpp"
#include "robot_hardware/interface.h"
#include <condition_variable>
#include <fcntl.h>
#include <queue>

struct vec3
{
	float x, y, z;
};

struct imu
{
	vec3 accelerometer;
	vec3 gyroscope;
};

// Command packet
// struct command_packet
// {

// 	void *packet();
// 	uint32_t size();
// 	uint32_t timeout();
// };

struct robot_usb_communications
{
	robot_usb_communications(rclcpp::Node &node)
		: logger(node.get_logger()),
		  usbContext(usbLibrary.get_context()),
		  maxTimeoutCount(10)
	{
		RCLCPP_WARN(logger, "Starting usb communications");
	}

	int send(void *data, uint32_t size, unsigned int timeout)
	{
		RCLCPP_DEBUG(logger, "Sending command");
		return bulk_transfer(commandEndpoint, data, size, timeout);
	}

	int receive(void *data, uint32_t size, unsigned int timeout)
	{
		RCLCPP_DEBUG(logger, "Receving response");
		return bulk_transfer(responseEndpoint, data, size, timeout);
	}

	bool is_good()
	{
		return deviceHandle.is_good();
	}

	bool attempt_open()
	{
		// if(fileDescriptor != -1)
		// 	close(fileDescriptor);

		// fileDescriptor= open("/dev/robot_controller", O_RDWR);
		// if(fileDescriptor < 0){
		// 	fileDescriptor = -1;
		// 	RCLCPP_WARN(logger, "Failed to find target device, : %i", errno);
		// 	return false;
		// }
		// deviceHandle = usbContext.open_device(fileDescriptor);

		usb_device_list deviceList = usbContext.get_device_list();
		deviceHandle = open_device(deviceList);

		if(deviceHandle.is_good())
		{
			deviceHandle.reset();

			deviceHandle.claim_interface(0);
		}
		return is_good();
	}

  private:
	usb_device_handle open_device(usb_device_list &deviceList)
	{
		RCLCPP_DEBUG(logger, "Searching for device");
	
		for (usb_device device : deviceList)
		{
			struct libusb_device_descriptor descriptor = device.get_device_descriptor();

			if (descriptor.idVendor == 0x3DDE)
			{
				RCLCPP_DEBUG(logger, "Device found %i", descriptor.iSerialNumber);
				failureCount = 0;
				return std::move(device.open());
			}
		}

		if (failureCount++ == 0)
		{
			RCLCPP_WARN(logger, "Failed to find target device");
		}
		return std::move(usb_device_handle());
	}

	enum class result_op
	{
		return_transferred,
		clear_halt,
		process_timeout_error,
		return_error
	};

	void destroy_device()
	{
		RCLCPP_DEBUG(logger, "Clearing usb device");

		if(deviceHandle.is_good())
		{
			deviceHandle.release_interface(0);
		}
		timeoutCount = 0;
		deviceHandle = usb_device_handle();
	}

	result_op process_result(libusb_error libusbResult)
	{
		switch (libusbResult)
		{
		case LIBUSB_SUCCESS:
			timeoutCount = 0;
			return result_op::return_transferred;
		case LIBUSB_ERROR_TIMEOUT:
			if (timeoutCount++ > maxTimeoutCount)
			{
				RCLCPP_WARN(logger, "Repeat timeout detected, attempting to reconnect");
				destroy_device();
			}
			return result_op::return_error;
		case LIBUSB_ERROR_PIPE:
			RCLCPP_WARN(logger, "Device halt");
			return result_op::clear_halt;

		case LIBUSB_ERROR_BUSY:
			RCLCPP_WARN(logger, "Device busy");
			return result_op::return_error;

			// RCLCPP_WARN(logger, "", );
		case LIBUSB_ERROR_INTERRUPTED:
			RCLCPP_WARN(logger, "Device interrupted");

			return result_op::return_error;
		case LIBUSB_ERROR_ACCESS:
		case LIBUSB_ERROR_INVALID_PARAM:
			RCLCPP_ERROR(logger, "Fatal communication error '%s', '%s'", libusb_error_name(libusbResult), libusb_strerror(libusbResult));
			exit(-2);
			return result_op::return_error;
		default:
			RCLCPP_ERROR(logger, "Communication error '%s', '%s'", libusb_error_name(libusbResult), libusb_strerror(libusbResult));
			destroy_device();

			return result_op::return_error;
		}
	}

	int bulk_transfer(unsigned char endpoint, void *data, uint32_t size, unsigned int timeout)
	{
		int transferredBytes = 0;
		result_op result = process_result(deviceHandle.bulk_transfer(endpoint, (unsigned char *)data, size, &transferredBytes, timeout));

		switch (result)
		{
		case result_op::return_transferred:
			return transferredBytes;
		case result_op::clear_halt:
			deviceHandle.clear_halt(endpoint);
		case result_op::return_error:
		default:
			return -1;
		}
	}

	static const unsigned char commandEndpoint = 0x1;
	static const unsigned char responseEndpoint = 0x81;

	uint32_t failureCount;
	uint32_t maxTimeoutCount;
	uint32_t timeoutCount;

	usb_library usbLibrary; // Initialize the library
	usb_context usbContext;

	int fileDescriptor;
	usb_device_handle deviceHandle;
	rclcpp::Logger logger;
};

//
/*
	The way hardware initialization should work is that it should be based off of the robot state

*/

struct quaternion
{
	float x;
	float y;
	float z;
	float w;
};

struct velocity_target
{
	vec3 linear;
	vec3 rotational;
};

// struct orientation_target
// {
// 	vec3 translation;
// 	quaternion rotation;
// };

// struct motion_controller_state
// {
// 	bool motionArmed;
// 	bool motorPassthroughEnabled;

// 	bool lightState;
// 	bool hornState;
// 	bool breakState;

// 	velocity_target velocityTarget;
// 	orientation_target orientationTarget;
// };

inline bool operator==(const motion_driver_state_t state1, const motion_driver_state_t state2)
{
	if (state1.isArmed != state2.isArmed)
		return false;

	// Skip disarm reason member as that is just a member meant for debug/informational purposes

	if (state1.state != state2.state)
		return false;

	return true;
}

inline bool operator!=(const motion_driver_state_t state1, const motion_driver_state_t state2)
{
	return !(state1 == state2);
}

struct motion_controller_config
{
	bool isOrientable;
};

struct robot_control_handler
{
	using communication_time_point =
		std::chrono::time_point<std::chrono::_V2::system_clock, std::chrono::milliseconds>;

	constexpr uint32_t get_period(uint32_t hertz) const
	{
		return hertz / 1000;
	}

	robot_control_handler(rclcpp::Node &node)
		: communicationsDevice(node),
		  logger(node.get_logger()),
		  statusPeriod(get_period(60)),
		  failedOpenDelay(100),
		  statusFailureDelay(20),
		  genericCommandErrorDelay(20),
		  initializationDelay(20)
	{
		RCLCPP_DEBUG(logger, "Starting robot controller");
	}

	void schedule_next_update(const uint32_t timeMS)
	{
		nextStatus = std::chrono::_V2::system_clock::now() + std::chrono::milliseconds(timeMS);
	}

	// This loop
	void update()
	{
		RCLCPP_DEBUG(logger, "Starting update loop");
		std::unique_lock lock(commandMutex);
		hasCommand.wait_until(lock, nextStatus);

		if (!communicationsDevice.is_good())
		{
			RCLCPP_DEBUG(logger, "Attempting to open device");
			if (!communicationsDevice.attempt_open())
			{
				schedule_next_update(failedOpenDelay);
				return;
			}
		}

		uint32_t commandTimeout = 50;
		uint32_t errorHandlingTimeout = 500;

		motion_driver_state_t motionState;
		if (!get_motion_state(motionState, commandTimeout))
		{
			schedule_next_update(statusFailureDelay);
			return;
			// Failed to get motion state,
		}

		if (motionState != targetMotionState)
		{
			if (motionState.state != targetMotionState.state)
			{
				switch (motionState.state)
				{
				case motion_driver_awaiting_initializing:
				case motion_driver_initializing:
				{
					schedule_next_update(initializationDelay);
					return;
				}

				case motion_driver_ready:
					break;
				case motion_driver_failure:
					if (!handle_motion_error(errorHandlingTimeout))
					{
						schedule_next_update(genericCommandErrorDelay);
						return;
					}
					// Get and attempt to clear error
					break;
				case motion_driver_motor_timeout:
					// Do nothing, but this could allow for the motion driver to do the thing
					RCLCPP_WARN(logger, "Motor timeout error");
					return;

				case motion_driver_motor_passthrough_enabled:
					if (!disable_direct_motor_command(commandTimeout))
					{
						schedule_next_update(genericCommandErrorDelay);
						return;
					}

					// Disable motion driver passthrough
					break;

				default:
					break;
				}
			}

			if (motionState.isArmed != targetMotionState.isArmed)
			{
				set_motion_driver_output_state(targetMotionState.isArmed, commandTimeout);
			}
		}

		velocity_target deviceVelocityTarget;
		if (!get_velocity_target(deviceVelocityTarget, commandTimeout))
		{
			schedule_next_update(genericCommandErrorDelay);
			return;
		}
		if (deviceVelocityTarget.linear.x != velocityTarget.linear.x &&
			deviceVelocityTarget.rotational.x != velocityTarget.rotational.x)
		{
			if (!set_velocity_target(deviceVelocityTarget, commandTimeout))
			{
				schedule_next_update(genericCommandErrorDelay);
				return;
			}
		}
		// if()
		// {

		// }

		// Send and receive command response
		// while (!commands.empty())
		// {

		// 	command_packet command = commands.top();
		// 	// TODO handle command sending and receiving
		// 	if (int result = communicationsDevice.send(command.packet(), command.size(), command.timeout()))
		// 	{
		// 	}

		// 	// TODO p
		// 	// bulk_transfer(0x01, (uint8_t *)&command, sizeof(command), 50, transferredBytes);
		// }

		if (nextStatus < std::chrono::_V2::system_clock::now())
			nextStatus += statusPeriod;
	}

	void set_motion_target(velocity_target target)
	{
		// std::unique_lock lock(setTargetMutex);
		velocityTarget = target;
	}

	void set_orientation_target(orientation_target target)
	{
		// std::unique_lock lock(orientationTarget);
		orientationTarget = target;
	}

  private:
	bool open_communications()
	{
		if (!communicationsDevice.attempt_open())
			return false;
		return true;
	}

	void report_motor_error_detail(uint8_t motorResult, uint8_t *&args, uint8_t *end)
	{
		switch (motorResult)
		{
		case command_failed_motor_response_read_would_overflow: {
			uint8_t *packetSize = read_detail<uint8_t>(args, end);
			if (packetSize)
			{
				RCLCPP_WARN(logger, "\t\tReceived Size %i", *packetSize);
			}
			else
			{
				RCLCPP_WARN(logger, "\t\tFailed to read details");
			}
			break;
		}
		case command_failed_data_corruption: {
			motor_command_corruption_details *details = read_detail<motor_command_corruption_details>(args, end);
			if (details)
			{
				RCLCPP_DEBUG(logger, "\t\tComputed checksum %i, Received Checksum %i",
							 (uint32_t)details->calculatedChecksum, (uint32_t)details->receivedChecksum);
			}
			else
			{
				RCLCPP_WARN(logger, "\t\tFailed to read details");
			}

			break;
		}

		// This one is a pass through and should probably return stuff like args
		case command_failed_execution_state_not_ok: {
			motor_command_execution_state_details *details = read_detail<motor_command_execution_state_details>(args, end);
			if (details)
			{
				std::string commandNameString;
				std::string responseNameString;

				const char *commandName = get_native_motor_command_name(details->commandId);
				const char *responseName = get_motor_result_state_name(details->state);

				if (!commandName)
				{
					commandNameString = std::to_string(details->commandId);
					commandName = commandNameString.c_str();
				}

				if (!responseName)
				{
					responseNameString = std::to_string(details->state);
					responseName = responseNameString.c_str();
				}
				RCLCPP_WARN(logger, "\t\tCommand %s, State: %s", commandName, responseName);

				report_motor_error_detail(details->commandId, args, end);
			}
			else
			{
				RCLCPP_WARN(logger, "\t\tFailed to read details");
			}
			break;
		}
		}
	}

	void report_motor_errors(device_response &response)
	{
		uint8_t *argsDetails = response.args + MOTOR_COUNT;
		uint8_t *end = response.args + response.argSize;

		for (size_t i = 0; i < MOTOR_COUNT; i++)
		{
			uint8_t motorResult = response.args[i];
			std::string motorStateString;
			const char *motorState = get_robot_response_state_string(motorResult);

			if (!motorState)
			{
				motorStateString = std::to_string(motorResult);
				motorState = motorStateString.c_str();
			}
			RCLCPP_WARN(logger, "\tMotor %i state %s", (uint32_t)i, motorState);
			report_motor_error_detail(motorResult, argsDetails, end);
		}
	}

	void report_error(uint32_t commandID, device_response &response)
	{
		std::string commandNameString;
		std::string responseNameString;

		const char *commandName = get_robot_command_name_string(commandID);
		const char *responseName = get_robot_response_state_string(response.state);

		if (!commandName)
		{
			commandNameString = std::to_string(commandID);
			commandName = commandNameString.c_str();
		}

		if (!responseName)
		{
			responseNameString = std::to_string(commandID);
			responseName = responseNameString.c_str();
		}

		RCLCPP_WARN(logger, "Command %s failed with a %s state", commandName, responseName);

		switch (response.state)
		{
		case command_failed_missing_header: {
			header_missing_details_t missingHeaderDetails;
			if (response.read_args(missingHeaderDetails, logger))
			{
				RCLCPP_DEBUG(logger, "\tDevice Received %i, but it should be at least %i",
							 missingHeaderDetails.receivedSize, missingHeaderDetails.requiredSize);
			}
			break;
		}
		case command_failed_invalid_identifier: {
			invalid_command_identifier_details_t invalidIdentifierDetails;
			if (response.read_args(invalidIdentifierDetails, logger))
			{
				RCLCPP_DEBUG(logger, "\tDevice Received command %i and claims it's invalid", invalidIdentifierDetails.identifier);
			}
		}

		case command_failed_motion_driver_motor_error:
			report_motor_errors(response);
			return;
		}
	}

	// bool send_command

	template <typename... ArgsT>
	bool send_command_common(controller_command<ArgsT...> command, device_response &response, int32_t timeout)
	{
		int bytesTransferred = 0;
		if (bytesTransferred = communicationsDevice.send(&command, sizeof(command), timeout); bytesTransferred <= 0)
		{
			RCLCPP_WARN(logger, "Failed to send command %i, error code %i", command.commandID, bytesTransferred);
			return false;
		}

		if (bytesTransferred != sizeof(command))
		{
			RCLCPP_WARN(logger, "Command send incomplete. Sent %i out of %li", bytesTransferred, sizeof(command));
			return false;
		}

		if (bytesTransferred = communicationsDevice.receive(&response, sizeof(response), timeout); bytesTransferred <= 0)
		{
			RCLCPP_WARN(logger, "Failed to receive command response for %i, error code %i", command.commandID, bytesTransferred);
			return false;
		}

		if (response.state != command_ok && 
			response.state != command_failed_no_error_to_get && 
			response.state != command_failed_no_error_to_clear)
		{
			// RCLCPP_WARN(logger, "Command response state %s", );
			// report details
			report_error(command.commandID, response);
			return false;
		}

		return true;
	}

	template <typename... ArgsT>
	bool send_command(controller_command<ArgsT...> command, int32_t timeout)
	{
		device_response response;

		if (!send_command_common(command, response, timeout))
		{
			return false;
		}

		return true;
	}

	template <typename ResponseT, typename... ArgsT>
	bool send_command(controller_command<ArgsT...> command, ResponseT &responseObject, int32_t timeout)
	{
		device_response response;

		if (!send_command_common(command, response, timeout))
		{
			return false;
		}

		return response.read_args(responseObject, logger);
	}

	bool get_motion_state(motion_driver_state_t &deviceState, uint32_t timeout)
	{
		controller_command<> command(GET_MOTION_DRIVER_STATE);

		if (!send_command(command, deviceState, timeout))
		{
			return false;
		}

		return true;
	}

	bool get_velocity_target(velocity_target &velocityTarget, uint32_t timeout)
	{
		controller_command<> command(GET_VELOCITY_TARGET_MOTION_DRIVER);

		if (!send_command(command, velocityTarget, timeout))
		{
			return false;
		}

		return true;
	}

	bool set_velocity_target(velocity_target &velocityTarget, uint32_t timeout)
	{
		controller_command command(SET_VELOCITY_TARGET_MOTION_DRIVER, velocityTarget);

		if (!send_command(command, timeout))
		{
			return false;
		}

		return true;
	}
	bool set_motion_driver_output_state(bool enabled, uint32_t timeout)
	{
		if (enabled)
			return send_command(controller_command<>(ARM_MOTION_DRIVER), timeout);

		return send_command(controller_command<>(DISARM_MOTION_DRIVER), timeout);
	}

	bool disable_direct_motor_command(uint32_t timeout)
	{
		return send_command(controller_command<>(DISABLE_MOTOR_COMMAND_PASSTHROUGH), timeout);
	}

	bool handle_motion_error(uint32_t timeout)
	{
		// auto
		device_response response;
		if (!send_command_common(controller_command<>(GET_MOTION_DRIVER_ERROR), response, timeout))
			return false;

		report_error(0, *(device_response*)&response.args);

		// Check args
		if (!send_command_common(controller_command<>(CLEAR_MOTION_DRIVER_ERROR), response, timeout))
			return false;

		if (!send_command_common(controller_command<>(REINITIALIZE_MOTOR_MOTION_DRIVER), response, timeout))
			return false;

		return true;
		// return send_command(, timeout);
		// std::chrono::_V2::system_clock::now();
	}

	std::condition_variable hasCommand;
	std::mutex commandMutex;

	uint32_t failedOpenDelay;
	uint32_t statusFailureDelay;
	uint32_t genericCommandErrorDelay;
	uint32_t initializationDelay;

	std::chrono::milliseconds statusPeriod;
	std::chrono::_V2::system_clock::time_point nextStatus;

	robot_usb_communications communicationsDevice;

	motion_driver_state_t targetMotionState;

	velocity_target velocityTarget;
	orientation_target_t orientationTarget;
	// motion_controller_state targetState;

	// motion_controller_state deviceState;

	rclcpp::Logger logger;

	// std::priority_queue<command_packet> commands;
};

// rclcpp::Service

// This should just be a wrapper for ros2
struct robot_control_node : public rclcpp::Node
{
	robot_control_node()
		: Node("robot_control_node"),
		  robotController(*this)
	{
		doRun = true;
		RCLCPP_WARN(this->get_logger(), "Starting node");
		communicationsThread = std::make_shared<std::thread>(
			[this]()
			{
				RCLCPP_WARN(this->get_logger(), "Starting loop");

				while (doRun)
				{
					this->robotController.update();
				}
			});

		// motionTargetSubscription = this->create_subscription<geometry_msgs::msg::Twist>(
		// 	"motion_target", 10, std::bind(&robot_control_node::set_motion_target, this, _1));
	}

	~robot_control_node()
	{
		doRun = false;
		communicationsThread->join();
	}

  private:
	void set_motion_target(const geometry_msgs::msg::Twist &msg)
	{
	}

	rclcpp::Subscription<geometry_msgs::msg::Twist>::SharedPtr motionTargetSubscription;
	std::atomic<bool> doRun;
	robot_control_handler robotController;
	std::shared_ptr<std::thread> communicationsThread;
};