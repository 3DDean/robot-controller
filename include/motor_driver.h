#ifndef MOTOR_DRIVER_INCLUDE
#define MOTOR_DRIVER_INCLUDE

#include "common/fixed_point.h"
#include "robot_hardware/motion_interface.h"
#include "uart.h"
#include <assert.h>
#include <stddef.h>
#include <stdint.h>
#include <system_config.h>
#include "command.h"
#include "motor_packet.h"

#define MOTOR_RESPONSE_HEADER_SIZE 3

typedef struct motor_driver motor_driver_t;

enum motor_event
{
	motor_arm_lock_active,
	connection_established_event,
	connection_lost_event,
	connection_lost_repeat_event,
};

typedef enum motor_event motor_event_enum;

typedef void (*motor_event_callback_t)(motor_driver_t *, motor_event_enum, void *userData);

// TODO motor init function
struct motor_heartbeat_config
{
	uint8_t enabled;

	// How many times to try before giving up
	uint8_t retries;
	// How often to send a heartbeat command
	uint16_t periodMS;
	// How long to wait before marking declaring a timeout
	uint16_t timeoutMS;

};

typedef struct motor_heartbeat_config motor_heartbeat_config_t;

typedef void (*motor_command_callback_func)(command_result_buffer_t *response, uint32_t size, void *userPtr, uint32_t userData);

// int get_motor_error(uint8_t motorID, uint64_t timeout, motor_command_callback_func callback, void *userData);
// int get_motor_pid_parameters(uint8_t motorID, feedback_controller_enum_t, uint64_t timeout, motor_command_callback_func callback, void *userData);
// int set_motor_pid_parameters(uint8_t motorID, set_feedback_controller_parameters parameters, uint64_t timeout, motor_command_callback_func callback, void *userData);
// int start_measuring_pid_metrics(uint8_t motorID, pid_metrics_test_arguments, uint64_t timeout, motor_command_callback_func callback, void *userData);
// int stop_measuring_pid_metrics(uint8_t motorID, uint64_t timeout, motor_command_callback_func callback, void *userData);
// int get_measured_pid_metrics(uint8_t motorID, uint64_t timeout, motor_command_callback_func callback, void *userData);

/**
 * @brief Internal enum for tracking response state
 *
 */
typedef enum response_state
{
	waiting_for_response_keyword,
	waiting_for_response_size,
	waiting_for_response_data,
	response_received,
} response_state_t;

/**
 * @brief Type corrected
 *
 */
typedef struct motor_state_local
{
	uint8_t isArmed : 1;
	uint8_t disarmReason : 7;

	float current;
	float voltage;
	int32_t odometry;
} motor_state_local;


/**
 * @brief Structure for tracking a motors command execution state
 *
 */
struct motor_command
{
	uint64_t timeout;
	motor_command_packet_t *buffer;

	motor_command_callback_func callback;
	void *userPtr;
	uint32_t userData;
};

typedef struct motor_command motor_command_t;


typedef struct motor_driver
{
	struct uart_instance *uartInstance;

	int transmissionDmaChannel;
	int receivingDmaChannel;

	uint8_t retryCount;
	uint64_t syncwordTimeout;
	uint64_t timeoutTime;
	motor_command_t activeCommand;
	motor_command_t nextCommand;

	// Controls how the motor driver handles status heartbeat
	motor_heartbeat_config_t *heartbeatConfig;
	// Controls how the motor driver handles errors with non heartbeat commands
	command_timeout_config_t *timeoutConfig;

	// Number of failed heartbeats in a row
	uint32_t failedHeartbeats;
	uint64_t nextHeartbeatTime;

	motor_state_local motorState;

	response_state_t responseState;

	uint8_t responseError;
	uint8_t *responseHead;
	uint8_t responseBuffer[64];

	uint8_t readRemaining;
	uint8_t lastIndex;
	uint8_t *receivingBuffer;

	// Torque = 0, Angle = 1, Velocity = 2
	uint8_t motionMethod;
	// This doesn't matter too much, but if I properly implement foc control in the firmware, then it might be usefull
	uint8_t modulationMethod;

	uint8_t lastSyncword;

	float setPoint;
	float setPointChange;

	motor_event_callback_t eventCallback;
	void *eventUserData;
} motor_driver_t;

void motor_communication_task(motor_driver_t *motor);

struct motor_init_parameters
{
	struct uart_instance *uartInstance;
	uint8_t *receivingBuffer;
};

typedef struct motor_init_parameters motor_init_parameters_t;

// TODO implement and replace with communication driver
void init_motor(motor_driver_t *driver,
	motor_init_parameters_t *parameters,
	motor_heartbeat_config_t *heartbeatConfig,
	command_timeout_config_t *timeoutConfig,
	motor_event_callback_t eventCallback,
	void *eventUserData);

void queue_motor_command(motor_driver_t *driver, uint8_t *buffer, uint64_t timeout, motor_command_callback_func callback, void *userPtr, uint32_t userData);
void write_packet(uint8_t *buffer, uint8_t commandID, const void *const data, uint8_t size);
uint32_t get_motor_argument_size(uint8_t commandID);
int motor_has_command_queued(motor_driver_t *driver);

//TODO clean this up
#define MOTOR_COMMAND_GROUP_OFFSET 5

#define MOTOR_SYSTEM_COMMAND_GROUP		  (0 << MOTOR_COMMAND_GROUP_OFFSET)
#define MOTOR_COMMUNICATION_COMMAND_GROUP (1 << MOTOR_COMMAND_GROUP_OFFSET)
#define MOTOR_MOTOR_COMMAND_GROUP		  (2 << MOTOR_COMMAND_GROUP_OFFSET)
#define MOTOR_PERIPHERAL_COMMAND_GROUP	  (3 << MOTOR_COMMAND_GROUP_OFFSET)
#define MOTOR_UNKNOWN_COMMAND_GROUP		  (7 << MOTOR_COMMAND_GROUP_OFFSET)

#define ARM_MOTOR_COMMAND					   (MOTOR_MOTOR_COMMAND_GROUP | 0)
#define DISARM_MOTOR_COMMAND				   (MOTOR_MOTOR_COMMAND_GROUP | 1)
#define GET_MOTOR_STATE_COMMAND				   (MOTOR_MOTOR_COMMAND_GROUP | 2)
#define GET_MOTOR_CONTROL_CONFIG_COMMAND	   (MOTOR_MOTOR_COMMAND_GROUP | 3)
#define SET_MODULATION_METHOD_MOTOR_COMMAND	   (MOTOR_MOTOR_COMMAND_GROUP | 4)
#define SET_MOTION_METHOD_MOTOR_COMMAND		   (MOTOR_MOTOR_COMMAND_GROUP | 5)
#define SET_MOTOR_MOTION_TARGET_COMMAND		   (MOTOR_MOTOR_COMMAND_GROUP | 6)
#define GET_MOTOR_ERROR_COMMAND				   (MOTOR_MOTOR_COMMAND_GROUP | 7)
#define GET_MOTOR_PID_PARAMETERS_COMMAND	   (MOTOR_MOTOR_COMMAND_GROUP | 8)
#define SET_MOTOR_PID_PARAMETERS_COMMAND	   (MOTOR_MOTOR_COMMAND_GROUP | 9)
#define START_MEASURING_PID_METRICS_COMMAND	   (MOTOR_MOTOR_COMMAND_GROUP | 10)
#define STOP_MEASURING_PID_METRICS_COMMAND	   (MOTOR_MOTOR_COMMAND_GROUP | 11)
#define GET_MOTOR_MEASURED_PID_METRICS_COMMAND (MOTOR_MOTOR_COMMAND_GROUP | 12)
#define DISABLE_POWER_DISARM_LOCK_COMMAND (MOTOR_MOTOR_COMMAND_GROUP | 20)

#define GET_LOW_PASS_FILTER_PARAMETERS (MOTOR_MOTOR_COMMAND_GROUP | 13)
#define SET_LOW_PASS_FILTER_PARAMETERS (MOTOR_MOTOR_COMMAND_GROUP | 14)

#define SAVE_MOTOR_PARAMETERS (MOTOR_MOTOR_COMMAND_GROUP | 15)
#define LOAD_MOTOR_PARAMETERS (MOTOR_MOTOR_COMMAND_GROUP | 16)
#define CLEAR_MOTOR_PARAMETERS  (MOTOR_MOTOR_COMMAND_GROUP | 17)

#define MOTOR_KEEPALIVE_COMMAND	 (MOTOR_COMMUNICATION_COMMAND_GROUP | 0)
#define GET_MOTOR_TIMEOUT_CONFIG (MOTOR_COMMUNICATION_COMMAND_GROUP | 1)
#define SET_MOTOR_TIMEOUT_CONFIG (MOTOR_COMMUNICATION_COMMAND_GROUP | 2)

#define SHUTDOWN_MOTOR_COMMAND  (MOTOR_COMMUNICATION_COMMAND_GROUP | 3)

#endif