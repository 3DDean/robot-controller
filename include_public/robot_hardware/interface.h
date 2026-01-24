#ifndef ROBOT_HARDWARE_INTERFACE_INCLUDE
#define ROBOT_HARDWARE_INTERFACE_INCLUDE
#include <stdint.h>

typedef uint8_t motor_identifier_t;

typedef uint8_t modulation_method_t;
typedef uint8_t motion_method_t;

typedef uint8_t feedback_controller_enum_t;
typedef uint32_t time32_us_t;

typedef uint32_t timestamp_ms_t;
typedef uint32_t identifier_t;

typedef uint8_t motor_timeout_behavior_t;

#pragma pack(1)

typedef struct command_header
{
	uint32_t identifier;
	timestamp_ms_t timestamp;
} command_header_t;

struct hardware_controller_response_header
{
	identifier_t command;
	uint8_t result;
};

typedef struct hardware_controller_response_header hardware_controller_response_header_t;

struct hardware_controller_response
{
	hardware_controller_response_header_t header;
	uint8_t details[];
};

typedef struct hardware_controller_response hardware_controller_response_t;

typedef struct vec3f
{
	float x;
	float y;
	float z;
} vec3f_t;

typedef struct vec4f
{
	float x;
	float y;
	float z;
	float w;
} vec4f_t;

typedef struct limit_packed
{
	float min;
	float max;
} limit_packed;

typedef struct feedback_controller_parameters
{
	float proportionalGain;
	float integratorGain;
	float differentiatorGain;

	float lowPassFilterTimeConstant;

	float rampLimit;

	limit_packed outputLimit;
	limit_packed integratorLimit;
} feedback_controller_parameters;

typedef struct set_feedback_controller_parameters
{
	feedback_controller_enum_t targetController;
	feedback_controller_parameters parameters;
} set_feedback_controller_parameters;

typedef struct pid_metrics_test_arguments
{
	feedback_controller_enum_t feedbackIdentifier;
	float setValue;
	float desiredAmplitude;
} pid_metrics_test_arguments;

typedef struct pid_performance_metrics_packed
{
	uint8_t isOvershooting : 1;
	uint8_t wasInBounds : 1;

	time32_us_t startTime;
	time32_us_t settleTime;
	time32_us_t riseTime;

	float desiredAmplitude;

	time32_us_t peakTime;
	float peak;

	float lastAbsError;
	float lastValue;
	float output;

	float startValue;
} pid_performance_metrics_packed;

typedef struct set_velocity_params
{
	vec3f_t linearVelocity;
	vec3f_t rotationalVelocity;
} velocity_target_t;

struct orientation_target
{
	vec3f_t position;
	vec4f_t rotation;
};

typedef struct orientation_target orientation_target_t;

struct motor_heartbeat_config_packed
{
	// How many times to try before giving up
	uint8_t retries;
	// How often to send a heartbeat command
	uint16_t periodMS;
	// How long to wait before marking declaring a timeout
	uint16_t timeoutMS;
};

typedef struct motor_heartbeat_config_packed motor_heartbeat_config_packed_t;

struct motor_timeout_config
{
	motor_timeout_behavior_t behavior;
	uint16_t periodMS;
};

typedef struct motor_timeout_config motor_timeout_config_t;

struct command_timeout_config
{
	uint8_t syncwordTimeout;
	uint8_t maxRetryCount;
	uint8_t timeoutDuration;
};

typedef struct command_timeout_config command_timeout_config_t;

/**
 * @brief Type corrected
 *
 */
typedef struct motor_state_packed
{
	uint8_t isArmed : 1;
	uint8_t disarmReason : 7;

	float current;
	float voltage;
	int32_t odometry;
} motor_state_packed;

typedef struct motor_command_packed motor_command_packed_t;

struct motion_config_packed
{
	modulation_method_t modulationMethod;
	motion_method_t motionMethod;
};

typedef struct motion_config_packed motion_config_packed_t;

// Error details
struct header_missing_details
{
	uint8_t receivedSize;
	uint8_t requiredSize;
};

typedef struct header_missing_details header_missing_details_t;

struct invalid_command_identifier_details
{
	identifier_t identifier;
};

typedef struct invalid_command_identifier_details invalid_command_identifier_details_t;

struct incorrect_packet_size_details
{
	uint8_t receivedSize;
	uint8_t requiredSize;
};

typedef struct incorrect_packet_size_details incorrect_packet_size_details_t;

typedef struct controller_state controller_state_t;

enum motion_diver_armed_enum
{
	armed_motion_driver,
	disarmed_motion_driver,
};

typedef uint8_t motion_driver_armed_t;

enum motion_driver_disarm_reason_enum
{
	motion_driver_not_disarmed = 0,
	command_issued_motion_driver_disarm,

	motor_error_motion_driver_disarm_,
	communication_timeout_motion_driver_disarm,
	configuration_change_motion_driver_disarmed,
	low_voltage_motion_driver_disarm,
	heartbeat_failure_motion_driver_disarm,

	command_error_motor_disarm,
	motor_disarm_command_failed_motion_disarm,
	motor_communication_initialization_motion_disarm,
};

typedef uint8_t motion_driver_disarm_reason_t;

enum motion_driver_state_enum
{
	motion_driver_awaiting_initializing,
	motion_driver_initializing,
	motion_driver_ready,
	motion_driver_failure,
	motion_driver_motor_timeout,
	motion_driver_motor_passthrough_enabled
};
typedef uint8_t motion_driver_state_enum_t;

struct motion_driver_state
{
	motion_driver_armed_t isArmed : 1;
	motion_driver_disarm_reason_t disarmReason : 7;

	motion_driver_state_enum_t state;
};

typedef struct motion_driver_state motion_driver_state_t;

#pragma pack()

#define COMMAND_NAMESPACE_MASK	 0xE0
#define COMMAND_NAMESPACE_OFFSET 0x5

#define GET_COMMAND_NAMESPACE(VALUE) ((VALUE & COMMAND_TABLE_INDEX_MASK))

#define COMMAND_TABLE_INDEX_MASK   0x1F
#define COMMAND_TABLE_INDEX_OFFSET 0x0

#define GET_COMMAND_TABLE_INDEX(VALUE) ((VALUE & COMMAND_TABLE_INDEX_MASK) >> COMMAND_TABLE_INDEX_OFFSET)

// TODO add system configuration mode.
enum command_namespace
{
	system_control_command = 0x0 << COMMAND_NAMESPACE_OFFSET,
	motor_driver_command = 0x1 << COMMAND_NAMESPACE_OFFSET,
	motion_driver_command = 0x2 << COMMAND_NAMESPACE_OFFSET,
};

/**
 * @brief COMMAND_IDENTIFIERS
 *
 */
typedef enum command_identifier_enum
{
	ARM_MOTION_DRIVER = 0x0 | motion_driver_command,
	DISARM_MOTION_DRIVER = 0x1 | motion_driver_command,

	SET_VELOCITY_TARGET_MOTION_DRIVER = 0x2 | motion_driver_command,
	GET_VELOCITY_TARGET_MOTION_DRIVER = 0x3 | motion_driver_command,
	SET_ORIENTATION_TARGET_MOTION_DRIVER = 0x4 | motion_driver_command,
	GET_ORIENTATION_TARGET_MOTION_DRIVER = 0x5 | motion_driver_command,

	SET_MOTION_DRIVER_PARAMETER = 0x6 | motion_driver_command,
	GET_MOTION_DRIVER_PARAMETER = 0x7 | motion_driver_command,

	SET_MOTION_DRIVER_TIMEOUT_CONFIG = 0x8 | motion_driver_command,
	GET_MOTION_DRIVER_TIMEOUT_CONFIG = 0x9 | motion_driver_command,

	REINITIALIZE_MOTOR_MOTION_DRIVER = 0xA | motion_driver_command, 
	GET_MOTION_DRIVER_ERROR = 0xB | motion_driver_command,
	CLEAR_MOTION_DRIVER_ERROR = 0xC | motion_driver_command,
	GET_MOTION_DRIVER_STATE = 0xD | motion_driver_command,

	SET_MOTION_DRIVER_COMMAND_TIMEOUT_CONFIG = 0xE | motion_driver_command,
	GET_MOTION_DRIVER_COMMAND_TIMEOUT_CONFIG = 0xF | motion_driver_command,
	
	SET_MOTION_DRIVER_MOTOR_HEARTBEAT_CONFIG = 0x10 | motion_driver_command,
	GET_MOTION_DRIVER_MOTOR_HEARTBEAT_CONFIG = 0x11 | motion_driver_command,

	MOTION_DRIVER_KEEP_ALIVE_COMMAND,

	ENABLE_MOTOR_COMMAND_PASSTHROUGH,
	DISABLE_MOTOR_COMMAND_PASSTHROUGH,

	MOTOR_PASSTHROUGH_COMMAND,

	NUMBER_OF_COMMAND_IDENTIFIERS
} command_identifier_t;

/**
 * @brief Enum of command results
 *
 */
typedef enum command_result
{
	command_ok,
	command_failed_buffer_allocation_failed,
	command_failed_command_already_queued,
	command_failed_incorrect_motion_mode,
	command_response_failed_missing_state,

	command_failed_missing_header,
	command_failed_invalid_identifier,
	command_failed_incorrect_packet_size,

	// Indicates a mismatch between
	command_failed_command_id_mismatch,
	command_failed_data_corruption,
	command_failed_execution_state_not_ok,

	command_failed_timeout,
	command_failed_timeout_no_syncword,
	command_failed_not_implemented,
	command_failed_unknown_command,
	command_failed_result_not_set,

	command_failed_motor_response_read_would_overflow,
	command_failed_invalid_motor_identifier,

	command_failed_capability_missing,
	command_failed_motion_driver_parameter_not_found,

	command_failed_failed_to_allocate_command_group_response,
	command_failed_failed_to_reserve_callback_slot,
	command_failed_to_reserve_result_buffer,

	command_failed_motion_driver_motor_error,
	command_failed_no_error_to_get,
	command_failed_no_error_to_clear,
	command_failed_previous_error_not_cleared,
	command_failed_motor_already_initialized,
	command_failed_motor_responded_unknown_command,
	command_failed_motor_checksum_check_failed,
	command_failed_incorrect_passthrough_mode,

	command_failed_passthrough_missing_syncword,
	command_failed_passthrough_size_incorrect,
	command_failed_argument_missing,
	command_failed_result_would_overflow,
} command_result_t;

/**
 * @brief Enum for motor motion control method
 *
 */
typedef enum
{
	torque_motor_control_motion_control_method = 0,
	angle_motor_control_motion_control_method,
	velocity_motor_control_motion_control_method,
	open_loop_voltage_motor_control_motion_control_method = 3,
} motor_control_motion_control_method_enum;

typedef enum timeout_behavior_enum
{
	disarm_motor_on_timeout = 0x0,
	stop_motor_on_timeout = 0x1,
	break_motor_on_timeout = 0x2,
	timeout_behavior_enum_count = 0x3,
} timeout_behavior_enum;

enum hardware_controller_error_numbers
{
	failed_to_initialize_communication_driver,
	failed_to_initialize_motor_driver,
	failed_to_initialize_motion_driver,
};

enum motion_driver_errors
{
	invalid_motor_identifier,
};

typedef enum
{
	armed_motor_control_state = 0,
	disarmed_motor_control_state,
} motor_arm_state_enum;

#endif