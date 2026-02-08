#ifndef ROBOT_HARDWARE_MOTOR_COMMAND_INCLUDE
#define ROBOT_HARDWARE_MOTOR_COMMAND_INCLUDE

#include <stdint.h>

#pragma pack(1)

/*
Command structure

Command_header

*/
typedef uint32_t time32_us_t;

typedef uint8_t motor_packet_size_t;
typedef uint8_t motor_packet_syncword_t;
typedef uint8_t motor_device_identifier_t;

typedef uint16_t crc_checksum_t;

#define PACKET_SYNCWORD '/'

#pragma pack(1)

/**
 * @brief Structure for start of a motor packet
 *
 */
struct single_motor_packet_header
{
	motor_packet_syncword_t syncword;
	motor_packet_size_t size;
};

/**
 * @brief Structure for start fo a motor packet using a multi motor bus
 *
 * @note I don't think this is properly implemented yet
 */
struct motor_bus_packet_header
{
	motor_packet_syncword_t syncword;
	motor_device_identifier_t identifier;
	motor_packet_size_t size;
};

typedef uint8_t motor_command_identifier_t;

/**
 * @brief structure for Motor command header
 *
 */
struct motor_command_header
{
	motor_command_identifier_t cmd;
};

typedef uint8_t motor_command_response_t;

/**
 * @brief Structure for a command response header
 *
 */

 struct motor_command_response_header
{
	motor_command_identifier_t cmd;
	motor_command_response_t status;
};

#define COMMAND_GROUP_OFFSET 5
#define COMMAND_GROUP_MASK	 0xe0

#define COMMAND_IDENTIFIER_OFFSET 0
#define COMMAND_IDENTIFIER_MASK	  0x1F

#define SYSTEM_COMMAND_GROUP(number)		(number | (0 << COMMAND_GROUP_OFFSET))
#define COMMUNICATION_COMMAND_GROUP(number) (number | (1 << COMMAND_GROUP_OFFSET))
#define MOTOR_COMMAND_GROUP(number)			(number | (2 << COMMAND_GROUP_OFFSET))
#define PERIPHERAL_COMMAND_GROUP(number)	(number | (3 << COMMAND_GROUP_OFFSET))
#define UNKNOWN_COMMAND_GROUP				7 << COMMAND_GROUP_OFFSET

enum motor_control_command_enum
{
	keep_communications_alive_command = COMMUNICATION_COMMAND_GROUP(0),
	get_communications_timeout_config_command = COMMUNICATION_COMMAND_GROUP(1),
	set_communications_timeout_config_command = COMMUNICATION_COMMAND_GROUP(2),
	shutdown_system_command = COMMUNICATION_COMMAND_GROUP(3),

	arm_motor_motor_control_command = MOTOR_COMMAND_GROUP(0),
	disarm_motor_motor_control_command = MOTOR_COMMAND_GROUP(1),
	get_motor_status_motor_control_command = MOTOR_COMMAND_GROUP(2),
	get_motor_control_config_motor_control_command = MOTOR_COMMAND_GROUP(3),

	set_modulation_method_motor_control_command = MOTOR_COMMAND_GROUP(4),
	set_motion_method_motor_control_command = MOTOR_COMMAND_GROUP(5),

	set_motion_target_motor_control_command = MOTOR_COMMAND_GROUP(6),

	get_motor_error_motor_control_command = MOTOR_COMMAND_GROUP(7),

	get_motor_pid_parameters_motor_control_command = MOTOR_COMMAND_GROUP(8),
	set_motor_pid_parameters_motor_control_command = MOTOR_COMMAND_GROUP(9),

	start_measuring_pid_metrics_motor_control_command = MOTOR_COMMAND_GROUP(10),
	stop_measuring_pid_metrics_motor_control_command = MOTOR_COMMAND_GROUP(11),
	get_pid_metrics_motor_control_command = MOTOR_COMMAND_GROUP(12),

	get_low_pass_filter_parameters = MOTOR_COMMAND_GROUP(13),
	set_low_pass_filter_parameters = MOTOR_COMMAND_GROUP(14),

	save_motor_parameters = MOTOR_COMMAND_GROUP(15),
	load_motor_parameters = MOTOR_COMMAND_GROUP(16),
	clear_motor_parameters = MOTOR_COMMAND_GROUP(17),
	unlock_persistent_settings_motor_control_command = MOTOR_COMMAND_GROUP(18),
	lock_persistent_settings_motor_control_command = MOTOR_COMMAND_GROUP(19),

	disable_power_on_arm_lock_motor_control_command = MOTOR_COMMAND_GROUP(20),

	set_light_state_command = PERIPHERAL_COMMAND_GROUP(1),
	set_indicator_light_usage_command = PERIPHERAL_COMMAND_GROUP(2),
};

typedef enum command_response_enum
{
	motor_command_ok = 0,

	command_parse_error = ((uint8_t)-1),
	command_response_buffer_full = ((uint8_t)-2),
	command_receive_buffer_full = ((uint8_t)-3),
	command_unrecognized_group_error = ((uint8_t)-4),
	command_checksum_error = ((uint8_t)-5),
	command_timeout_error = ((uint8_t)-6),
	command_unknown_internal_error = ((uint8_t)-7),
	command_unknown_error = ((uint8_t)-8),
	command_arguments_received_less_then_required = ((uint8_t)-9),
	command_unknown_target = ((uint8_t)-10),
	command_invalid_parameter = ((uint8_t)-11),
	command_safety_check_failed = ((uint8_t)-12),
	command_unrecognized_command_identifier = ((uint8_t)-13),
	command_persistent_operation_failed = ((uint8_t)-14),

	// This is used to notify the host system that device has restarted and might need to be reconfigured
	command_failed_startup_lock_still_enabled = ((uint8_t)-15),
} command_response_enum;

/**
 * @brief How motor should behave on timeout
 *
 */
typedef enum timeout_behavior_enum
{
	disarm_motor_on_timeout = 0x0,
	stop_motor_on_timeout = 0x1,
	break_motor_on_timeout = 0x2,
	timeout_behavior_enum_count = 0x3,
} timeout_behavior_enum;

typedef uint8_t timeout_behavior_enum_t;

/**
 * @brief Timeout configuration structure used with set_communications_timeout_config_command
 *
 */
struct communication_timeout_config_packed
{
	// How the motor should behave when timing out
	timeout_behavior_enum_t behavior;
	// How long to wait
	uint16_t periodMS;
};

typedef struct communication_timeout_config_packed communication_timeout_config_packed_t;

enum motor_arm_state_enum
{
	armed_motor_control_state = 0x0,
	disarmed_motor_control_state = 0x1,
};

typedef uint8_t motor_arm_state_t;

/**
 * @brief Reasons the motor may be disarmed
 *
 */
typedef enum motor_control_disarm_reason_enum
{
	startup_motor_control_disarm_reason = 0,
	command_motor_control_disarm_reason = 1,
	low_voltage_motor_control_disarm_reason = 2,
	timeout_motor_control_disarm_reason = 3,
	button_motor_control_disarm_reason = 4,
	internal_error_motor_control_disarm_reason = 5,
	shutdown_motor_control_disarm_reason = 6,
	emergency_shutdown_motor_control_disarm_reason = 7,
	battery_charging_motor_control_disarm_reason = 8,
	hardware_error_motor_control_disarm_reason = 9,
	not_disarmed_motor_control_disarm_reason = 10,
	comms_timeout_disarmed_motor_control_disarm_reason = 11,
	safety_check_failed_motor_control_disarm_reason = 12,
	control_config_change_motor_control_disarm_reason = 13,
	loading_settings_motor_control_disarm_reason = 14,
	adc_calibration_motor_control_disarm_reason = 15,
} motor_control_disarm_reason_enum;

typedef uint8_t motor_control_disarm_reason_t;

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

/**
 * @brief Determines the type of modulation used to energize the motor coils
 *
 */
typedef enum motor_control_modulation_method_enum
{
	lut_commutation_motor_control_modulation_method = 0x0,
	foc_current_motor_control_modulation_method = 0x1,
	// Simple foc has foc voltage, but I don't know if I really want to implement that
	foc_voltage_motor_control_modulation_method = 0x2,
} motor_control_modulation_method_enum;

typedef uint8_t motor_control_modulation_method_t;

/**
 * @brief Enum for motor motion control method
 *
 */
enum motor_control_motion_control_method_enum
{
	torque_motor_control_motion_control_method = 0x0,
	angle_motor_control_motion_control_method = 0x1,
	velocity_motor_control_motion_control_method = 0x2,
	open_loop_voltage_motor_control_motion_control_method = 0x3,
};

typedef uint8_t motor_control_motion_control_method_t;

/**
 * @brief Structure containing motor control settings
 *
 */
typedef struct motion_control_config
{
	motor_control_modulation_method_t modulationMethod;
	motor_control_motion_control_method_t motionMethod;
} motion_control_config;

/**
 * @brief Structure for defining a limit
 *
 */
typedef struct limit_packed
{
	float min;
	float max;
} limit_packed;

/**
 * @brief Enum for identifying motors
 *
 */
enum feedback_controller_enum
{
	direct_current_feedback_controller = 0x0,
	quadrature_current_feedback_controller = 0x1,
	velocity_feedback_controller = 0x2,
	angle_feedback_controller = 0x3,
};

typedef uint8_t feedback_controller_enum_t;

/**
 * @brief Parameters for the feedback controller
 *
 */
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

/**
 * @brief Structure for setting a feedback controllers parameters
 *
 */
typedef struct set_feedback_controller_parameters
{
	feedback_controller_enum_t targetController;
	feedback_controller_parameters parameters;
} set_feedback_controller_parameters;

/**
 * @brief Stucture for starting a feedback controller test
 *
 */
typedef struct pid_metrics_test_arguments
{
	feedback_controller_enum_t feedbackIdentifier;
	float setValue;
	float desiredAmplitude;
} pid_metrics_test_arguments;

typedef uint32_t time32_us_t;

/**
 * @brief Feedback controller test results
 *
 */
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

/**
 * @brief Identifier for low pass filter
 *
 */
enum low_pass_filter_enum
{
	velocity_low_pass_filter = 0x0,
	current_low_pass_filter = 0x1,
	quadrature_current_low_pass_filter = 0x2,
	direct_current_low_pass_filter = 0x3,
};

typedef uint8_t low_pass_filter_enum_t;

/**
 * @brief Structure for setting the value of a low pass filter
 *
 */
struct set_low_pass_filter
{
	low_pass_filter_enum_t target;
	float value;
};

/**
 * @brief Enums for indicator light usage
 *
 */
enum indicator_light_usage_enum
{
	comms_status_indicator_light = 0x0,
	show_battery_state_indicator_light_usage = 0x1,
	host_control_indicator_light = 0x2,
	max_indicator_light_usages = 0x3,
};

typedef uint8_t indicator_light_usage_enum_t;

/**
 * @brief Structure for setting motor light state
 *
 */
struct motor_light_state
{
	uint8_t upperLight : 1;
	uint8_t lowerLight : 1;
	uint8_t indicatorLight : 3;
};

struct peripheral_config
{
	uint8_t indicatorLightUsage;
};

#pragma pack()

#endif