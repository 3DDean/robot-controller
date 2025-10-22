#ifndef MOTOR_PACKET_INCLUDE
#define MOTOR_PACKET_INCLUDE
#include <stdint.h>
#include "common/fixed_point.h"

#define MOTOR_PACKET_SYNCWORD '/'
typedef uint8_t syncword_t;
typedef uint16_t motor_checksum_t;

/**
 * @brief Helper for tracking
 *
 */
typedef struct motor_packet_header
{
	syncword_t syncword;
	uint8_t size;
	uint8_t commandId;
} motor_packet_header_t;

#pragma pack(1)
/**
 * @brief Motor driver native type
 *
 */
typedef struct motor_state_gd32_native
{
	uint8_t isArmed : 1;
	uint8_t disarmReason : 7;

	fixed_point current;
	fixed_point voltage;
	int32_t odometry;
} motor_state_gd32_native;


enum feedback_controller_enum
{
	direct_current_feedback_controller,
	quadrature_current_feedback_controller,
	velocity_feedback_controller,
	angle_feedback_controller
};

typedef uint8_t feedback_controller_enum_t;

typedef struct
{
	fixed_point min;
	fixed_point max;
} limit_packed_gd32_native;

typedef struct 
{
	// Kp
	fixed_point proportionalGain;
	// Ki
	fixed_point integratorGain;
	// Kd
	fixed_point differentiatorGain;

	fixed_point lowPassFilterTimeConstant;

	fixed_point rampLimit;

	limit_packed_gd32_native outputLimit;

	limit_packed_gd32_native integratorLimit;
} feedback_controller_parameters_packed_gd32_native;

typedef struct
{
	feedback_controller_enum_t targetController;
	feedback_controller_parameters_packed_gd32_native parameters;
} set_feedback_controller_parameters_gd32_native;

typedef uint32_t time32_t;

typedef struct
{
	feedback_controller_enum_t feedbackIdentifier;
	fixed_point setValue;
	fixed_point desiredAmplitude;
} pid_metrics_test_arguments_gd32_native;

typedef struct
{
	uint8_t isOvershooting : 1;
	uint8_t wasInBounds : 1;

	time32_t startTime;
	time32_t settleTime;
	time32_t riseTime;

	fixed_point desiredAmplitude;

	time32_t peakTime;
	fixed_point peak;

	fixed_point lastAbsError;
	fixed_point lastValue;
	fixed_point output;

	fixed_point startValue;
} pid_performance_metrics_gd32_native;

//motor_command_packet and motor_response_packet should be mostly interchangable
struct motor_command_packet
{
	syncword_t syncword;
	uint8_t size;
	uint8_t commandId;
	uint8_t args[];
};

typedef struct motor_command_packet motor_command_packet_t;

struct motor_response_packet
{
	syncword_t syncword;
	uint8_t size;
	uint8_t commandId;
	uint8_t result;
	uint8_t args[];
};

typedef struct motor_response_packet motor_response_packet_t;

#pragma pack()

inline uint8_t get_motor_packet_data_size(motor_command_packet_t *ptr)
{
	motor_packet_header_t *packetHeader = (motor_packet_header_t *)ptr;

	return packetHeader->size;
}

inline uint8_t get_motor_packet_total_size(motor_command_packet_t *ptr)
{
	const uint8_t dataSize = get_motor_packet_data_size(ptr);

	// Syncword + size
	const uint8_t headerSize = 2;
	return dataSize + headerSize + sizeof(motor_checksum_t);
}

inline uint8_t get_motor_packet_command_id(motor_command_packet_t *ptr)
{
	motor_packet_header_t *packetHeader = (motor_packet_header_t *)ptr;
	return packetHeader->commandId;
}

inline uint16_t get_motor_packet_checksum(motor_command_packet_t *ptr)
{
	uint8_t dataSize = get_motor_packet_data_size(ptr);
	uint8_t *crcPtr = (uint8_t*)ptr + dataSize + 2;
	return *((uint16_t *)(crcPtr));
}

inline uint8_t get_motor_response_packet_command_state(motor_response_packet_t *ptr)
{
	return ptr->result;
}

inline uint8_t *get_motor_response_packet_data(motor_response_packet_t *ptr)
{
	return ptr->args;
}




#endif