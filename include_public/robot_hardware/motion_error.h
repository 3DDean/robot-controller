#ifndef ROBOT_HARDWARE_MOTION_ERROR_INCLUDE
#define ROBOT_HARDWARE_MOTION_ERROR_INCLUDE

#include <stdint.h>
#include "robot_hardware/motion_interface.h"

#pragma pack(1)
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
#pragma pack()

#endif