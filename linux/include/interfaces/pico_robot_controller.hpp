#pragma once
#include <cstdint>

// namespace pico_robot_controller
// {
#define MOTOR_COUNT 2

const char *get_robot_command_name_string(uint8_t command);

const char *get_robot_response_state_string(uint8_t state);

// }