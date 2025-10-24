#ifndef SYSTEM_CONFIG_INCLUDE
#define SYSTEM_CONFIG_INCLUDE

#define BUFFER_MAX_SIZE 64

#define BUFFER_COUNT 16

#define CALLBACK_STORAGE_SLOTS 8

// Number of motors on the system
#define MOTOR_COUNT 2

// Size of the motor receiving buffer, must be a power of 2
#define MOTOR_RECEIVING_BUFFER_SIZE 64

// Defines how many simultaneous multimotor commands we can issue, must be a power of 2
#define MAX_OUTSTANDING_MULTI_MOTOR_COMMAND_COUNT 2

#define USE_DIFFERENTIAL_DRIVER

#ifdef USE_DIFFERENTIAL_DRIVER

#define DIFFERENTIAL_DRIVER_LEFT_MOTOR 0
#define DIFFERENTIAL_DRIVER_RIGHT_MOTOR 1

#endif

#endif