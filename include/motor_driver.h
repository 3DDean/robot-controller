
#include <stdint.h>
typedef uint8_t motor_identifier;
void set_motor_velocity(uint8_t identifier, float velocity);

int arm_motor_command();
int disarm_motor_command();

int set_motion_control_method_motor_command(uint8_t motionMethod);

int set_modulation_method_motor_command(uint8_t modulationMethod);

void motor_driver_init();
void motor_driver_task();
