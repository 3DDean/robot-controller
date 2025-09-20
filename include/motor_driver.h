
#include <stdint.h>
typedef uint8_t motor_identifier;
void set_motor_velocity(uint8_t identifier, float velocity);

void motor_driver_init();
void motor_driver_task();
