#ifndef MOTOR_H
#define MOTOR_H

#include <stdint.h>

#define PI 3.14
//编码器线数
#define MOTOR_XIANSHU 13
//轮胎直径mm
#define MOTOR_LUNTI 65
//减速比
#define MOTOR_JIANSUBI 28

// Motor control functions
void motor_init(uint8_t motor_id);
void motor_init_all();
void motor_set_duty(uint8_t motor_id, int32_t duty);
void motor_set_direction(uint8_t motor_id, uint8_t direction);
void calculate_motor_speed(uint8_t motor_id);
void calculate_motor_distance(uint8_t motor_id);
float get_motor_distance(uint8_t motor_id);
void reset_motor_distance(uint8_t motor_id);
void motor_pid_control_speed(uint8_t motor_id);
void motor_set_target_speed(uint8_t motor_id, float speed);
void Encoder_GPIO_Handler(void);

extern float motor_distance_1;
extern float motor_distance_2;

#endif // MOTOR_H