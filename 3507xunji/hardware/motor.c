#include "motor.h"
#include "ti_msp_dl_config.h"
#include <ti/driverlib/dl_timer.h> // 定时器相关函数声明
#include <ti/driverlib/dl_gpio.h>  // GPIO 相关函数（如果确需使用）
#include <stdint.h>

void motor_init(uint8_t motor_id) 
{
    // Initialize the timer and GPIO for the specified motor
    if (motor_id == 1) {
        DL_Timer_startCounter(PWM_0_INST);
        DL_GPIO_setPins(XINX_PORT, XINX_AIN1_PIN);
        DL_GPIO_setPins(XINX_PORT, XINX_AIN2_PIN);
        DL_Timer_setCaptureCompareValue(PWM_0_INST, 0, GPIO_PWM_0_C0_IDX);
    } else if (motor_id == 2) {
        DL_Timer_startCounter(PWM_0_INST);
        DL_GPIO_setPins(XINX_PORT, XINX_BIN1_PIN);
        DL_GPIO_setPins(XINX_PORT, XINX_BIN2_PIN);
        DL_Timer_setCaptureCompareValue(PWM_0_INST, 0, GPIO_PWM_0_C1_IDX);
    }

    NVIC_EnableIRQ(Encoder_INT_IRQN);//使能输入上边沿外部中断
    DL_Timer_startCounter(MOTOR_PID_TIMER_INST);//定时器开始计数
    NVIC_EnableIRQ(MOTOR_PID_TIMER_INST_INT_IRQN);//使能定时器中断(计算速度)
}

void motor_init_all()
{
    motor_init(1);
    motor_init(2);
}

/* duty 改为有符号类型，使下限检查生效；内部传参时转为无符号 */
void motor_set_duty(uint8_t motor_id, int32_t duty)
{
    if (duty > 1600) {
        duty = 1600;
    }
    if (duty < 0) {
        duty = 0;
    }

    if (motor_id == 1) {
        DL_Timer_setCaptureCompareValue(PWM_0_INST, (uint32_t)duty, GPIO_PWM_0_C0_IDX);
    } else if (motor_id == 2) {
        DL_Timer_setCaptureCompareValue(PWM_0_INST, (uint32_t)duty, GPIO_PWM_0_C1_IDX);
    }
}


// direction: 0 停止 1 正转 2 反转
void motor_set_direction(uint8_t motor_id, uint8_t direction) 
{
    if (motor_id == 1) {
        if (direction == 0) {
            DL_GPIO_setPins(XINX_PORT, XINX_AIN1_PIN);
            DL_GPIO_setPins(XINX_PORT, XINX_AIN2_PIN);
        } else if (direction == 1) {
            DL_GPIO_setPins(XINX_PORT, XINX_AIN1_PIN);
            DL_GPIO_clearPins(XINX_PORT, XINX_AIN2_PIN);
        } else if (direction == 2) {
            DL_GPIO_clearPins(XINX_PORT, XINX_AIN1_PIN);
            DL_GPIO_setPins(XINX_PORT, XINX_AIN2_PIN);
        }
    } else if (motor_id == 2) {
        if (direction == 0) {
            DL_GPIO_setPins(XINX_PORT, XINX_BIN1_PIN);
            DL_GPIO_setPins(XINX_PORT, XINX_BIN2_PIN);
        } else if (direction == 1) {
            DL_GPIO_setPins(XINX_PORT, XINX_BIN1_PIN);
            DL_GPIO_clearPins(XINX_PORT, XINX_BIN2_PIN);
        } else if (direction == 2) {
            DL_GPIO_clearPins(XINX_PORT, XINX_BIN1_PIN);
            DL_GPIO_setPins(XINX_PORT, XINX_BIN2_PIN);
        }
    }
}



int E1A_count = 0; //电机编码器记录上升沿次数
int E2A_count = 0;
float motor_speed_1 = 0.0f; //电机转速 mm/s
float motor_speed_2 = 0.0f; //电机转速 mm/s
float motor_speed_filtered_1 = 0.0f;  // 滤波后的值
float motor_speed_filtered_2 = 0.0f;
float motor_distance_1 = 0.0f;     // 电机1累计行驶距离 mm
float motor_distance_2 = 0.0f;     // 电机2累计行驶距离 mm

//电机编码器中断处理（由 GROUP1_IRQHandler 调用）
void Encoder_GPIO_Handler(void)
{

     uint32_t pending = DL_GPIO_getRawInterruptStatus(GPIOB,
        Encoder_E1A_PIN | Encoder_E2A_PIN);

    if (pending & Encoder_E1A_PIN) {
        if (DL_GPIO_readPins(Encoder_E1B_PORT, Encoder_E1B_PIN)) {
            E1A_count++;
        } else {
            E1A_count--;
        }
        DL_GPIO_clearInterruptStatus(GPIOB, Encoder_E1A_PIN);
    }

    if (pending & Encoder_E2A_PIN) {
        if (DL_GPIO_readPins(Encoder_E2B_PORT, Encoder_E2B_PIN)) {
            E2A_count--;
        } else {
            E2A_count++;
        }
        DL_GPIO_clearInterruptStatus(GPIOB, Encoder_E2A_PIN);
    }
}

void calculate_motor_speed(uint8_t motor_id) 
{
    // Calculate the motor speed based on the encoder count
    if (motor_id == 1) {
        float raw_speed = (E1A_count / ((float)MOTOR_XIANSHU*MOTOR_JIANSUBI)) * (PI * MOTOR_LUNTI) * 50;
        motor_speed_filtered_1 = 0.7f * motor_speed_filtered_1 + 0.3f * raw_speed;  // 低通滤波
        motor_speed_1 = motor_speed_filtered_1;  // PID 用滤波后的值
        E1A_count = 0;
    }
    if(motor_id == 2) {
        float raw_speed = (E2A_count / ((float)MOTOR_XIANSHU*MOTOR_JIANSUBI)) * (PI * MOTOR_LUNTI) * 50;
        motor_speed_filtered_2 = 0.7f * motor_speed_filtered_2 + 0.3f * raw_speed;
        motor_speed_2 = motor_speed_filtered_2;
        E2A_count = 0; // Reset count after calculation
    }
}

void calculate_motor_distance(uint8_t motor_id)
{
    /* 每 20ms 调用一次，将本周期编码器脉冲数换算为行驶距离并累加 */
    /* 注意：必须在 calculate_motor_speed 之前调用，否则 count 已被清零 */
    float pulse_distance = (PI * MOTOR_LUNTI) / ((float)MOTOR_XIANSHU * MOTOR_JIANSUBI);

    if (motor_id == 1) {
        motor_distance_1 += pulse_distance * (E1A_count >= 0 ? E1A_count : -E1A_count);
    } else if (motor_id == 2) {
        motor_distance_2 += pulse_distance * (E2A_count >= 0 ? E2A_count : -E2A_count);
    }
}

float get_motor_distance(uint8_t motor_id)
{
    if (motor_id == 1) {
        return motor_distance_1;
    } else if (motor_id == 2) {
        return motor_distance_2;
    }
    return 0.0f;
}

void reset_motor_distance(uint8_t motor_id)
{
    if (motor_id == 1) {
        motor_distance_1 = 0.0f;
    } else if (motor_id == 2) {
        motor_distance_2 = 0.0f;
    }
}

float kp = 4.0f; // Proportional gain
float ki = 0.1f; // Integral gain
float kd = 0.5f; // Derivative gain

int16_t PWMA_duty = 0; // Current PWM duty cycle
int16_t PWMB_duty = 0; // Current PWM duty cycle for motor 2
float target_speed_1 = 0.0f; // Desired speed in mm/s
float target_speed_2 = 0.0f; // Desired speed in mm/s
float last_error_1 = 0.0f; // Last error for integral calculation
float last_error_2 = 0.0f; // Last error for integral calculation
float prev_error_1 = 0.0f; // Previous error for derivative calculation
float prev_error_2 = 0.0f; // Previous error for derivative calculation
float current_error_1 = 0.0f; // Current error for integral calculation
float current_error_2 = 0.0f; // Current error for integral calculation

/* ── 目标速度平滑（一阶低通，避免目标突变造成冲击）── */
#define TARGET_SMOOTH_ALPHA  0.25f   /* 平滑系数（越小越平滑、响应越慢） */
static float target_smooth_1 = 0.0f;
static float target_smooth_2 = 0.0f;

/* ── 死区与限幅 ── */
#define MOTOR_MAX_DUTY       1600
#define MOTOR_DEAD_ZONE      4.0f    /* 速度误差死区 mm/s，防止低速"抽搐" */

/* 绝对值（避免引入 math.h） */
static float pid_abs(float x) {
    return (x >= 0.0f) ? x : -x;
}

void motor_set_target_speed(uint8_t motor_id, float speed) 
{
    if (motor_id == 1) {
        target_speed_1 = speed;
    } else if (motor_id == 2) {
        target_speed_2 = speed;
    }
}

void motor_pid_control_speed(uint8_t motor_id)
{
    if (motor_id == 1) {
        /* ── 目标速度一阶低通滤波：避免目标突变造成冲击 ── */
        target_smooth_1 = (1.0f - TARGET_SMOOTH_ALPHA) * target_smooth_1
                        + TARGET_SMOOTH_ALPHA * target_speed_1;

        current_error_1 = target_smooth_1 - motor_speed_1;

        /* ── 死区：误差过小不调节，防止低速"抽搐" ── */
        if (pid_abs(current_error_1) < MOTOR_DEAD_ZONE) {
            current_error_1 = 0.0f;
        }

        /* ── 增量式 PID ── */
        float p_term = kp * (current_error_1 - last_error_1);
        float i_term = ki * current_error_1;
        float d_term = kd * (current_error_1 - 2.0f * last_error_1 + prev_error_1);
        int16_t delta = (int16_t)(p_term + i_term + d_term);

        /* ── 抗积分饱和：输出已饱和时不再同向累加 ── */
        if ((PWMA_duty >= MOTOR_MAX_DUTY && delta > 0) ||
            (PWMA_duty <= -MOTOR_MAX_DUTY && delta < 0)) {
            delta = 0;
        }

        PWMA_duty += delta;

        /* ── 输出限幅 ── */
        if (PWMA_duty > MOTOR_MAX_DUTY)  PWMA_duty = MOTOR_MAX_DUTY;
        if (PWMA_duty < -MOTOR_MAX_DUTY) PWMA_duty = -MOTOR_MAX_DUTY;

        prev_error_1 = last_error_1;
        last_error_1 = current_error_1;

        /* ── 方向和占空比输出 ── */
        if (PWMA_duty > 0) {
            motor_set_direction(1, 1);
            motor_set_duty(1, PWMA_duty);
        } else if (PWMA_duty < 0) {
            motor_set_direction(1, 2);
            motor_set_duty(1, -PWMA_duty);
        } else {
            motor_set_direction(1, 0);
            motor_set_duty(1, 0);
        }
    }
    else if (motor_id == 2) {
        /* ── 目标速度一阶低通滤波 ── */
        target_smooth_2 = (1.0f - TARGET_SMOOTH_ALPHA) * target_smooth_2
                        + TARGET_SMOOTH_ALPHA * target_speed_2;

        current_error_2 = target_smooth_2 - motor_speed_2;

        /* ── 死区 ── */
        if (pid_abs(current_error_2) < MOTOR_DEAD_ZONE) {
            current_error_2 = 0.0f;
        }

        /* ── 增量式 PID ── */
        float p_term = kp * (current_error_2 - last_error_2);
        float i_term = ki * current_error_2;
        float d_term = kd * (current_error_2 - 2.0f * last_error_2 + prev_error_2);
        int16_t delta = (int16_t)(p_term + i_term + d_term);

        /* ── 抗积分饱和 ── */
        if ((PWMB_duty >= MOTOR_MAX_DUTY && delta > 0) ||
            (PWMB_duty <= -MOTOR_MAX_DUTY && delta < 0)) {
            delta = 0;
        }

        PWMB_duty += delta;

        /* ── 输出限幅 ── */
        if (PWMB_duty > MOTOR_MAX_DUTY)  PWMB_duty = MOTOR_MAX_DUTY;
        if (PWMB_duty < -MOTOR_MAX_DUTY) PWMB_duty = -MOTOR_MAX_DUTY;

        prev_error_2 = last_error_2;
        last_error_2 = current_error_2;

        /* ── 方向和占空比输出 ── */
        if (PWMB_duty > 0) {
            motor_set_direction(2, 1);
            motor_set_duty(2, PWMB_duty);
        } else if (PWMB_duty < 0) {
            motor_set_direction(2, 2);
            motor_set_duty(2, -PWMB_duty);
        } else {
            motor_set_direction(2, 0);
            motor_set_duty(2, 0);
        }
    }
}

//编码器定时器每20ms中断一次，计算电机转速+控制电机速度
void MOTOR_PID_TIMER_INST_IRQHandler()
{
    switch(DL_Timer_getPendingInterrupt(MOTOR_PID_TIMER_INST))
    {
        case DL_TIMER_IIDX_LOAD:
            calculate_motor_distance(1);
            calculate_motor_distance(2);
            calculate_motor_speed(1);
            calculate_motor_speed(2);
            motor_pid_control_speed(1);
            motor_pid_control_speed(2);
            break;
        default:
            break;
    }
}


