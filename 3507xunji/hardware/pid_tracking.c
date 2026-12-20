#include "pid_tracking.h"
#include "motor.h"
#include "ti_msp_dl_config.h"
#include <ti/driverlib/dl_gpio.h>
#include <stdint.h>

/* MUX 通道切换后的建立延时（等待模拟开关和比较器稳定） */
static void mux_settle_delay(void)
{
    for (volatile int __d = 0; __d < 30; __d++);
}

void get_tracking_sensor_values(uint8_t *sensor_values)
{
    sensor_values[0] = DL_GPIO_readPins(Tracking_S1_PORT, Tracking_S1_PIN) ? 0 : 1;
    sensor_values[1] = DL_GPIO_readPins(Tracking_S2_PORT, Tracking_S2_PIN) ? 0 : 1;
    sensor_values[2] = DL_GPIO_readPins(Tracking_S3_PORT, Tracking_S3_PIN) ? 0 : 1;
    sensor_values[3] = DL_GPIO_readPins(Tracking_S4_PORT, Tracking_S4_PIN) ? 0 : 1;
    sensor_values[4] = DL_GPIO_readPins(Tracking_S5_PORT, Tracking_S5_PIN) ? 0 : 1;
    sensor_values[5] = DL_GPIO_readPins(Tracking_S6_PORT, Tracking_S6_PIN) ? 0 : 1;
    sensor_values[6] = DL_GPIO_readPins(Tracking_S7_PORT, Tracking_S7_PIN) ? 0 : 1;
    sensor_values[7] = DL_GPIO_readPins(Tracking_S8_PORT, Tracking_S8_PIN) ? 0 : 1;
}

/* PID巡线参数 */
// #define TRACKING_BASE_SPEED      325.0f  /* 基础速度 mm/s */
float tracking_base_speed = 325.0f;
#define TRACKING_KP              80.0f   /* 比例系数 */
#define TRACKING_KI              0.5f    /* 积分系数 */
#define TRACKING_KD              25.0f   /* 微分系数（原为0，启用D项提供阻尼、抑制震荡） */

/* 限幅参数 */
#define TRACKING_INTEGRAL_MAX    150.0f  /* 积分上限，防止windup */
#define TRACKING_CORRECTION_MAX  230.0f  /* 修正量上限（<BASE_SPEED，避免单轮反转） */
#define CORRECTION_SMOOTH_ALPHA  0.35f   /* 修正量平滑系数 */
#define LOST_LINE_DECAY          0.75f   /* 丢线时误差衰减系数 */

static float tracking_error      = 0.0f;  /* 当前误差 */
static float tracking_last_error  = 0.0f;  /* 上一次误差 */
static float tracking_integral    = 0.0f;  /* 误差积分 */
static float correction_smoothed  = 0.0f;  /* 平滑后的修正量（抑制突变） */

#define LOST_TIMEOUT 50            /* 丢线超时次数，超出后停车 */

static uint16_t lost_count = 0;   /* 连续丢线计数 */

/* 统计检测到黑线的通道数，并存入count；有黑线返回1，无线/全黑返回0 */
static uint8_t check_line(uint8_t *sensor_values, uint8_t *count)
{
    uint8_t i;
    *count = 0;
    for (i = 0; i < 8; i++) {
        if (sensor_values[i]) {
            (*count)++;
        }
    }
    return (*count > 0 && *count < 3) ? 1 : 0;
}

/* 计算加权误差：传感器位置0~7，中心3.5，误差归一化到[-1, 1] */
static float calc_weighted_error(uint8_t *sensor_values, uint8_t count)
{
    int32_t sum = 0;
    uint8_t i;

    for (i = 0; i < 8; i++) {
        if (sensor_values[i]) {
            sum += i;
        }
    }

    /* 加权平均位置 - 3.5（中心），再除以3.5归一化到[-1, 1] */
    return ((float)sum / count - 3.5f) / 3.5f;
}

/* 绝对值（避免引入 math.h） */
static float tracking_abs(float x) {
    return (x >= 0.0f) ? x : -x;
}

extern float dist1;
extern int key_state;

/* 主循环中调用，读取传感器→PID计算→输出给左右轮 */
void pid_tracking_update(void)
{
    uint8_t sensor_values[8];
    uint8_t count;
    float correction;

    get_tracking_sensor_values(sensor_values);

    if (check_line(sensor_values, &count)) 
    {
        /* ── 有线：正常巡线 ── */
        lost_count = 0;
        tracking_error = calc_weighted_error(sensor_values, count);
    } else {
        if(dist1>5850&&key_state==1)
        {
            DL_Timer_stopCounter(PWM_0_INST);
            DL_Timer_stopCounter(COUNT_TIMER_INST);
        }
        // if(dist1>6000&&key_state==3)
        // {
        //     DL_Timer_stopCounter(PWM_0_INST);
        //     DL_Timer_stopCounter(COUNT_TIMER_INST);
        // }
        // lost_count++;
        // if (lost_count >= LOST_TIMEOUT) {
            // tracking_integral   = 0.0f;
            // correction_smoothed = 0.0f;
            // tracking_last_error = 0.0f;
            // motor_set_target_speed(1, 0.0f);
            // motor_set_target_speed(2, 0.0f);
        return;
        
        /* 未超时：误差逐步衰减（而非保持上次值继续转弯） */
        // tracking_error = tracking_last_error * LOST_LINE_DECAY;
    }

    /* ── 积分累加 + 防饱和钳位 ── */
    tracking_integral += tracking_error;
    if (tracking_integral > TRACKING_INTEGRAL_MAX) {
        tracking_integral = TRACKING_INTEGRAL_MAX;
    } else if (tracking_integral < -TRACKING_INTEGRAL_MAX) {
        tracking_integral = -TRACKING_INTEGRAL_MAX;
    }

    /* ── 位置式 PID：P + I + D（D项已启用，提供阻尼抑制震荡）── */
    correction = TRACKING_KP * tracking_error
               + TRACKING_KI * tracking_integral
               + TRACKING_KD * (tracking_error - tracking_last_error);

    tracking_last_error = tracking_error;

    /* ── 修正量限幅：防止单轮反转或速度过高 ── */
    if (correction > TRACKING_CORRECTION_MAX) {
        correction = TRACKING_CORRECTION_MAX;
    } else if (correction < -TRACKING_CORRECTION_MAX) {
        correction = -TRACKING_CORRECTION_MAX;
    }

    /* ── 修正量一阶低通滤波：平滑输出，减少突变冲击 ── */
    correction_smoothed = (1.0f - CORRECTION_SMOOTH_ALPHA) * correction_smoothed
                        + CORRECTION_SMOOTH_ALPHA * correction;

    /* ── 差速输出：左轮 + correction，右轮 - correction ── */
    motor_set_target_speed(1, tracking_base_speed + correction_smoothed);
    motor_set_target_speed(2, tracking_base_speed - correction_smoothed);
}