#include "pid_yaw.h"
#include "motor.h"
#include <math.h>

/* ===== PID Parameters (tune these as needed) ===== */
#define YAW_KP           5.0f    // Proportional gain
#define YAW_KI           0.05f   // Integral gain
#define YAW_KD           0.5f    // Derivative gain

#define YAW_DEAD_ZONE    1.0f    // Stop motors when error < ±1 degree
#define YAW_MAX_SPEED    400.0f  // Max rotation speed (mm/s) sent to each motor
#define YAW_INTEGRAL_MAX 100.0f  // Anti-windup clamp

/* ===== Static variables ===== */
static float target_yaw = 0.0f;
static float integral   = 0.0f;
static float last_error = 0.0f;

extern float ypr[3];  // ypr[0]=yaw, ypr[1]=pitch, ypr[2]=roll (degrees)


/**
 * @brief  Set the desired yaw angle.
 * @param  yaw  Target yaw in degrees. Any value is accepted;
 *              it will be wrapped internally.
 */
void set_target_yaw(float yaw)
{
    target_yaw = yaw;

    /* Reset PID state so old accumulated error
       doesn't cause a jump at the new setpoint */
    integral   = 0.0f;
    last_error = 0.0f;
}


/**
 * @brief  Call this repeatedly in the main loop.
 *         Reads the current yaw from ypr[0] and adjusts
 *         both motors to turn the car to target_yaw and hold it.
 */
void pid_yaw_control_update(void)
{
    float current_yaw = ypr[0];
    float error, output;

    /* ---- 1. Angle error with wrap-around to [-180, +180] ---- */
    error = target_yaw - current_yaw;
    while (error > 180.0f)  error -= 360.0f;
    while (error < -180.0f) error += 360.0f;

    /* ---- 2. Dead zone: close enough → stop both motors ---- */
    if (fabsf(error) < YAW_DEAD_ZONE) {
        motor_set_target_speed(1, 0);
        motor_set_target_speed(2, 0);
        integral   = 0.0f;
        last_error = 0.0f;
        return;
    }

    /* ---- 3. PID calculation (position form) ---- */
    integral += error;
    if (integral > YAW_INTEGRAL_MAX)  integral = YAW_INTEGRAL_MAX;
    if (integral < -YAW_INTEGRAL_MAX) integral = -YAW_INTEGRAL_MAX;

    float derivative = error - last_error;
    last_error = error;

    output = YAW_KP * error
           + YAW_KI * integral
           + YAW_KD * derivative;

    /* ---- 4. Clamp output ---- */
    if (output > YAW_MAX_SPEED)  output = YAW_MAX_SPEED;
    if (output < -YAW_MAX_SPEED) output = -YAW_MAX_SPEED;

    /* ---- 5. Differential drive ----
       Left wheel  (motor 1): backward
       Right wheel (motor 2): forward
       → car rotates in the direction that increases yaw.
       If the car turns the wrong way, flip the signs below. ---- */
    motor_set_target_speed(1, -output);
    motor_set_target_speed(2,  output);
}
