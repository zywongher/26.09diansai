#include "pid.h"



void pid_init(PID* pid, float p, float i, float d, float maxI, float maxOut, int target)
{
    pid->kp = p;
    pid->ki = i;
    pid->kd = d;
    pid->max_change_i = maxI;
    pid->max_output = maxOut;
    pid->target = target;
}

/****************************************************
功能：PID计算
参数：pid = pid的参数输入
     target = 目标值
     current = 当前值
返回：PID计算后的结果
****************************************************/
float pid_calc(PID *pid, float target, float current)
{
    //用上一次的误差值更新 之前误差last_error
    pid->last_error = pid->error;
    //获取新的误差 = 目标值 - 当前值
    pid->error = target - current;

    //计算比例P = 目标值与实际值之间的误差e
    float pout = pid->error;
    //计算积分I = 误差e的累加
    pid->change_i += pid->error;
    //计算微分D = 当前误差e - 之前的误差last_e
    float dout = pid->error - pid->last_error;

    //积分I 限制不能超过正负最大值
    if(pid->change_i > pid->max_change_i)
    {
      pid->change_i = pid->max_change_i;
    }
    else if(pid->change_i < -pid->max_change_i)
    {
      pid->change_i = -pid->max_change_i;
    }

    //计算输出PID_OUT = （Kp x P）+ （Ki x I）+（Kd x D）
    pid->output = (pid->kp * pout) + (pid->ki * pid->change_i) + (pid->kd * dout);

    //输出 限制不能超过正负最大值
    if(pid->output > pid->max_output) pid->output = pid->max_output;
    else if(pid->output < -pid->max_output) pid->output = -pid->max_output;

    //返回PID计算的结果
    return pid->output;
}

///************************************************
//功能：PID电机定速控制器
//参数：target_speed = 目标值
//返回：对应PID的地址
//************************************************/
//PID motor_speed_control(int target_speed)
//{
//	int PWM;
//    //传入PID静态参数、目标值（目标速度）、当前值（当前编码器获取的实时速度）
//    //PID输出的值为控制信号，传入到PWM变量中
//	PWM = pid_calc( &speed_pid, target_speed, Encoder_L_Get() );
//    //控制信号转为电机实际控制值
//	if( PWM > 0 )//控制信号大于0
//	{
//		set_motor(0, PWM);//顺时针旋转，pwm为旋转速度
//		
//	}
//	else if( PWM < 0 )
//	{
//		PWM = -PWM;//将负数转为正数（例如PWM=-10，则-（-10）=10）
//		set_motor(PWM, 0);//逆时针旋转，pwm为旋转速度
//	}
//	return speed_pid;
//}