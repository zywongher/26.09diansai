#ifndef __PID_H
#define __PID_H

#include "main.h"

typedef struct
{
  float kp, ki, kd; 						      // 三个静态系数
  float change_p, change_i, change_d;	          // 三个动态参数
  float error, last_error; 						  // 误差、之前误差
  float max_change_i; 							  // 积分限幅
  float output, max_output; 				      // 输出、输出限幅
  int target;                                     // 目标
}PID;

void pid_init(PID* pid, float p, float i, float d, float maxI, float maxOut, int target);

float pid_calc(PID *pid, float target, float current);





#endif
