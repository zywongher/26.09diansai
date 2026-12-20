/*
 * Copyright (c) 2021, Texas Instruments Incorporated
 * All rights reserved.
 *
 * Redistribution and use in source and binary forms, with or without
 * modification, are permitted provided that the following conditions
 * are met:
 *
 * *  Redistributions of source code must retain the above copyright
 *    notice, this list of conditions and the following disclaimer.
 *
 * *  Redistributions in binary form must reproduce the above copyright
 *    notice, this list of conditions and the following disclaimer in the
 *    documentation and/or other materials provided with the distribution.
 *
 * *  Neither the name of Texas Instruments Incorporated nor the names of
 *    its contributors may be used to endorse or promote products derived
 *    from this software without specific prior written permission.
 *
 * THIS SOFTWARE IS PROVIDED BY THE COPYRIGHT HOLDERS AND CONTRIBUTORS "AS IS"
 * AND ANY EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT LIMITED TO,
 * THE IMPLIED WARRANTIES OF MERCHANTABILITY AND FITNESS FOR A PARTICULAR
 * PURPOSE ARE DISCLAIMED. IN NO EVENT SHALL THE COPYRIGHT OWNER OR
 * CONTRIBUTORS BE LIABLE FOR ANY DIRECT, INDIRECT, INCIDENTAL, SPECIAL,
 * EXEMPLARY, OR CONSEQUENTIAL DAMAGES (INCLUDING, BUT NOT LIMITED TO,
 * PROCUREMENT OF SUBSTITUTE GOODS OR SERVICES; LOSS OF USE, DATA, OR PROFITS;
 * OR BUSINESS INTERRUPTION) HOWEVER CAUSED AND ON ANY THEORY OF LIABILITY,
 * WHETHER IN CONTRACT, STRICT LIABILITY, OR TORT (INCLUDING NEGLIGENCE OR
 * OTHERWISE) ARISING IN ANY WAY OUT OF THE USE OF THIS SOFTWARE,
 * EVEN IF ADVISED OF THE POSSIBILITY OF SUCH DAMAGE.
 */

#include "ti_msp_dl_config.h"
#include "motor.h"
#include "stdio.h"
#include "pid_tracking.h"

#include "oled_hardware_i2c.h"
#include "clock.h"
#include "interrupt.h"

uint8_t oled_buffer[32];
int oled_time=0;
volatile uint8_t oled_refresh_flag = 1;

float dist1 = 0.0f;  // 左轮距离 mm
float dist2 = 0.0f;  // 右轮距离 mm

int key_state=0;

int main(void)
{
    SYSCFG_DL_init();

    SysTick_Init();//delay_ms初始化
    Interrupt_Init();//使能全部中断
    
    OLED_Init();
    motor_init_all();
    
    while (1) {
        if (DL_GPIO_readPins(KEY_key_1_PORT, KEY_key_1_PIN) == 0) {
            tracking_base_speed = 325.0f;
            key_state=1;
            break;
        }
        if (DL_GPIO_readPins(KEY_key_3_PORT, KEY_key_3_PIN) == 0) {
            tracking_base_speed = 200.0f;
            key_state=3;
            break;
        }
    }


    DL_Timer_startCounter(COUNT_TIMER_INST);//开启OLED+计时定时器
    NVIC_EnableIRQ(COUNT_TIMER_INST_INT_IRQN);

    DL_Timer_startCounter(TRACKING_TIMER_INST);//开启循迹定时器
    NVIC_EnableIRQ(TRACKING_TIMER_INST_INT_IRQN);

    while (1) {
        if(oled_refresh_flag)
        {
            OLED_Clear();
            OLED_ShowString(8,2,(uint8_t *)"TIME:",16);
            OLED_ShowNum(50,2,oled_time,3,16);
            OLED_ShowString(8,4,(uint8_t *)"DIS1:",16);
            OLED_ShowNum(56,4,(uint32_t)dist1,5,16);
            OLED_ShowString(8,6,(uint8_t *)"DIS2:",16);
            OLED_ShowNum(56,6,(uint32_t)dist2,5,16);
            oled_refresh_flag=0;
        }
        if(DL_GPIO_readPins(KEY_key_2_PORT,KEY_key_2_PIN)==0)
        {
            DL_Timer_stopCounter(PWM_0_INST);
            DL_Timer_stopCounter(COUNT_TIMER_INST);
        }
        delay_ms(20);
    }
}

void COUNT_TIMER_INST_IRQHandler()
{
    switch(DL_Timer_getPendingInterrupt(COUNT_TIMER_INST))
    {
        case DL_TIMER_IIDX_LOAD:
            oled_time++;
            oled_refresh_flag=1;
            dist1=get_motor_distance(1);
            dist2=get_motor_distance(2);
            break;
        default:
            break;
    }
}

void TRACKING_TIMER_INST_IRQHandler()
{
    switch(DL_Timer_getPendingInterrupt(TRACKING_TIMER_INST))
    {
        case DL_TIMER_IIDX_LOAD:
            pid_tracking_update();
            break;
        default:
            break;
    }
}



