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
#include "main.h"
#include "stdio.h"
#include "oled_software_i2c.h"
#include "mytask.h" 

int main(void)
{
    SYSCFG_DL_init();
    SysTick_Init();// 初始化系统滴答定时器，用于延时功能
    OLED_Init();
    Interrupt_Init();
    Encoder_Init();
    PID_Init();
    Motor_Init();
    StepMotor_Init();
    UART_IDLE_Init();
    NVIC_EnableIRQ(TIMER_0_INST_INT_IRQN);// 开启定时器0的中断总开关
    NVIC_EnableIRQ(TIMG7_INT_IRQn);       //开启pwm中断
    DL_TimerG_startCounter(TIMER_0_INST); //启动定时器0开始计数
    while (1) 
    {
        OLED_show();
        KEY_Scan();                 //按键检测
        GrayState();                //读取灰度的状态
        if(KEY_GetFlag(KEY0))//按键1
        {
            if(++Param.Key0num>=7) Param.Key0num=0;
        }
        // if(KEY_GetFlag(KEY1))//按键2
        // {
        //     Flag.RF=!Flag.RF;
        //     // Step_Motor_PID.Kd+=0.05;
        // }
        if(KEY_GetFlag(KEY2))//按键3
        {
            if(++Param.Key1num>=2) Param.Key1num=0;
        }
        // if(KEY_GetFlag(KEY3))//按键4
        // {
        //     if(++circles>=6)
        //         circles=1;
        //     // Step_Motor_PID.Ki+=0.001;
        // }
        if(KEY_GetFlag(KEY4))//按键4
        {
            DL_GPIO_togglePins(JDQ_PORT, JDQ_NO_PIN);
            // MotorPidSetSpeed(3,3);
        }
		if(Param.Key1num == 1)
		{
			if(Param.Key0num == 1)
			{
				task1();
			}
			if(Param.Key0num == 2)
			{
				task2();
			}
			if(Param.Key0num == 3)
			{
				task3();			
			}
			if(Param.Key0num == 4)
			{
				task4();			
			}
			if(Param.Key0num == 5)
			{
				task5();			
			}
	    }
    }
}

