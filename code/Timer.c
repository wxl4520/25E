#include "Timer.h"

// 定时器0 中断服务函数
void TIMER_0_INST_IRQHandler(void)
{
    switch (DL_TimerG_getPendingInterrupt(TIMER_0_INST)) 
    {
        case DL_TIMER_IIDX_ZERO:    //10ms
            Encoder_Dispose_IT_10MS();  //编码器计数脉冲        
        	Motor_Set(PID_realize(&Motor1_Speed_PID,Encoder1_SpeedMM),PID_realize(&Motor2_Speed_PID,Encoder2_SpeedMM));
            if (Flag.xunji==1) 
            {
                Gray_forward();
            } 
            if(Flag.step_pid==1)
            {
                Step_MotorPidSet(163);
            }
            zhuizhong(); 
        break;
        // 其他中断不管
        default:
            break;
    }
}

// 电机1 PWM 中断
void TIMG7_IRQHandler(void)
{
    // 读取中断状态，同时自动清除中断标志
    switch(DL_TimerG_getPendingInterrupt(TIMG7))
    {
        case DL_TIMER_IIDX_ZERO:
            if(target_pulse1 > 0)
            {
                target_pulse1--;
                if(target_pulse1 == 0)
                {
                    StepMotor_SetRPM(1, 0);  // 电机1停          
                }
            }
            break;
        default:
            break;
    }
}

// // 电机2 PWM 中断同理
// void TIMG8_IRQHandler(void)
// {
//     switch(DL_TimerG_getPendingInterrupt(TIMG8))
//     {
//         case DL_TIMER_IIDX_ZERO:
//             if(target_pulse2 > 0)
//             {
//                 target_pulse2--;
//                 if(target_pulse2 == 0)
//                 {
//                     StepMotor_SetRPM(2, 0); // 电机2停 
//                     if(target_pulse1 == 0)
//                     {
//                         Flag.Angle = 2;
//                     }
//                 }
//             }
//             break;
//         default:
//             break;
//     }
// }