#include "Encoder.h"

volatile int32_t Encoder1_PulseNum;  // 电机1编码器总脉冲数
volatile int32_t Encoder2_PulseNum;  // 电机2编码器总脉冲数

volatile float Encoder1_SpeedMM;             // 电机1速度 dm/s
volatile float Encoder2_SpeedMM;             // 电机2速度 dm/s

volatile float Encoder1_MileageMM;           // 电机1累计里程 dm
volatile float Encoder2_MileageMM;           // 电机2累计里程 dm
volatile float MileageAverage;               // 平均里程

void Encoder_Init(void)
{
    // 必须设置：编码器中断优先级最高
    NVIC_SetPriority(Encoder_INT_IRQN, 0);
    NVIC_EnableIRQ(Encoder_INT_IRQN);  // 使能编码器所在GPIO组的中断
}

//A相引脚上升沿 或 B相引脚下降沿时 就会进入这个函数
void GROUP1_IRQHandler(void)
{
    // MSPM0 黄金规则：先读中断状态 → 立即清中断 → 再处理
    uint32_t GPIO_INTStatus = DL_GPIO_getEnabledInterruptStatus(Encoder_PORT,Encoder_Motor_E1A_PIN|Encoder_Motor_E1B_PIN|Encoder_Motor_E2A_PIN|Encoder_Motor_E2B_PIN);
    // 清除所有编码器引脚的中断标志位
    DL_GPIO_clearInterruptStatus(Encoder_PORT,Encoder_Motor_E1A_PIN|Encoder_Motor_E1B_PIN|Encoder_Motor_E2A_PIN|Encoder_Motor_E2B_PIN);
    // ==================== 电机1 编码器处理 ====================
    if((GPIO_INTStatus & Encoder_Motor_E1A_PIN) == Encoder_Motor_E1A_PIN)
    {
        // 此时A上升沿 同时读取B相的电平,判断正反转
        if(!DL_GPIO_readPins(Encoder_PORT,Encoder_Motor_E1B_PIN))// 如果 B相 是低电平 0
        {
            Encoder1_PulseNum--; 
        }
        else// 如果 B相 是高电平 1
        {
            Encoder1_PulseNum++;  
        }
    }
    else if ((GPIO_INTStatus & Encoder_Motor_E1B_PIN) == Encoder_Motor_E1B_PIN)
    {
        // 此时B下降沿 同时读取A相的电平,判断正反转
        if(!DL_GPIO_readPins(Encoder_PORT,Encoder_Motor_E1A_PIN))// 如果 A相 是低电平 0
        {
            Encoder1_PulseNum--;  
        }
        else// 如果 A相 是高电平 1
        {
            Encoder1_PulseNum++;  
        }
    }
    // ==================== 电机2 编码器处理 ====================
    if ((GPIO_INTStatus & Encoder_Motor_E2A_PIN) == Encoder_Motor_E2A_PIN)
    {
        // 此时A上升沿 同时读取B相的电平,判断正反转
        if(!DL_GPIO_readPins(Encoder_PORT,Encoder_Motor_E2B_PIN))// 如果 B相 是低电平 0
        {
            Encoder2_PulseNum++;  
        }
        else// 如果 B相 是高电平 1
        {
            Encoder2_PulseNum--;  
        }
    }
    else if ((GPIO_INTStatus & Encoder_Motor_E2B_PIN) == Encoder_Motor_E2B_PIN)
    {
        // 此时B下降沿 同时读取A相的电平,判断正反转
        if (!DL_GPIO_readPins(Encoder_PORT,Encoder_Motor_E2A_PIN))// 如果 A相 是低电平 0
        {
            Encoder2_PulseNum++; 
        }
        else// 如果 A相 是高电平 1
        {
            Encoder2_PulseNum--;  
        }
    }
}
void Encoder_Dispose_IT_10MS(void)
{
    Encoder1_SpeedMM = ((float)Encoder1_PulseNum * WheelPerimeterMM / UnitPulseCount);
	Encoder2_SpeedMM = ((float)Encoder2_PulseNum * WheelPerimeterMM / UnitPulseCount);
	/* 计算电机里程 */
	Encoder1_MileageMM += Encoder1_SpeedMM/100.0f;
	Encoder2_MileageMM += Encoder2_SpeedMM/100.0f;
	MileageAverage = (Encoder1_MileageMM+Encoder2_MileageMM)/2;
    //清空脉冲
    Encoder1_PulseNum = 0;
    Encoder2_PulseNum = 0;
}
void MotorMileage_Reset(void)
{
	Encoder1_MileageMM=0;
	Encoder2_MileageMM=0;
	MileageAverage=0;
}
