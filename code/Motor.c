#include "Motor.h"
#include "mytask.h"

// 定义全局变量
float TS_Current1 = 0;  // 电机1当前平滑速度
float TS_Current2 = 0;  // 电机2当前平滑速度
uint8_t TS_Flag = 0;    // 平滑运行标志 0=空闲 1=运行中

// 电机初始化（必须调用）
void Motor_Init(void)
{
    // 拉高 STBY，让 TB6612 工作
    DL_GPIO_setPins(moto_STBY_PORT, moto_STBY_PIN);
    // 上电停止电机
    AIN1_RESET;
    AIN2_RESET;
    BIN1_RESET;
    BIN2_RESET;                                                                                                                                                                          
}
void Motor_Set(int motor1, int motor2)
{
	if(motor1 > 0)
	{
        AIN1_SET; AIN2_RESET;//10
		if(motor1 > 999) motor1 = 999;
        DL_TimerG_setCaptureCompareValue(PWM_AB_INST, motor1, GPIO_PWM_AB_C0_IDX);
	}
	else if(motor1 < 0)      //01
	{
        AIN1_RESET; AIN2_SET;
        motor1 = -motor1;   // 取绝对值
        if(motor1 > 999) motor1 = 999;
        DL_TimerG_setCaptureCompareValue(PWM_AB_INST, motor1, GPIO_PWM_AB_C0_IDX);	
	}
	if(motor2 > 0)           //01
	{
        BIN1_SET; BIN2_RESET;
		if(motor2 > 999) motor2 = 999;
        DL_TimerG_setCaptureCompareValue(PWM_AB_INST, motor2, GPIO_PWM_AB_C1_IDX);
	}
	else if(motor2 < 0)      //10
	{
        BIN1_RESET; BIN2_SET;
		motor2 = -motor2;
        if(motor2 > 999) motor2 = 999;
        DL_TimerG_setCaptureCompareValue(PWM_AB_INST, motor2, GPIO_PWM_AB_C1_IDX);	
	}
	if(motor1 == 0)          //00
	{
        AIN1_RESET; AIN2_RESET;
		DL_TimerG_setCaptureCompareValue(PWM_AB_INST, 0, GPIO_PWM_AB_C0_IDX);
	}
	if(motor2 == 0)          //00
	{
		BIN1_RESET; BIN2_RESET;
		DL_TimerG_setCaptureCompareValue(PWM_AB_INST, 0, GPIO_PWM_AB_C1_IDX);
	}
}
void MotorPidSetSpeed(float Motor1SetSpeed,float Motor2SetSpeed)
{
	Motor1_Speed_PID.target_val=Motor1SetSpeed;
	Motor2_Speed_PID.target_val=Motor2SetSpeed;
	Motor_Set(PID_realize(&Motor1_Speed_PID,Encoder1_SpeedMM),PID_realize(&Motor2_Speed_PID,Encoder2_SpeedMM));
}

//  TS 函数：双电机平滑调速
//  参数1：电机1目标速度
//  参数2：电机2目标速度
void TS(float target1, float target2)
{
    if(Flag.TTS==0)
    {
        if(TS_Flag == 0)
        {
            float current1 = 0;
            float current2 = 0;
            float step_val = 0.2f;
            int cycle_val = 120000;
            while(1)
            {
                // 电机1平滑
                if(current1 < target1) current1 += step_val;
                if(current1 > target1) current1 -= step_val;

                // 电机2平滑
                if(current2 < target2) current2 += step_val;
                if(current2 > target2) current2 -= step_val;

                // 输出
                MotorPidSetSpeed(current1, current2);

                // 延时
                for(int i=0; i<cycle_val; i++);

                // 到达目标退出
                if((current1 == target1 || fabs(current1 - target1) < 0.1) &&
                (current2 == target2 || fabs(current2 - target2) < 0.1))
                {
                    break;
                }
            }

            MotorPidSetSpeed(target1, target2);
        }
        TS_Flag = 1;
        Flag.TTS=1;
    }
}