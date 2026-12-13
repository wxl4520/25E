#include "Step_Motor.h"

//记录当前要发的脉冲数
volatile  int32_t target_pulse1 = 0;
volatile  float Fre = 0;
volatile  float RPM;    //实时速度

void StepMotor_Init(void)
{
    // 1. 使能PWM定时器TIM7
    DL_TimerG_startCounter(PWM_STEP_INST);

    // 2. 初始状态：失能电机（防止上电乱转）
    DL_GPIO_clearPins(Step_Motor_PORT, Step_Motor_EN1_PIN);

    // 3. 初始占空比=0
    DL_TimerG_setCaptureCompareValue(PWM_STEP_INST,  0, GPIO_PWM_STEP_C0_IDX);
} 

void StepMotor_SetRPM(uint8_t motor, float rpm) 
{
    RPM=rpm;
    //计算目标脉冲频率
    float freq = fabsf(rpm) * STEPS_PER_REV / 60.0f;
    Fre=freq;
    //选择电机，执行方向、使能、PWM配置
    if(motor == 1)
    {
        if(rpm > 0)
        {
            DL_GPIO_setPins(Step_Motor_PORT, Step_Motor_EN1_PIN);  // 使能
            DIR1_F;  // 顺时针
        }
        else if(rpm < 0)
        {
            DL_GPIO_setPins(Step_Motor_PORT, Step_Motor_EN1_PIN);  // 使能
            DIR1_R;  // 逆时针
        }
        else
        {
            DL_GPIO_clearPins(Step_Motor_PORT, Step_Motor_EN1_PIN);  // 失能
            DL_TimerG_setLoadValue(PWM_STEP_INST, 0);
            DL_TimerG_setCaptureCompareValue(PWM_STEP_INST, 0, GPIO_PWM_STEP_C0_IDX);
            return;  // 转速为0，直接退出，不计算PWM
        }

        // 计算电机1 PWM周期（80MHz时钟）
        uint32_t period = (uint32_t)(80000000.0f / (freq*200)) - 1;
        if(period > 65535) period = 65535;

        // 设置PWM
        DL_TimerG_setLoadValue(PWM_STEP_INST, period);
        DL_TimerG_setCaptureCompareValue(PWM_STEP_INST, period / 2, GPIO_PWM_STEP_C0_IDX);
    }
    // else if(motor == 2)
    // {
    //     if(rpm > 0)
    //     {
    //         DL_GPIO_setPins(Step_Motor_PORT, Step_Motor_EN2_PIN);  // 使能
    //         DIR2_F;  // 顺时针
    //     }
    //     else if(rpm < 0)
    //     {
    //         DL_GPIO_setPins(Step_Motor_PORT, Step_Motor_EN2_PIN);  // 使能
    //         DIR2_R;  // 逆时针
    //     }
    //     else
    //     {
    //         DL_GPIO_clearPins(Step_Motor_PORT, Step_Motor_EN2_PIN);  // 失能
    //         DL_TimerG_setLoadValue(PWM_STEP2_INST, 0);
    //         DL_TimerG_setCaptureCompareValue(PWM_STEP2_INST, 0, GPIO_PWM_STEP2_C1_IDX);
    //         return;  // 转速为0，直接退出，不计算PWM
    //     }

    //     // 计算电机2 PWM周期（40MHz时钟）
    //     uint32_t period = (uint32_t)(40000000.0f / freq) - 1;
    //     if(period > 65535) period = 65535;

    //     // 设置PWM
    //     DL_TimerG_setLoadValue(PWM_STEP2_INST, period);
    //     DL_TimerG_setCaptureCompareValue(PWM_STEP2_INST, period / 2, GPIO_PWM_STEP2_C1_IDX);
    // }
}

// 设置角度水平angle1
void StepMotor_SetAngle(float angle1,float rpm)
{
    if(Flag.Angle==1)//执行一次
    {
        Flag.Angle=0;                                      //重置标志位
        target_pulse1 = (angle1 / 360.0f) * STEPS_PER_REV; //计算目标脉冲
        StepMotor_SetRPM(1, rpm);                          //启动电机
    }
}
//0.2 80000
// 功能：电机1 从 start 平滑过渡到 target
// 参数：start_rpm-起始速度  target_rpm-目标速度  
// step_val-每次变化的步长  cycle_val-空循环次数（越大越慢越丝滑）
void transimit(float start_rpm, float target_rpm, float step_val, int cycle_val)
{
    if(Flag.TS==0)
    {
        float current = start_rpm;
        
        // 同向
        if((target_rpm >=0 && current >=0) || (target_rpm <=0 && current <=0))
        {
            if(target_rpm > current)
            {
                for(; current < target_rpm; current += step_val)
                {
                    StepMotor_SetRPM(1, current);

                    // 空循环延时
                    for(int i=0; i<cycle_val; i++);
                }
            }
            else
            {
                for(; current > target_rpm; current -= step_val)
                {
                    StepMotor_SetRPM(1, current);
                    for(int i=0; i<cycle_val; i++);
                }
            }
        }
        // 反向（必须先到0，再反向）
        else
        {
            // 第一步：减速到0
            if(current > 0)
            {
                for(; current > 0; current -= step_val)
                {
                    StepMotor_SetRPM(1, current);
                    for(int i=0; i<cycle_val; i++);
                }
            }
            else
            {
                for(; current < 0; current += step_val)
                {
                    StepMotor_SetRPM(1, current);
                    for(int i=0; i<cycle_val; i++);
                }
            }

            StepMotor_SetRPM(1, 0);
            
            // 第二步：从0加速到目标
            current = 0;
            if(target_rpm > 0)
            {
                for(; current < target_rpm; current += step_val)
                {
                    StepMotor_SetRPM(1, current);
                    for(int i=0; i<cycle_val; i++);
                }
            }
            else
            {
                for(; current > target_rpm; current -= step_val)
                {
                    StepMotor_SetRPM(1, current);
                    for(int i=0; i<cycle_val; i++);
                }
            }
        }
        StepMotor_SetRPM(1, target_rpm);
    }
    Flag.TS=1;
}

void Step_MotorPidSet(float trage_x)
{
    Step_Motor_PID.target_val=trage_x; // 目标X
    // PID计算 + 输出速度给步进电机
    StepMotor_SetRPM(1,PID_Calc(&Step_Motor_PID,actual_x));
}
