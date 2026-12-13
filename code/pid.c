#include "pid.h"
#include <math.h>
PID_Struct Motor1_Speed_PID;   //单速度环系统电机 1 速度环 PID 结构体
PID_Struct Motor2_Speed_PID;   
PID_Struct Step_Motor_PID;
void PID_Init(void)
{
	Motor1_Speed_PID.actual_val=0.0;
	Motor1_Speed_PID.target_val=0.0;
	Motor1_Speed_PID.err=0.0;
	Motor1_Speed_PID.err_last=0.0;
	Motor1_Speed_PID.err_sum=0.0;
	Motor1_Speed_PID.Kp= 147;	
	Motor1_Speed_PID.Ki=13;	
	Motor1_Speed_PID.Kd=1;	
	Motor1_Speed_PID.output=0;
	Motor1_Speed_PID.integral_max=200.0;
	Motor1_Speed_PID.derivative_max=100.0;

	Motor2_Speed_PID.actual_val=0.0;
	Motor2_Speed_PID.target_val=0.0;
	Motor2_Speed_PID.err=0.0;
	Motor2_Speed_PID.err_last=0.0;
	Motor2_Speed_PID.err_sum=0.0;
	Motor2_Speed_PID.Kp= 147;   //142    135  115
	Motor2_Speed_PID.Ki= 13;     //12     1.5  8
	Motor2_Speed_PID.Kd=1;    //1.35   8    0.2
	Motor2_Speed_PID.output=0;
	Motor2_Speed_PID.integral_max=200.0;
	Motor2_Speed_PID.derivative_max=100.0;

	Step_Motor_PID.actual_val=0.0;
	Step_Motor_PID.target_val=0.0;
	Step_Motor_PID.err=0.0;
	Step_Motor_PID.err_last=0.0;
	Step_Motor_PID.err_sum=0.0;
	Step_Motor_PID.Kp= 0.28;  //0.3
	Step_Motor_PID.Ki= 0.0;     
	Step_Motor_PID.Kd= 0.1;  //0.1 
	Step_Motor_PID.integral_max=4;
	Step_Motor_PID.derivative_max=2;
	Step_Motor_PID.output=0;
}

float P_realize(PID_Struct * pid,float actual_val)
{
	pid->actual_val = actual_val;//传递真实值
	pid->err = pid->target_val - pid->actual_val;//当前误差=目标值-真实值
	//比例控制调节 输出=Kp*当前误差
	pid->actual_val = pid->Kp*pid->err;
	return pid->actual_val;
}
float PI_realize(PID_Struct * pid,float actual_val)
{
	pid->actual_val = actual_val;//传递真实值
	pid->err = pid->target_val - pid->actual_val;//当前误差=目标值-真实值
	pid->err_sum += pid->err;//误差累计值 = 当前误差累计和
	//使用PI控制 输出=Kp*当前误差+Ki*误差累计值
	pid->actual_val = pid->Kp*pid->err + pid->Ki*pid->err_sum;
	return pid->actual_val;
}
// PID控制函数
float PID_realize(PID_Struct * pid, float actual_val)
{
    pid->actual_val = actual_val;
	// // 当目标速度为0时，重置积分和误差
	if(pid->target_val == 0)
	{
		pid->err_sum = 0;
		pid->err_last = 0;// 当目标速度为0时，重置积分和误差
	}    
	//计算误差：目标值 - 当前值 = 还差多少
    pid->err = pid->target_val - pid->actual_val;

    //误差累加（用来消除静差，让值精准到达目标）
    pid->err_sum += pid->err;
    // 计算积分项
    volatile float I = pid->Ki * pid->err_sum;
    // 积分限幅
    if(I > pid->integral_max)       I = pid->integral_max;
    else if(I < -pid->integral_max) I = -pid->integral_max;  

    //输出    
    pid->output = pid->Kp*pid->err                     // 比例项
                +I                        			   // 积分项
                + pid->Kd*(pid->err - pid->err_last);  // 微分项

    //保存本次误差，给下一次计算微分用
    pid->err_last = pid->err;
    // 总PWM限幅 0~1000
    if(pid->output >=999.0f)  pid->output = 999.0f;
    if(pid->output < -999.0f)  pid->output = -999.0f;
    return pid->output;
}


// //步进电机位置PID计算
// float PID_Calc(PID_Struct * pid, float actual_val)
// {
//     pid->actual_val = actual_val;
//     pid->err =-(pid->target_val - pid->actual_val) ;//目标-实际，>0逆时针转 <0顺时针转
// 	// 当在最小内环时，重置积分和误差
// 	if(pid->err>=-1 && pid->err<=1)
// 	{
// 		pid->err_sum = 0;
// 		pid->err_last = 0;// 当误差很小时，重置积分和误差
// 		return 0.0f;      // 到位后输出0,转速为0
// 	}    
//     pid->err_sum += pid->err;
//     //积分限幅
//     volatile float I = pid->Ki * pid->err_sum;
//     if(I > pid->integral_max)       I = pid->integral_max;
//     else if(I < -pid->integral_max) I = -pid->integral_max;  
// 	//微分限幅
//     volatile float D = pid->Kd * (pid->err - pid->err_last);
//     if(D > pid->derivative_max)       D = pid->derivative_max;
//     else if(D < -pid->derivative_max) D = -pid->derivative_max;  
//     //输出    
//     pid->output = pid->Kp*pid->err           // 比例项
//                 + I                        	 // 积分项
//                 + D; 						 // 微分项
//     pid->err_last = pid->err;
//     //限幅成速度范围（-20 ~ 20 转/分钟）
//     if(pid->output >= 20.0f)  pid->output =  20.0f;
//     if(pid->output < -20.0f)  pid->output = -20.0f;
//     return pid->output;
// }
//步进电机位置PID计算 —— 已改 微分先行（停车稳、不抖动、不冲出）
float PID_Calc(PID_Struct * pid, float actual_val)
{
    // 保存上一次的实际值（用于微分先行）
    float last_actual = pid->actual_val;
    
    pid->actual_val = actual_val;
    pid->err = -(pid->target_val - pid->actual_val); // 误差不变

    // 当在最小内环时，重置积分和误差
    if(pid->err >= -1 && pid->err <= 1)
    {
        pid->err_sum = 0;
        pid->err_last = 0;
        return 0.0f;      // 到位后输出0，停车
    }

    pid->err_sum += pid->err;

    // 积分限幅
    volatile float I = pid->Ki * pid->err_sum;
    if(I > pid->integral_max)        I = pid->integral_max;
    else if(I < -pid->integral_max)  I = -pid->integral_max;

    // ====================== 微分先行（关键修改）======================
    // D 不再算误差，只算 实际值变化，实现阻尼制动
    volatile float D = pid->Kd * (pid->actual_val - last_actual);

    // 微分限幅（保留）
    if(D > pid->derivative_max)      D = pid->derivative_max;
    else if(D < -pid->derivative_max) D = -pid->derivative_max;

    // 输出
    pid->output = pid->Kp * pid->err
                + I
                + D;  // 注意这里是 减 D！！！

    // 保存上一次误差（给积分用）
    pid->err_last = pid->err;

    // 速度限幅
    if(pid->output >= 20.0f)   pid->output =  20.0f;
    if(pid->output < -20.0f)   pid->output = -20.0f;

    return pid->output;
}