#ifndef __PID_H
#define __PID_H
//声明一个结构体类型
typedef struct
{
	float target_val;	//目标值
	float actual_val;	//实际值
	float err;			//当前偏差
	float err_last;		//上次偏差
	float err_sum;		//误差累计值
	float Kp,Ki,Kd;		//比例，积分，微分系数
	float output;
	float integral_max; //积分限幅
	float derivative_max;//微分限幅
	float error_enlarge;//误差放大系数
} PID_Struct;

extern PID_Struct Motor1_Speed_PID;   //单速度环系统电机 1 速度环 PID 结构体
extern PID_Struct Motor2_Speed_PID;   
extern PID_Struct Step_Motor_PID;     //步进电机位置式闭环

//声明函数
void PID_Init(void);
float P_realize(PID_Struct * pid,float actual_val);
float PI_realize(PID_Struct * pid,float actual_val);
float PID_realize(PID_Struct * pid,float actual_val);
float PID_Calc(PID_Struct * pid, float actual_val);

#endif
