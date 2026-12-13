#ifndef STEP_MOTOR_H
#define STEP_MOTOR_H

#include "mytask.h"

// 电机参数
#define STEP_ANGLE      1.8f    // 步距角
#define MICRO_STEP      32       // 细分
#define STEPS_PER_REV (360.0f * MICRO_STEP / STEP_ANGLE) //一圈需要的脉冲数,360*32/1.8=6400

//控制方向（F-正转 R—反转）
#define DIR1_F   DL_GPIO_setPins(Step_Motor_PORT, Step_Motor_DIR1_PIN);
#define DIR1_R   DL_GPIO_clearPins(Step_Motor_PORT, Step_Motor_DIR1_PIN);
//PWM定时器参数
#define TIMER_PSC1   200U             //预分频值1，对应你配置的200
#define TIMER_PSC2   200U             //预分频值2，对应你配置的200

void StepMotor_Init(void);
void StepMotor_SetRPM(uint8_t motor, float rpm);
void StepMotor_SetAngle(float angle1,float rpm);
void transimit(float start_rpm, float target_rpm, float step_val, int cycle_val);
void Step_MotorPidSet(float trage_x);

extern volatile int32_t target_pulse1;
extern volatile int32_t target_pulse2;
extern volatile  float Fre;
extern volatile  float RPM;

#endif
