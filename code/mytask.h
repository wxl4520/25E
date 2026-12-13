#ifndef __mytask_H
#define __mytask_H

#include "ti_msp_dl_config.h"
#include "oled_software_i2c.h"
#include "main.h"

#include "stdio.h"
#include <stdlib.h>
#include <math.h>
#include "Timer.h"
#include "Motor.h"
#include "key.h"
#include "Encoder.h"
#include "pid.h"
#include "Grayscale.h"
#include "Step_Motor.h"
#include "UART.h"

typedef struct
{
	uint8_t xunji;
	uint8_t didi;
	uint8_t Angle;
	uint8_t Turn_num;			  //转弯次数
	uint8_t zx;
	uint8_t JG;
	uint8_t RF;
	uint8_t TS;			//步进电机速度转变函数标志位
	uint8_t TTS;		//直流电机速度转变函数标志位
	uint8_t step_pid;   //步进电机pid标志位
}Flag_TypedefInit;

typedef struct
{	
	uint32_t TimeCount;
	uint8_t  voicetime;
    bool Key2num,Key3num; //0 1
	uint8_t  Key0num,Key1num;             //选择题号
}Pram_TypedefInit;

extern Pram_TypedefInit Param;
extern Flag_TypedefInit Flag;
extern volatile uint8_t circles;

void task1(void);
void task2(void);
void task3(void);
void task4(void);
void task5(void);
//void task6(void);
void OLED_show(void);
void zhuizhong(void);


#endif
