#include "Grayscale.h"
#include "ti_msp_dl_config.h"

volatile uint8_t H[8];

void Gray_forward(void)
{
	//4，5灯检测到黑带
	if(H[1] == 1&&H[2] == 1&&H[3] == 0&&H[4] == 0&&H[5]== 1&&H[6]==1)     //1110 0111
	{
		MotorPidSetSpeed(3.5,3.5);        
	}
	//4灯检测到黑带
	else if(H[1] == 1&&H[2] == 1&&H[3] == 0&&H[4] == 1&&H[5]== 1&&H[6]==1)//1110 1111
	{
		MotorPidSetSpeed(3.5,3.5);
	}
	//5灯检测到黑带
	else if(H[1] == 1&&H[2] == 1&&H[3] == 1&&H[4] == 0&&H[5]== 1&&H[6]==1)//1111 0111
	{
		MotorPidSetSpeed(3.5,3.5);
	}	
	//3，4灯检测到黑带
	else if(H[1] == 1&&H[2] == 0&&H[3] == 0&&H[4] == 1&&H[5]== 1&&H[6]==1)//1100 1111
	{
		MotorPidSetSpeed(3.2,3.8);  
	}
	//5，6灯检测到黑带
	else if(H[1] == 1&&H[2] == 1&&H[3] == 1&&H[4] == 0&&H[5]== 0&&H[6]==1)//1111 0011
	{
		MotorPidSetSpeed(3.8,3.2);  
	}
	//3灯检测到黑带
	else if(H[1] == 1&&H[2] == 0&&H[3] == 1&&H[4] == 1&&H[5]== 1 && H[6]==1)//1101 1111
	{
		MotorPidSetSpeed(2.9,4.1);
	}	
	//6灯检测到黑带
	else if(H[1] == 1&&H[2] == 1&&H[3] == 1&&H[4] == 1&&H[5]== 0&& H[6]==1)//1111 1011
	{
		MotorPidSetSpeed(4.1,2.9);
	}	
	//2，3灯检测到黑带
	else if(H[1] == 0&&H[2] == 0&&H[3] == 1&&H[4] == 1&&H[5]== 1&&H[6]==1)//1001 1111
	{
		MotorPidSetSpeed(2.7,4.4);
	}
	//6，7灯检测到黑带
	else if(H[1] == 1 &&H[2] == 1&&H[3] == 1&&H[4] == 1&&H[5]== 0&&H[6]==0)//1111 1001
	{
		MotorPidSetSpeed(4.4,2.7);
	}
	//2灯检测到黑带
	else if(H[1] == 0&&H[2] == 1&&H[3] == 1&&H[4] == 1&&H[5]== 1&&H[6]==1)//1011 1111
	{
		MotorPidSetSpeed(1.7,5);
	}
	//7灯检测到黑带
	else if(H[0] == 1&&H[1] == 1&&H[2] == 1&&H[3] == 1&&H[4] == 1&&H[5]== 1&&H[6]==0)//1111 1101
	{
		MotorPidSetSpeed(5,1.7);
	}
}
void Gray_forwardslow(void)
{
	//4，5灯检测到黑带
	if(H[1] == 1&&H[2] == 1&&H[3] == 0&&H[4] == 0&&H[5]== 1&&H[6]==1)     //1110 0111
	{
		MotorPidSetSpeed(2.8,2.8);        
	}
	//4灯检测到黑带
	else if(H[1] == 1&&H[2] == 1&&H[3] == 0&&H[4] == 1&&H[5]== 1&&H[6]==1)//1110 1111
	{
		MotorPidSetSpeed(2.8,2.8);
	}
	//5灯检测到黑带
	else if(H[1] == 1&&H[2] == 1&&H[3] == 1&&H[4] == 0&&H[5]== 1&&H[6]==1)//1111 0111
	{
		MotorPidSetSpeed(2.8,2.8);
	}	
	//3，4，5灯检测到黑带
	else if(H[1] == 1&&H[2] == 0&&H[3] == 0&&H[4] == 0&&H[5]== 1&&H[6]==1)//1100 0111
	{
		MotorPidSetSpeed(2.8,2.8);  
	}

	//3，4灯检测到黑带
	else if(H[1] == 1&&H[2] == 0&&H[3] == 0&&H[4] == 1&&H[5]== 1&&H[6]==1)//1100 1111
	{
		MotorPidSetSpeed(2.5,3.1);  
	}
	//4，5，6灯检测到黑带
	else if(H[1] == 1&&H[2] == 1&&H[3] == 0&&H[4] == 0&&H[5]== 0&&H[6]==1)//1110 0011
	{
		MotorPidSetSpeed(3.0,2.6);  
	}

	//5，6灯检测到黑带
	else if(H[1] == 1&&H[2] == 1&&H[3] == 1&&H[4] == 0&&H[5]== 0&&H[6]==1)//1111 0011
	{
		MotorPidSetSpeed(3.1,2.5);  
	}
	//3灯检测到黑带
	else if(H[1] == 1&&H[2] == 0&&H[3] == 1&&H[4] == 1&&H[5]== 1 && H[6]==1)//1101 1111
	{
		MotorPidSetSpeed(2.4,3.2);
	}	
	//6灯检测到黑带
	else if(H[1] == 1&&H[2] == 1&&H[3] == 1&&H[4] == 1&&H[5]== 0&& H[6]==1)//1111 1011
	{
		MotorPidSetSpeed(3.2,2.4);
	}	
	//2，3，4灯检测到黑带
	else if(H[1] == 0&&H[2] == 0&&H[3] == 0&&H[4] == 1&&H[5]== 1&&H[6]==1)//1000 1111
	{
		MotorPidSetSpeed(2.3,3.9);
	}

	//2，3灯检测到黑带
	else if(H[1] == 0&&H[2] == 0&&H[3] == 1&&H[4] == 1&&H[5]== 1&&H[6]==1)//1001 1111
	{
		MotorPidSetSpeed(2.2,4);
	}
	//5，6，7灯检测到黑带
	else if(H[1] == 1 &&H[2] == 1&&H[3] == 1&&H[4] == 0&&H[5]== 0&&H[6]==0)//1111 0001
	{
		MotorPidSetSpeed(3.9,2.4);
	}
	//6，7灯检测到黑带
	else if(H[1] == 1 &&H[2] == 1&&H[3] == 1&&H[4] == 1&&H[5]== 0&&H[6]==0)//1111 1001
	{
		MotorPidSetSpeed(4,2.2);
	}
	//2灯检测到黑带
	else if(H[1] == 0&&H[2] == 1&&H[3] == 1&&H[4] == 1&&H[5]== 1&&H[6]==1)//1011 1111
	{
		MotorPidSetSpeed(1.6,5.1);
	}
	//7灯检测到黑带
	else if(H[1] == 1&&H[2] == 1&&H[3] == 1&&H[4] == 1&&H[5]== 1&&H[6]==0)//1111 1101
	{
		MotorPidSetSpeed(5.1,1.6);
	}
}


void GrayState(void)
{
	H[1] = DL_GPIO_readPins(HD_HD2_PORT, HD_HD2_PIN)? 1 : 0;//获取灰度传感器 2 当前状态
	H[2] = DL_GPIO_readPins(HD_HD3_PORT, HD_HD3_PIN)? 1 : 0;//获取灰度传感器 3 当前状态
	H[3] = DL_GPIO_readPins(HD_HD4_PORT, HD_HD4_PIN)? 1 : 0;//获取灰度传感器 4 当前状态
	H[4] = DL_GPIO_readPins(HD_HD5_PORT, HD_HD5_PIN)? 1 : 0;//获取灰度传感器 5 当前状态
	H[5] = DL_GPIO_readPins(HD_HD6_PORT, HD_HD6_PIN)? 1 : 0;//获取灰度传感器 6 当前状态
	H[6] = DL_GPIO_readPins(HD_HD7_PORT, HD_HD7_PIN)? 1 : 0;//获取灰度传感器 7 当前状态
	// H[7] = DL_GPIO_readPins(HD_HD8_PORT, HD_HD8_PIN)? 1 : 0;//获取灰度传感器 8 当前状态
}

uint8_t HD_Getnumber(void)
{
	volatile uint8_t number = 0;
	for(int i=1;i < 7;i++)
	{
		if(H[i]==0)
		{
			number++;
		}
	}
	return number;
}

