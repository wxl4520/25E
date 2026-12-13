#include "mytask.h"

Flag_TypedefInit Flag;
Pram_TypedefInit Param;
volatile uint8_t circles=1;//圈数
volatile int step;
void task1(void)
{
	switch(step)
	{
		case 0:
            if(RANDOM_BLACK)                             //有黑线
                Flag.xunji=1;
			else if(ALLWHITE && Flag.Turn_num<4*circles) //小于一圈
            {
                Flag.Turn_num++;      //转弯次数+1
                 step=1;
            }
			else if(ALLWHITE && Flag.Turn_num==4*circles)//走完一圈
                step=3;
		    break;
		case 1:         
            Flag.xunji=0;
            MotorPidSetSpeed(0,0);
            MotorMileage_Reset();
            step=2;
			break;
		case 2:
            if((H[3] == 0&&H[4] == 0) || H[3] == 0 || H[4] == 0)
            {
                MotorPidSetSpeed(0,0);
                MotorMileage_Reset();
                step=0;
            }
            else
            {      
                MotorPidSetSpeed(0.3,1.9);
            }
			break;
		case 3:
            Flag.xunji=0;
            MotorPidSetSpeed(0,0);
            MotorMileage_Reset();
			break;
    	default:
    		break;
	}
}

void task2(void)
{
    // 未识别到
    if(data1 == 0)
    {
        if(Flag.RF==0)         //向右转动
            StepMotor_SetRPM(1, 12);
        else if(Flag.RF==1)    //向左转动
            StepMotor_SetRPM(1, -12);
    }
    // 中心区间 → 161~166 停止
    else if(data1 >= 161 && data1 <= 166)
    {
        StepMotor_SetRPM(1, 0);
        DL_GPIO_setPins(JDQ_PORT, JDQ_NO_PIN);//开激光
    }
    // 右侧 166 ~ 280：向右速度 1~12，越远越快
    else if(data1 > 166 && data1 <= 280)
    {
        int speed = (data1 - 166) * 12 / 114;
        if(speed < 1) speed = 1;
        StepMotor_SetRPM(1, speed);
    }
    // 左侧 41 ~ 161：向左速度 -1 ~ -12，越远越快
    else if(data1 >= 41 && data1 < 161)
    {
        int speed = -((161 - data1) * 12 / 120);
        if(speed > -1) speed = -1;
        StepMotor_SetRPM(1, speed);
    }
    // 小于 41（最左侧）→ 最大左转速度 -12
    else if(data1 < 41)
    {
        StepMotor_SetRPM(1, -12);
    }
    // 其他情况 → 停止
    else
    {
        StepMotor_SetRPM(1, 0);
    }
}

void task3(void)//在左上角点情况
{
    // 未识别到 → 向右转动，固定转速 12
    if(data1 == 0)
    {
        if(Flag.RF==0)         //向右转动
            StepMotor_SetRPM(1, 12);
        else if(Flag.RF==1)    //向左转动5
            StepMotor_SetRPM(1, -12);
    }
    // 中心区间 → 150~159 停止
    else if(data1 >= 150 && data1 <= 159)
    {
        StepMotor_SetRPM(1, 0);
        DL_GPIO_setPins(JDQ_PORT, JDQ_NO_PIN);//开激光
    }
    // 右侧 159 ~ 280：向右速度 1~12，越远越快
    else if(data1 > 159 && data1 <= 280)
    {
        int speed = (data1 - 159) * 12 / 121;
        if(speed < 1) speed = 1;
        StepMotor_SetRPM(1, speed);
    }
    // 左侧 41 ~ 150：向左速度 -1 ~ -12，越远越快
    else if(data1 >= 41 && data1 < 150)
    {
        int speed = -((150 - data1) * 12 / 109);
        if(speed > -1) speed = -1;
        StepMotor_SetRPM(1, speed);
    }
    // 小于 41（最左侧）→ 最大左转速度 -12
    else if(data1 < 41)
    {
        StepMotor_SetRPM(1, -12);
    }
    // 其他情况 → 停止
    else
    {
        StepMotor_SetRPM(1, 0);
    }
}

void task4(void)//发挥一圈
{
	switch(step)
	{
		case 0:
            if(RANDOM_BLACK)                             //有黑线
            {
                Flag.step_pid=1;  //一直pid追踪
                Flag.xunji=1;
            }
			else if(ALLWHITE && Flag.Turn_num<4*circles) //小于N圈
            {
                Flag.Turn_num++;  //转弯次数+1
                step=1;
                if(Flag.Turn_num==3) //此拐角要响应快点
                {
                    Step_Motor_PID.Kp=0.33; //0.32
                    Step_Motor_PID.Kd=0.12; //0.12
                }
                else if(Flag.Turn_num==2)
                {
                    Step_Motor_PID.Kp=0.29; //0.28
                    Step_Motor_PID.Kd=0.1;  //0.1
                }
            }
		    break;
		case 1:
            Flag.xunji=0;
            MotorPidSetSpeed(0,0);
            MotorMileage_Reset();
            step=2;
			break;
		case 2:
            if((H[3] == 0 && H[4] == 0) || H[3] == 0 || H[4] == 0)//中间的灰度识别到黑线
            {
                MotorPidSetSpeed(0,0);
                MotorMileage_Reset();
                if(Flag.Turn_num==4)    //走完了一圈，准备停车
                    step=4;
                else
                    step=3;
            }
            else
            {      
                if(Flag.Turn_num==1 || Flag.Turn_num==2)
                {
                    MotorPidSetSpeed(0.13,1);//拐弯
                }
                else 
                {
                    MotorPidSetSpeed(0.18,1.1);//拐弯
                }
                if(Flag.Turn_num==4)
                {
                    Flag.zx=0;          //暂停摄像头追踪
                    Flag.TS=0;          //云台准备转90°
                    Flag.step_pid=0;    //关闭追踪
                    transimit(RPM,6.4,0.2,80000);
                }
            }
			break;
		case 3:
            Flag.TTS=0;         //准备丝滑变速
            TS_Flag=0;          //每次都要初始化起始速度为0
            TS(3.5, 3.5);
            step=0;
			break;
		case 4:
            Flag.xunji=0;
            MotorPidSetSpeed(0,0);
            MotorMileage_Reset();
            // Flag.step_pid=0;
            task2();  //停下来时稳稳打中靶心
			break;
    	default:
    		break;
	}
}

void task5(void)//发挥两圈
{
	switch(step)
	{
		case 0:
            if(RANDOM_BLACK)      //有黑线
            {
                Flag.step_pid=1;  //一直pid追踪
                Flag.xunji=1;
            }
			else if(ALLWHITE && Flag.Turn_num<8) //小于N圈
            {
                Flag.Turn_num++;  //转弯次数+1
                step=1;
                if(Flag.Turn_num==3 || Flag.Turn_num==7) //此拐角要响应快点
                {
                    Step_Motor_PID.Kp=0.33; //0.32
                    Step_Motor_PID.Kd=0.13; //0.12
                }
                else if(Flag.Turn_num==2 || Flag.Turn_num==6)
                {
                    Step_Motor_PID.Kp=0.29; //0.28
                    Step_Motor_PID.Kd=0.1;  //0.1
                }
                else if(Flag.Turn_num==1 || Flag.Turn_num==5)
                {
                    Step_Motor_PID.Kp=0.28; 
                    Step_Motor_PID.Kd=0.1; 
                }
            }
		    break;
		case 1:
            Flag.xunji=0;//暂停循迹开始拐弯
            MotorPidSetSpeed(0,0);
            MotorMileage_Reset();
            step=2;
			break;
		case 2:
            if((H[3] == 0 && H[4] == 0) || H[3] == 0 || H[4] == 0)//中间的灰度识别到黑线
            {
                MotorPidSetSpeed(0,0);
                MotorMileage_Reset();
                if(Flag.Turn_num==4)
                    Flag.step_pid=1;    //转完弯后接着pid追踪
                if(Flag.Turn_num==8)    //走完了两圈，准备停车
                    step=4;
                else
                    step=3;
            }
            else
            {      
                if(Flag.Turn_num==1 || Flag.Turn_num==2 || Flag.Turn_num==5 || Flag.Turn_num==6)
                {
                    MotorPidSetSpeed(0.13,1);//拐弯
                }
                else if(Flag.Turn_num==3|| Flag.Turn_num==7) 
                {
                    MotorPidSetSpeed(0.18,1.1);//拐弯
                }
                else
                {
                    MotorPidSetSpeed(0.12,1.1);//拐弯
                }
                if(Flag.Turn_num==4 || Flag.Turn_num==8)
                {
                    Flag.zx=0;          //暂停摄像头追踪
                    Flag.TS=0;          //云台准备转90°
                    Flag.step_pid=0;    //关闭追踪
                    transimit(RPM,6.4,0.2,80000);
                }
            }
			break;
		case 3:
            Flag.TTS=0;         //准备丝滑变速
            TS_Flag=0;          //每次都要初始化起始速度为0
            TS(3.5, 3.5);
            step=0;
			break;
		case 4:
            Flag.xunji=0;
            MotorPidSetSpeed(0,0);
            MotorMileage_Reset();
            // Flag.step_pid=0;
            task2();  //停下来时稳稳打中靶心
			break;
    	default:
    		break;
	}
}

void OLED_show(void)
{       
    // OLED_Printf(6, 0, " PID1:%.1f PID2:%.1f  ",Motor1_Speed_PID.actual_val ,Motor2_Speed_PID.actual_val);
    OLED_Printf(0, 0, " Data1:%d  Q:%d",data1,circles);
    // OLED_Printf(1, 0, " step:%d",step);
    OLED_Printf(2, 0, " K0:%d K1:%d RF:%d", Param.Key0num,Param.Key1num,Flag.RF);
    // OLED_Printf(3, 0, " H1:%d H2:%d H3:%d ", H[1], H[2], H[3]);
    // OLED_Printf(4, 0, " H4:%d H5:%d H6:%d ", H[4], H[5], H[6]);
    // OLED_Printf(5, 0, " Mil1:%.1f  ", Encoder1_MileageMM);
    // OLED_Printf(6, 0, " Mil2:%.1f  ", Encoder2_MileageMM);
    // OLED_Printf(3, 0, " s1:%.2f  s2:%.2f ",Encoder1_SpeedMM,Encoder2_SpeedMM);
    // OLED_Printf(4, 0, " P:%.2f ",Step_Motor_PID.Kp);
    // OLED_Printf(5, 0, " I:%.2f ",Step_Motor_PID.Ki);
    // OLED_Printf(6, 0, " D:%.2f ",Step_Motor_PID.Kd);
    // OLED_Printf(7, 0, " rpm:%.1f A_x:%.1f",RPM,actual_x);
}

void zhuizhong(void)//摄像头追踪
{
    if(Flag.zx==1)
    {
        // 未识别到
        if(data1 == 0)
        {
            StepMotor_SetRPM(1, 15);
        }
        //最右侧
        else if(data1 > 280)
        {
            StepMotor_SetRPM(1, 15);
        }
        // 右侧 165 ~ 280：向右速度 2~15，越远越快
        else if(data1 > 165 && data1 <= 280)
        { 
            int speed = (data1 - 165) * 15 / 115;
            if(speed < 2) speed = 2;
            StepMotor_SetRPM(1, speed);
        }
        // 中心区间 → 162~165 停止
        else if(data1 >= 162 && data1 <= 165)
        {
            StepMotor_SetRPM(1, 0);
            DL_GPIO_setPins(JDQ_PORT, JDQ_NO_PIN);//开激光
        }
        // 左侧 41 ~ 162：向左速度 -2 ~ -15，越远越快
        else if(data1 >= 41 && data1 < 162)
        {
            int speed = -((162 - data1) * 15 / 121);
            if(speed > -2) speed = -2;
            StepMotor_SetRPM(1, speed);
        }
        // 小于 41（最左侧）→ 最大左转速度 -15
        else if(data1 < 41)
        {
            StepMotor_SetRPM(1, -15);
        }
        // 其他情况 → 停止
        else
        {
            StepMotor_SetRPM(1, 0);
        }
    }
    else if(Flag.zx==2)
    {
        int target = 163;       // 中心点（最平稳的位置）
        int speed = 0;

        // 未识别 / 最右侧 → 统一向右寻线
        if(data1 == 0 || data1 > 280)
        {
            StepMotor_SetRPM(1, 25);  // 最大速度 25
        }
        // 进入中心死区 → 停止 162~165
        else if(data1 >= 162 && data1 <= 165)
        {
            StepMotor_SetRPM(1, 0);
            DL_GPIO_setPins(JDQ_PORT, JDQ_NO_PIN);//开激光
        }
        // 右侧区域 → 向右平滑变速 5~25
        else if(data1 > 165 && data1 <= 280)
        {
            int error = data1 - target;
            speed = (error * 25) / 117;   // 平滑系数
            
            // 限制：5 ~ 25
            if(speed < 5) speed = 5;
            if(speed > 25) speed = 25;
            
            StepMotor_SetRPM(1, speed);
        }
        // 左侧区域 → 向左平滑变速 -5 ~ -25
        else if(data1 >= 41 && data1 < 162)
        {
            int error = target - data1;
            speed = (error * 25) / 121;   // 平滑系数
            
            // 限制：5 ~ 25
            if(speed < 5) speed = 5;
            if(speed > 25) speed = 25;
            
            StepMotor_SetRPM(1, -speed);
        }
        // 最左侧 → 最大速度 -25
        else if(data1 < 41)
        {
            StepMotor_SetRPM(1, -25);
        }
        else
        {
            StepMotor_SetRPM(1, 0);
        }
    }   
    else if(Flag.zx==3)
    {
        // 未识别到
        if(data1 == 0)
        {
            StepMotor_SetRPM(1, 25);
        }
        //最右侧
        else if(data1 > 280)
        {
            StepMotor_SetRPM(1, 25);
        }
        // 右侧 165 ~ 280：向右速度 3~25，越远越快
        else if(data1 > 165 && data1 <= 280)
        { 
            int speed = (data1 - 165) * 25 / 115;
            if(speed < 3) speed = 3;
            StepMotor_SetRPM(1, speed);
        }
        // 中心区间 → 162~165 停止
        else if(data1 >= 162 && data1 <= 165)
        {
            StepMotor_SetRPM(1, 0);
            DL_GPIO_setPins(JDQ_PORT, JDQ_NO_PIN);//开激光
        }
        // 左侧 41 ~ 162：向左速度 -3 ~ -25，越远越快
        else if(data1 >= 41 && data1 < 162)
        {
            int speed = -((162 - data1) * 25 / 121);
            if(speed > -3) speed = -3;
            StepMotor_SetRPM(1, speed);
        }
        // 小于 41（最左侧）→ 最大左转速度 -25
        else if(data1 < 41)
        {
            StepMotor_SetRPM(1, -25);
        }
        // 其他情况 → 停止
        else
        {
            StepMotor_SetRPM(1, 0);
        }
    }    
}