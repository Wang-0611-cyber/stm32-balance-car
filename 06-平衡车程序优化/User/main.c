#include "stm32f10x.h"                  // Device header
#include "Delay.h"
#include "OLED.h"
#include "LED.h"
#include "Timer.h"
#include "Key.h"
#include "MPU6050.h"
#include "Motor.h"
#include "Encoder.h"
#include "Serial.h"
#include "BlueSerial.h"
#include <math.h>
#include "PID.h"
#include "string.h"
#include "stdlib.h"

int16_t AX,AY,AZ,GX,GY,GZ;
uint8_t TimerErrorFlag;
uint16_t TimerCount;

float AngleAcc;      //存储加速度计测得的倾角
float AngleGyro;     //存储陀螺仪角速度的变化量
float Angle;         //存储滤波后得到的稳定角度

uint8_t KeyNum,Runflag;      //Runflag运行标志位(1:PID程序运行;0:程序停止)

int16_t LeftPWM,RightPWM;   //输出左右轮的PWM
int16_t AvePWM,DifPWM;      //平均PWM和差分PWM

float LeftSpeed,RightSpeed;   //存储左右轮速度
float AveSpeed,DifSpeed;      //存储平均速度和差分速度

PID_t AnglePID={
	.Kp=3,
	.Ki=0.1,
	.Kd=5,
	
	.OutMax=100,    //前面设定了ARR是100
	.OutMin=-100,
	
	.OutOffset=3,
	
	.ErrorIntMax=400,
	.ErrorIntMin=-400,
};

PID_t SpeedPID={
	.Kp=2,
	.Ki=0.05,
	.Kd=0,
	
	.OutMax=20,    
	.OutMin=-20,
	
	.ErrorIntMax=100,
	.ErrorIntMin=-100,
};

PID_t TurnPID={
	.Kp=4,
	.Ki=3,
	.Kd=0,
	
	.OutMax=40,    
	.OutMin=-40,
	
	.ErrorIntMax=20,
	.ErrorIntMin=-20
	,

};


int main(void)
{
	OLED_Init();
	MPU6050_Init();
	BlueSerial_Init();
	LED_Init();
	Key_Init();
	Motor_Init();
	Encoder_Init();
	Serial_Init();
	
	Timer_Init();
	
	while(1)
	{
		if(Runflag) {LED_ON();}  else {LED_OFF();}
		
		KeyNum=Key_GetNum();
		if(KeyNum==1)
		{
			if(Runflag==0)
			{
				PID_Init(&AnglePID);
				PID_Init(&SpeedPID);
				PID_Init(&TurnPID);
				Runflag=1;		
			}
		   else
		   {
			   Runflag=0;
		   }
		}
		
		OLED_Clear();
		OLED_Printf(0,0,OLED_6X8," Angle");
		OLED_Printf(0,8,OLED_6X8,"P:%05.2f",AnglePID.Kp);
		OLED_Printf(0,16,OLED_6X8,"I:%05.2f",AnglePID.Ki);
		OLED_Printf(0,24,OLED_6X8,"D:%05.2f",AnglePID.Kd);
		OLED_Printf(0,32,OLED_6X8,"T:%+05.1f",AnglePID.Target);
		OLED_Printf(0,40,OLED_6X8,"A:%+05.1f",Angle);
		OLED_Printf(0,48,OLED_6X8,"O:%+05.0f",AnglePID.Out);
		OLED_Printf(0,56,OLED_6X8,"GY:%+05d",GY);

		OLED_Printf(56,56,OLED_6X8,"Offset:%02.0f",AnglePID.OutOffset);
		
		OLED_Printf(50,0,OLED_6X8,"Speed");
		OLED_Printf(50,8,OLED_6X8,"%05.2f",SpeedPID.Kp);
		OLED_Printf(50,16,OLED_6X8,"%05.2f",SpeedPID.Ki);
		OLED_Printf(50,24,OLED_6X8,"%05.2f",SpeedPID.Kd);
		OLED_Printf(50,32,OLED_6X8,"%+05.1f",SpeedPID.Target);
		OLED_Printf(50,40,OLED_6X8,"%+05.1f",AveSpeed);
		OLED_Printf(50,48,OLED_6X8,"%+05.0f",SpeedPID.Out);

		OLED_Printf(88,0,OLED_6X8,"Turn");
		OLED_Printf(88,8,OLED_6X8,"%05.2f",TurnPID.Kp);
		OLED_Printf(88,16,OLED_6X8,"%05.2f",TurnPID.Ki);
		OLED_Printf(88,24,OLED_6X8,"%05.2f",TurnPID.Kd);
		OLED_Printf(88,32,OLED_6X8,"%+05.1f",TurnPID.Target);
		OLED_Printf(88,40,OLED_6X8,"%+05.1f",DifSpeed);
		OLED_Printf(88,48,OLED_6X8,"%+05.0f",TurnPID.Out);

		OLED_Update();
		
		if (BlueSerial_RxFlag == 1)
		{
			char *Tag = strtok(BlueSerial_RxPacket, ",");
			if (strcmp(Tag, "key") == 0)              //收到按键数据包
			{
				char *Name = strtok(NULL, ",");
				char *Action = strtok(NULL, ",");
				
			}
			else if (strcmp(Tag, "slider") == 0)     //滑杆数据包
			{
				char *Name = strtok(NULL, ",");
				char *Value = strtok(NULL, ",");
				
				if(strcmp(Name,"AngleKp")==0)         //如果Name等于AngleKp
				{
					AnglePID.Kp=atof(Value);           //把Value文字转为数字赋值给Kp
				}
				else if(strcmp(Name,"AngleKi")==0)         //如果Name等于AngleKp
				{
					AnglePID.Ki=atof(Value);           //把Value文字转为数字赋值给Kp
				}
				else if(strcmp(Name,"AngleKd")==0)         //如果Name等于AngleKp
				{
					AnglePID.Kd=atof(Value);           //把Value文字转为数字赋值给Kp
				}
				
				
				else if(strcmp(Name,"SpeedKp")==0)         //如果Name等于AngleKp
				{
					SpeedPID.Kp=atof(Value);           //把Value文字转为数字赋值给Kp
				}
				else if(strcmp(Name,"SpeedKi")==0)         //如果Name等于AngleKp
				{
					SpeedPID.Ki=atof(Value);           //把Value文字转为数字赋值给Kp
				}
				else if(strcmp(Name,"SpeedKd")==0)         //如果Name等于AngleKp
				{
					SpeedPID.Kd=atof(Value);           //把Value文字转为数字赋值给Kp
				}

				
				else if(strcmp(Name,"TurnKp")==0)         //如果Name等于AngleKp
				{
					TurnPID.Kp=atof(Value);           //把Value文字转为数字赋值给Kp
				}
				else if(strcmp(Name,"TurnKi")==0)         //如果Name等于AngleKp
				{
					TurnPID.Ki=atof(Value);           //把Value文字转为数字赋值给Kp
				}
				else if(strcmp(Name,"TurnKd")==0)         //如果Name等于AngleKp
				{
					TurnPID.Kd=atof(Value);           //把Value文字转为数字赋值给Kp
				}

				
				else if(strcmp(Name,"Offset")==0)         //如果Name等于AngleKp
				{
					AnglePID.OutOffset=atof(Value);           //把Value文字转为数字赋值给Kp
				}

			}
			
			else if (strcmp(Tag, "joystick") == 0)   //摇杆数据包
			{
				int8_t LH = atoi(strtok(NULL, ","));
				int8_t LV = atoi(strtok(NULL, ","));
				int8_t RH = atoi(strtok(NULL, ","));
				int8_t RV = atoi(strtok(NULL, ","));
				
				SpeedPID.Target=LV/25.0;
				TurnPID.Target=-RH/25.0;
			}
			
			BlueSerial_RxFlag = 0;
		}
		
		BlueSerial_Printf("[plot,%f,%f,%f]",AnglePID.ErrorInt,SpeedPID.ErrorInt,TurnPID.ErrorInt);     //在电脑上打印曲线
	}
}

void TIM1_UP_IRQHandler(void)
{
	static uint16_t Count0,Count1;
	
	if (TIM_GetITStatus(TIM1, TIM_IT_Update) == SET)
	{
		TIM_ClearITPendingBit(TIM1, TIM_IT_Update);
		
		Key_Tick();
		
		Count0++;
		if(Count0>=10)        //每隔10ms,MPU6050刷新一次
		{
			Count0=0;
			MPU6050_GetData(&AX,&AY,&AZ,&GX,&GY,&GZ);		
			GY-=12;
			
			AngleAcc=-atan2(AX,AZ)/3.14159*180;     //atan2不需要除以1.0,这个它自带了
			
			AngleAcc+=1.78;
			
			AngleGyro=Angle+GY/32768.0*2000*0.01;
			
			float Alpha=0.01;
			Angle=Alpha*AngleAcc+(1-Alpha)*AngleGyro;
			
			if(Angle>=50 || Angle<=-50)
			{
				Runflag=0;
			}
			
			if(Runflag)     //运行PID
			{
				AnglePID.Actual=Angle;    //测得的角度即PID实际值
				PID_Update(&AnglePID);    //进行PID各种计算,得到PID输出值
				AvePWM=AnglePID.Out;      //PID输出值赋值给平均PID
				
				LeftPWM=AvePWM+DifPWM/2;
				RightPWM=AvePWM-DifPWM/2;
				
				if(LeftPWM>100) {LeftPWM=100;}  else if(LeftPWM<-100) {LeftPWM=-100;}
				if(RightPWM>100) {RightPWM=100;}  else if(RightPWM<-100) {RightPWM=-100;}
				
				Motor_SetPWM(1,LeftPWM);
				Motor_SetPWM(2,RightPWM);
			}
			else
			{
				Motor_SetPWM(1,0);
				Motor_SetPWM(2,0);
			}
		}
		
		Count1++;
		if(Count1>=50)         //每隔50ms读取一次编码值
		{
			Count1=0;
			
			LeftSpeed=Encoder_Get(1) / 44.0 / 0.05 /9.27666;
			RightSpeed=Encoder_Get(2) / 44.0 / 0.05 /9.27666;
			
			AveSpeed=-(LeftSpeed+RightSpeed)/2;
			DifSpeed=LeftSpeed-RightSpeed;
			
			if(Runflag)
			{
				/*速度环PID*/
				SpeedPID.Actual=AveSpeed;
				PID_Update(&SpeedPID);
				AnglePID.Target=SpeedPID.Out;

				/*转向环PID*/			
				TurnPID.Actual=DifSpeed;
				PID_Update(&TurnPID);
				DifPWM=TurnPID.Out;
			}
		}
		
		if(TIM_GetITStatus(TIM1, TIM_IT_Update) == SET)
		{
			TimerErrorFlag=1;     //说明出现了中断重叠
			TIM_ClearITPendingBit(TIM1, TIM_IT_Update);
		}
		TimerCount=TIM_GetCounter(TIM1);
	}
}

