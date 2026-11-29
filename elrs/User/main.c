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
#include "PID.h"
#include <math.h>
#include <string.h>
#include <stdlib.h>
#include "ELRS.h"

/*定义全局变量*/
int16_t AX, AY, AZ, GX, GY, GZ;		//读取MPU6050的原始数据
uint8_t TimerErrorFlag;	//定时器错误标志位，如果定时中断函数执行时间超过了定时时间，则此标志位置1
uint16_t TimerCount;	//定时器计数值，此值可用于计算定时中断函数具体的执行时间
volatile uint16_t BtTimeout;	//蓝牙超时计数，超过500ms没收到摇杆数据就松开油门


volatile float AngleAcc;			//由加速度计得到的角度值
volatile float AngleGyro;		//由陀螺仪得到的角度值，执行互补滤波后，此值基本与Angle相等
volatile float Angle;			//互补滤波后的角度值，准确且无漂移
volatile float AngleRoll;		//横滚角，用于判断左右侧翻


volatile uint8_t KeyNum, RunFlag;	//按键键码，运行标志位

volatile int16_t LeftPWM, RightPWM;	//左PWM，右PWM(按设置PWM供电的电机输出速度)
volatile int16_t AvePWM, DifPWM;	//平均PWM，差分PWM

volatile float LeftSpeed, RightSpeed;	//左速度，右速度(编码电机实际读出轮子转的速度)
volatile float AveSpeed, DifSpeed;		//平均速度，差分速度


#define ELRS_CH_STEER 		0
#define ELRS_CH_THROTTLE 	1
#define ELRS_CH_ARM			4


#define GYRO_OFFSET 16
#define ACC_OFFSET  0.5
#define JOYSTICK_DEAD_ZONE	3		//摇杆死区：中位±3以内当作0

int16_t  ch1 = 0, ch2 = 0, ch3 = 0, ch4 = 0;


/*定义PID结构体变量*/
PID_t AnglePID = {
	.Kp = 5, 
	.Ki = 0.1, 
	.Kd = 5, 
	
	.OutMax = 100,
	.OutMin = -100,
	
	.OutOffset = 3,
	.ErrorIntMax = 600,
	.ErrorIntMin = -600,
};

PID_t SpeedPID = {
	.Kp = 2, 
	.Ki = 0.05, 
	.Kd = 0, 
	
	.OutMax = 20,
	.OutMin = -20,
	
	.ErrorIntMax = 150,
	.ErrorIntMin = -150,
};

PID_t TurnPID = {
	.Kp = 4, 
	.Ki = 3, 
	.Kd = 0, 
	
	.OutMax = 50,
	.OutMin = -50,
	
	.ErrorIntMax = 20,
	.ErrorIntMin = -20,
};


/**
  * 函    数：启动平衡车
  * 说    明：1. 车身必须基本竖直才允许启动，防止启动瞬间猛冲
  *           2. 清空三个PID的历史状态，避免上次运行的积分/微分残留
  *           3. 同步角度状态，避免微分项产生冲击
  *           4. 清空遥控目标，避免上一次的摇杆值残留
  * 返 回 值：1表示启动成功，0表示车身姿态不对、启动失败
  */
uint8_t Balance_Start(void)
{
	/*车身必须基本竖直（前后倾、左右倾都小于20度）才允许启动*/
	if (Angle > 20 || Angle < -20 || AngleRoll > 20 || AngleRoll < -20)
	{
		return 0;
	}
	
	/*清空PID历史状态*/
	PID_Init(&AnglePID);
	PID_Init(&SpeedPID);
	PID_Init(&TurnPID);
	
	/*同步角度状态：Actual1如果保持0，第一拍微分项会是Kd*(Angle-0)，会产生冲击*/
	AnglePID.Actual = Angle;
	AnglePID.Actual1 = Angle;
	AngleGyro = Angle;
	
	/*清空遥控目标和PWM输出*/
	SpeedPID.Target = 0;
	TurnPID.Target = 0;
	AvePWM = 0;
	DifPWM = 0;
	LeftPWM = 0;
	RightPWM = 0;
	
	RunFlag = 1;
	LED_ON();
	
	return 1;
}

/**
  * 函    数：停止平衡车
  * 说    明：停车、关灯，并把PID目标和PWM全部清零
  */
void Balance_Stop(void)
{
	RunFlag = 0;
	LED_OFF();
	
	Motor_SetPWM(1, 0);
	Motor_SetPWM(2, 0);
	
	AvePWM = 0;
	DifPWM = 0;
	SpeedPID.Target = 0;
	TurnPID.Target = 0;
	AnglePID.Target = 0;
}

// 映射函数，放main前面
float Map(int32_t val, int32_t in_min, int32_t in_max, float out_min, float out_max)
{
	if (val < in_min) val = in_min;		//输入最小限幅
	if (val > in_max) val = in_max;		//输入最大限幅
	return (val - in_min) * (out_max - out_min) / (float)(in_max - in_min) + out_min;	//线性转换公式
}
// 全局变量



int main(void)
{
	/*模块初始化*/
	OLED_Init();		//OLED初始化
	MPU6050_Init();		//MPU6050初始化
	BlueSerial_Init();	//蓝牙串口初始化（ELRS用USART1，蓝牙用USART2，不冲突）
	LED_Init();			//LED初始化
	Key_Init();			//按键初始化
	Motor_Init();		//电机初始化
	Encoder_Init();		//编码器初始化
	
	ELRS_Init();		//接收机初始化
	
	Timer_Init();		//定时器初始化，定时中断时间1ms
	
	while (1)
	{
		/*LED指示程序运行状态*/
		if (RunFlag) {LED_ON();} else {LED_OFF();}		//RunFlag非0时LED点亮
		
		
		
		/*按键控制*/
		KeyNum = Key_GetNum();		//获取键码
		if (KeyNum == 1)
		{
			if (RunFlag == 0)
			{
				Balance_Start();		//启动（内部会检查车身是否竖直）
			}
			else
			{
				Balance_Stop();			//停止
			}
		}
		
		/*OLED显示*/
		OLED_Clear();
		OLED_Printf(0, 0, OLED_6X8, "  Angle");						//OLED左侧显示角度环参数
		OLED_Printf(0, 8, OLED_6X8, "P:%05.2f", AnglePID.Kp);		//角度环Kp
		OLED_Printf(0, 16, OLED_6X8, "I:%05.2f", AnglePID.Ki);		//角度环Ki
		OLED_Printf(0, 24, OLED_6X8, "D:%05.2f", AnglePID.Kd);		//角度环Kd
		OLED_Printf(0, 32, OLED_6X8, "T:%+05.1f", AnglePID.Target);	//角度环目标值
		OLED_Printf(0, 40, OLED_6X8, "A:%+05.1f", Angle);			//角度环实际值
		OLED_Printf(0, 48, OLED_6X8, "O:%+05.0f", AnglePID.Out);	//角度环输出值
		OLED_Printf(0, 56, OLED_6X8, "GY:%+05d", GY);				//显示GY，便于校准陀螺仪零漂
		OLED_Printf(50, 56, OLED_6X8, "Run:%d", RunFlag);			//运行状态
		OLED_Printf(88, 56, OLED_6X8, "Lst:%d", ELRS_Lost);			//1=接收机丢信号
		OLED_Printf(50, 0, OLED_6X8, "Speed");						//OLED中间显示速度环参数
		OLED_Printf(50, 8, OLED_6X8, "%05.2f", SpeedPID.Kp);		//速度环Kp
		OLED_Printf(50, 16, OLED_6X8, "%05.2f", SpeedPID.Ki);		//速度环Ki
		OLED_Printf(50, 24, OLED_6X8, "%05.2f", SpeedPID.Kd);		//速度环Kd
		OLED_Printf(50, 32, OLED_6X8, "%+05.1f", SpeedPID.Target);	//速度环目标值
		OLED_Printf(50, 40, OLED_6X8, "%+05.1f", AveSpeed);			//速度环实际值
		OLED_Printf(50, 48, OLED_6X8, "%+05.0f", SpeedPID.Out);		//速度环输出值
	
		
		OLED_Printf(88, 0, OLED_6X8, "Turn");						//OLED右侧显示转向环参数
		OLED_Printf(88, 8, OLED_6X8, "%05.2f", TurnPID.Kp);			//转向环Kp
		OLED_Printf(88, 16, OLED_6X8, "%05.2f", TurnPID.Ki);		//转向环Ki
		OLED_Printf(88, 24, OLED_6X8, "%05.2f", TurnPID.Kd);		//转向环Kd
		OLED_Printf(88, 32, OLED_6X8, "%+05.1f", TurnPID.Target);	//转向环目标值
		OLED_Printf(88, 40, OLED_6X8, "%+05.1f", DifSpeed);			//转向环实际值
		OLED_Printf(88, 48, OLED_6X8, "%+05.0f", TurnPID.Out);		//转向环输出值
		
		OLED_Update();				//OLED更新
		
		/*蓝牙串口接收数据包处理*/
		/*规定的数据包格式为：[数据1,数据2,数据3,...]*/
		if(BlueSerial_RxFlag == 1)
		{
										//存放数据包的第一个字段（数据包类型）				
			char *Tag = strtok(BlueSerial_RxPacket, ",");	//提取第一个字段（数据包类型）
													//注意：strtok会改动原数组，所以只能提取一次，结果保存起来用
			
			if (Tag == NULL)
			{
				BlueSerial_RxFlag = 0;
			}
					
			else if (strcmp(Tag, "key") == 0)
			{
				char *Name = strtok(NULL, ",");
				
				if (Name != NULL)
				{
					if (strcmp(Name, "on") == 0)
					{
						/*只有停止状态才启动：小程序如果重复发on，
						  不能反复PID_Init，否则会不断产生微分冲击，车会猛冲*/
						if (RunFlag == 0)
						{
							Balance_Start();
						}
					}
					else if (strcmp(Name, "off") == 0)
					{
						Balance_Stop();
					}
				}
			}
							
			else if (strcmp(Tag, "slider") == 0)			//滑杆数据包：[slider,滑杆名称,数值]
			{
				
				char *Name = strtok(NULL, ",");
				char *Value = strtok(NULL, ",");
				if (Name != NULL && Value != NULL)
				{
					if (strcmp(Name , "AngleKp") == 0)
						AnglePID.Kp = atof(Value);
					
					if (strcmp(Name,"AngleKi") == 0)
						AnglePID.Ki = atof(Value);
					
					if (strcmp(Name,"AngleKd") == 0)
						AnglePID.Kd = atof(Value);
					
					if (strcmp(Name,"SpeedKp") == 0)
						SpeedPID.Kp = atof(Value);
					
					if (strcmp(Name,"SpeedKi") == 0)
						SpeedPID.Ki = atof(Value);
					
					if (strcmp(Name,"SpeedKd") == 0)
						SpeedPID.Kd = atof(Value);
					
					if (strcmp(Name,"TurnKp") == 0)
						TurnPID.Kp = atof(Value);
					
					if (strcmp(Name,"TurnKi") == 0)
						TurnPID.Ki = atof(Value);
					
					if (strcmp(Name,"TurnKd") == 0)
						TurnPID.Kd = atof(Value);
					
					if (strcmp(Name,"OutOffset") == 0)
						AnglePID.OutOffset = atof(Value);
				}
				
				else { BlueSerial_RxFlag = 0;}
				
			}
			else if(strcmp(Tag , "joystick") == 0 )	//摇杆数据包：[joystick,左水平,左垂直,右水平,右垂直]
			{
				
				BtTimeout = 0;
				
				char *p = strtok(NULL, ",");
				
				if( p != NULL)
				{
					ch1 = atoi(p);
				}
				
				p = strtok(NULL, ",");
				if( p != NULL)
				{
					ch2 = atoi(p);
				}
				
				p = strtok(NULL, ",");
				if( p != NULL)
				{
					ch3 = atoi(p);
				}
				
				p = strtok(NULL, ",");
				if( p != NULL)
				{
					ch4 = atoi(p);
				}
				
				/*摇杆死区：中位附近的小值当作0，避免零点漂移导致车慢慢跑、慢慢转*/
				if (ch2 > -JOYSTICK_DEAD_ZONE && ch2 < JOYSTICK_DEAD_ZONE) {ch2 = 0;}
				if (ch3 > -JOYSTICK_DEAD_ZONE && ch3 < JOYSTICK_DEAD_ZONE) {ch3 = 0;}
				
				/*摇杆回中时清掉速度环/转向环的积分：
				  否则积分残留会让车松手后继续冲、继续自转（积分饱和）*/
				if (ch2 == 0) {SpeedPID.ErrorInt = 0;}
				if (ch3 == 0) {TurnPID.ErrorInt = 0;}
				
				SpeedPID.Target = ch2 / 25.0;
				
				TurnPID.Target = ch3 / 25.0;
			}
			
			BlueSerial_RxFlag = 0;			//处理完成，标志位清0，允许接收下一个数据包（必须放在所有分支外面）
			
		}
		
		/*蓝牙串口打印波形，需配合蓝牙串口小程序实现波形绘制*/
//		BlueSerial_Printf("[plot,%f,%f]", TurnPID.Target, DifSpeed);	//调好车再打开，会占用约45ms
	
	}
}


void TIM1_UP_IRQHandler(void)
{
	static   uint16_t Count0, Count1;
	
	/*ELRS丢信号判断：超过100ms没收到有效帧，就认为失控*/
	if (ELRS_Timeout < 1000) {ELRS_Timeout++;}
	if (ELRS_Timeout > 100)  {ELRS_Lost = 1;}
	
	if (TIM_GetITStatus(TIM1, TIM_IT_Update) == SET)
	{
		
		TIM_ClearITPendingBit(TIM1, TIM_IT_Update);
		
		Key_Tick();
		
		/*定时中断函数1ms自动执行一次*/
		
		
		/*如果中断函数退出前，标志位又置1了，说明中断函数执行时间超过了定时时间（1ms）*/
		
		
		Count0 ++;
		
		if (Count0 >= 10)
		{
			Count0  = 0; 
			
			/*在中断里读取MPU6050，可以保证读取间隔严格为1ms*/
			/*但要保证MPU6050_GetData执行时间不超过1ms*/
			MPU6050_GetData(&AX, &AY, &AZ, &GX, &GY, &GZ);
			
			/*校准陀螺仪Y轴零漂*/
			/*此值需实测确定，不同的设备零漂一般不同*/
			/*实测方法是，在完全静止时，观察OLED显示的GY值，即为零漂值*/
			/*然后在此处将零漂值减去，使得完全静止时，GY值为0*/
			GY -= GYRO_OFFSET;
			
			/*由加速度计计算得到角度值*/
			/*atan2计算反正切，得到角度（弧度制）， / 3.14159 * 180可将弧度制转为角度值*/
			AngleAcc = -atan2(AX, AZ) / 3.14159 * 180;
			
			AngleAcc += ACC_OFFSET;
			
			/*由陀螺仪积分得到角度值*/
			/*互补滤波下，角度积分要在上次滤波后的Angle上进行*/
			/*公式中32768是int16_t变量的最大值，2000是陀螺仪配置的满量程2000度每秒，0.01是定时时间10ms*/
			AngleGyro = Angle + GY / 32768.0 * 2000 * 0.01 ;
			
			/*执行互补滤波*/
			float Alpha = 0.01;		//互补滤波系数，值越大，越偏向于加速度计，值越小，越偏向于陀螺仪
			Angle = Alpha * AngleAcc + (1 - Alpha) * AngleGyro ;		//互补滤波计算，得到稳定的角度值
			
			/*由加速度计计算横滚角，用于判断左右侧翻*/
			AngleRoll = atan2(AY, AZ) / 3.14159 * 180;
			
			/*ELRS遥控控制（放在中断里，保证不受OLED刷新、蓝牙发送的影响）*/
			if (ELRS_Lost)
			{
				Balance_Stop();							//丢信号必须停车
			}
			else if (ELRS_Ch[ELRS_CH_ARM] > 1300)		//拨杆打到解锁位置
			{
				int16_t thr, str;
				
				if (RunFlag == 0) {Balance_Start();}	//内部会检查车身是否竖直
				if (RunFlag)
				{
					thr = (int16_t)Map(ELRS_Ch[ELRS_CH_THROTTLE], 172, 1811, -100, 100);
					str = (int16_t)Map(ELRS_Ch[ELRS_CH_STEER],    172, 1811, -100, 100);
					
					if (thr > -8 && thr < 8) {thr = 0; SpeedPID.ErrorInt = 0;}	//死区+回中清积分
					if (str > -8 && str < 8) {str = 0; TurnPID.ErrorInt = 0;}
					
					SpeedPID.Target = thr / 25.0;
					TurnPID.Target  = str / 25.0;
				}
			}
			else
			{
				Balance_Stop();							//拨杆没解锁，停车
			}
			
			/*倒地保护：前后倾或左右倾超过±50°立即停机*/
			if (Angle > 50 || Angle < -50 || AngleRoll > 50 || AngleRoll < -50)
			{
				Balance_Stop();
			}
			
			if (RunFlag)
			{
									
				AnglePID.Actual = Angle;
				PID_Update(&AnglePID);				
				AvePWM = -AnglePID.Out;
				
				LeftPWM = AvePWM + DifPWM / 2;				
				RightPWM = AvePWM - DifPWM / 2 ;
				
				if (LeftPWM > 100) {LeftPWM = 100;} else if (LeftPWM < -100) {LeftPWM = -100;}
				if (RightPWM > 100) {RightPWM = 100;} else if (RightPWM < -100) {RightPWM = -100;}
				
				Motor_SetPWM(1,LeftPWM);
				Motor_SetPWM(2,RightPWM);
												
			}	
			
			else
			{
				Motor_SetPWM(1,0);
				
				Motor_SetPWM(2,0);
			}
			
			
		}
		
		
		
		Count1 ++;
		if ( Count1 >= 50)
		{
			Count1 = 0;
			
			LeftSpeed = Encoder_Get(1) / 44.0 / 0.05 / 9.27666 ;
			RightSpeed = Encoder_Get(2) / 44.0 / 0.05 / 9.27666;
			
			AveSpeed = (LeftSpeed + RightSpeed ) / 2;
			DifSpeed = LeftSpeed - RightSpeed; 
			
			if (RunFlag)
			{	
				SpeedPID.Actual = AveSpeed;
				PID_Update(&SpeedPID);
				AnglePID.Target = SpeedPID.Out ;
				
				TurnPID.Actual = DifSpeed;
				PID_Update(&TurnPID);
				DifPWM = TurnPID.Out;
					
			}
		}
			
		/*中断函数退出前，再次检查标志位*/
		if (TIM_GetITStatus(TIM1, TIM_IT_Update) == SET)
		{
			/*标志位又置1了，说明中断函数执行时间超过了定时时间（1ms）*/
			/*置TimerErrorFlag为1，表示定时中断错误*/
			TimerErrorFlag = 1;
			
			/*清标志位，避免中断连续触发，导致主函数完全无法执行*/
			TIM_ClearITPendingBit(TIM1, TIM_IT_Update);
		}
		
		/*中断函数退出前，读取计数器的值，此值可用于测量中断函数的具体执行时间*/
		TimerCount = TIM_GetCounter(TIM1);
	}
}

