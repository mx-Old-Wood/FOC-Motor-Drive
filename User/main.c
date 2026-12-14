#include "stm32f4xx.h"
#include "MotorApp.h"
#include "Encoder.h"
#include "Power.h"
#include "Delay.h"
#include "math.h"
#include "VOFA.h"
#include "LED.h"
#include "PWM.h"
#include "ADC.h"
#include "Key.h"


int main(void)
{
    NVIC_PriorityGroupConfig(NVIC_PriorityGroup_2);

	Delay_Init(168);		//初始化延时函数（F407主频168MHz）
	VOFA_Init(115200);		//初始化VOFA串口通信（波特率115200）
	LED_Init();				//初始化LED
	AD_Init();				//初始化ADC
    Encoder_Init();
	Key_Init();
	PWM_Init();				//初始化PWM
	PowerHold_Init();
	PowerHold_Set(ON);
    MotorApp_Init();
    AD_SetCurrentCallback(MotorApp_Update);

	Delay_ms(20);

//	float data[16] = {0};
	uint32_t tick = 0;

	CoreDebug -> DEMCR |= CoreDebug_DEMCR_TRCENA_Msk;
	DWT -> CYCCNT = 0;
	DWT -> CTRL |= DWT_CTRL_CYCCNTENA_Msk;

//	AD_SetCurrentCallback(FOC_UpdataFeedback);

	/*
	PWM_SetCompareAll(PWM_TIM_PERIOD / 2);
	Delay_ms(1000);
	PWM_OutputEnable();
	LED_Set(GREEN);
	*/

	while(1)
	{
		VOFA_Process();//处理VOFA串口接收数据

//      data[0] = pi_id.set;
//      data[1] = id_feedback;
//      data[2] = pi_iq.set;
//		data[3] = iq_feedback;
//		data[4] = pi_id.out;
//		data[5] = pi_iq.out;
//		data[6] = (float)valid;
//		data[7] = (float)test_step * sim_ts;
//		VOFA(data, 8);

		tick++;
		Delay_ms(1); //延时1ms
	}
}
