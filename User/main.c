#include "MotorConfig.h"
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
	Delay_ms(20);

	SCB -> SCR &= ~(SCB_SCR_SLEEPDEEP_Msk | SCB_SCR_SLEEPONEXIT_Msk);
	AD_SetCurrentCallback(MotorApp_Update);
	uint32_t last = TIM5 -> CNT;

	CoreDebug -> DEMCR |= CoreDebug_DEMCR_TRCENA_Msk;
	DWT -> CYCCNT = 0;
	DWT -> CTRL |= DWT_CTRL_CYCCNTENA_Msk;

	while(1)
	{
		const uint32_t elapsed = TIM5 -> CNT - last;
		if (elapsed >= VOFA_PERIOD_TICKS)
		{
			last += elapsed - elapsed % VOFA_PERIOD_TICKS;
			VOFA_Process();//处理VOFA串口接收数据
		}
		
		__DSB();
		__WFI();
	}
}
