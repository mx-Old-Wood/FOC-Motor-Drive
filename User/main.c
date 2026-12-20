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

/**
  *  @brief		主函数,初始化外设并周期调度VOFA
  *  @param		无
  *  @retval	无
  *  @memo		主循环按TIM5时基处理收发
  **/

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
	
	uint32_t last_vofa_send = last;
	MOTOR_VOFA_DATA sent_data;
	float data[8];

	while(1)
	{
		const uint32_t elapsed = TIM5 -> CNT - last;
		if (elapsed >= VOFA_PERIOD_TICKS)
		{
			last += elapsed - elapsed % VOFA_PERIOD_TICKS;
			VOFA_Process();//处理VOFA串口接收数据
		
			if ((uint32_t)(last - last_vofa_send) >= VOFA_PERIOD_TICKS * 10U)  // 10ms 发一帧，约 100Hz
			{
				last_vofa_send = last;

				MotorAPP_Get_VOFA_Data(&sent_data);
				data[0] = sent_data.rpm;
				data[1] = sent_data.ref_rpm;
				data[2] = sent_data.iq_ref;
				data[3] = sent_data.iq;
				data[4] = sent_data.id;
				data[5] = sent_data.vq;
				data[6] = (float)sent_data.mode;
				data[7] = (float)sent_data.fault;

				VOFA(data, 8);
			}
		}
		
		__DSB();
		__WFI();
	}
}
