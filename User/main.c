#include "stm32f4xx.h"
#include "FocMath.h"
#include "Encoder.h"
#include "Delay.h"
#include "VOFA.h"
#include "LED.h"
#include "PWM.h"
#include "ADC.h"
#include "PID.h"

/*
static const uint16_t pwm_test_compare[] = 
{
	PWM_TIM_PERIOD * 90 / 100,
	PWM_TIM_PERIOD * 75 / 100,
	PWM_TIM_PERIOD * 50 / 100,
	PWM_TIM_PERIOD * 25 / 100,
	PWM_TIM_PERIOD * 10 / 100
};
*/

int main(void)
{
	Delay_Init(168);		//初始化延时函数（F407主频168MHz）
	VOFA_Init(115200);		//初始化VOFA串口通信（波特率115200）
	LED_Init();				//初始化LED
	AD_Init();				//初始化ADC
    Encoder_Init();
	PWM_Init();				//初始化PWM

	Delay_ms(20);

	const uint32_t sample_count = 256;
	int32_t sum_u = 0;
	int32_t sum_w = 0;
	const float sensitivity = 0.044f;
	const float amp_per_count = (3.3f / 4096.0f) / sensitivity;

	float data[14] = {0};
	uint32_t tick = 0;

	for (uint32_t i = 0; i < sample_count; i++)
	{
		const ADC_CURRENT_SAMPLE sample = AD_GetCurrentSample();
		sum_u += sample.raw_u;
		sum_w += sample.raw_w;
		Delay_ms(1);
	}

	const float offset_u = (float)sum_u / (float)sample_count;
	const float offset_w = (float)sum_w / (float)sample_count;
	const uint16_t encoder_zero = Encoder_GetCount();
	const uint32_t counts_per_rev = 4096;
	const uint32_t pole_pairs = 10;

	/*
	PWM_SetCompareAll(PWM_TIM_PERIOD / 2);
	Delay_ms(1000);
	PWM_OutputEnable();
	LED_Set(GREEN);
	*/

	while(1)
	{
		VOFA_Process();//处理VOFA串口接收数据

		const ADC_CURRENT_SAMPLE sample = AD_GetCurrentSample();
		const float raw_u = (float)sample.raw_u;
		const float raw_w = (float)sample.raw_w;
		const float current_u = (raw_u - offset_u) * amp_per_count;
		const float current_w = (raw_w - offset_w) * amp_per_count;
		const uint16_t relative_count = (uint16_t)(Encoder_GetCount() - encoder_zero);
		const uint32_t electrical_count = ((uint32_t)relative_count * pole_pairs) % counts_per_rev;

		Clarke phase = {0};
		phase.Iu = current_u;
		phase.Iw = current_w;
		phase.Iv = -phase.Iu - phase.Iw;
		ClarkeCale(&phase);

		Park dq = {0};
		dq.Alpha = phase.Alpha;
		dq.Beta = phase.Beta;
		dq.Theta = (float)electrical_count * (6.283185307f / (float)counts_per_rev);
		ParkCale(&dq);

        data[0] = raw_u;
        data[1] = raw_w;
        data[2] = offset_u;
		data[3] = offset_w;
		data[4] = raw_u - offset_u;
		data[5] = raw_w - offset_w;
		data[6] = current_u;
		data[7] = current_w;
		data[8]  = phase.Iv; // V相重构电流，A
		data[9]  = dq.Ds;    // Id，A
		data[10] = dq.Qs;    // Iq，A
		data[11] = dq.Theta; // 测试电角度，rad
		VOFA(data, 12);
		Delay_ms(20);

        // data[0] = pi_id.set;
        // data[1] = id_feedback;
        // data[2] = pi_iq.set;
		// data[3] = iq_feedback;
		// data[4] = pi_id.out;
		// data[5] = pi_iq.out;
		// data[6] = (float)valid;
		// data[7] = (float)test_step * sim_ts;
		// VOFA(data, 8);

		// if (tick % 10U == 0U)
		// {
		// 	const uint16_t count = Encoder_GetCount();
		// 	const uint16_t delta = (uint16_t)(count - encoder_test_zero);
		// 	const int32_t signed_delta = (delta < 32768U) ? (int32_t)delta : (int32_t)delta - 65536;
		// 	const int32_t relative = encoder_direction * signed_delta;
		// 	int32_t mechanical_count = relative % counts_per_rev;

		// 	if (mechanical_count < 0)
		// 		mechanical_count += counts_per_rev;

		// 	const int32_t electrical_count = (mechanical_count * pole_pairs_test) % counts_per_rev;
		// 	const float degrees_per_count = 360.0f / (float)counts_per_rev;

		// 	data[0] = (float)count;
		// 	data[1] = (float)relative;
		// 	data[2] = (float)mechanical_count * degrees_per_count;
		// 	data[3] = (float)electrical_count * degrees_per_count;
		// 	VOFA(data, 4);
		// }
		/*
		if (tick % 2000 == 0 && tick != 0)
		{
			PWM_SetCompareAll(pwm_test_compare[tick / 2000 - 1]);
			if (tick / 2000 >= 5)
				tick = 0;
		}
		*/

		tick++;
		Delay_ms(1); //延时1ms
	}
}
