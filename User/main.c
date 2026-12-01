#include "stm32f4xx.h"
#include "FocMath.h"
#include "Encoder.h"
#include "Power.h"
#include "Delay.h"
#include "math.h"
#include "VOFA.h"
#include "LED.h"
#include "PWM.h"
#include "ADC.h"
#include "PID.h"
#include "Key.h"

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

#define OPEN_LOOP_POWER_TEST 1  // 0：观察CCR，1：允许短时使能PWM

typedef enum
{
    OPEN_LOOP_WAIT_RELEASE,
    OPEN_LOOP_WAIT_PRESS,
    OPEN_LOOP_RUNNING,
    OPEN_LOOP_STOPPED,
    OPEN_LOOP_FAULT
} OPEN_LOOP_STATE;

typedef struct
{
    float theta;
    float ud;
    float vbus;
    uint16_t ccr_u, ccr_v, ccr_w;
	float mean_iu;
	float mean_iw;
    OPEN_LOOP_STATE state;
} FOC_OPEN_LOOP_TEST;

typedef struct 
{
	float iq_ref;
	float iq, id;
	float vd, vq;
	uint16_t ccr_u, ccr_v, ccr_w;
	int valid;
} FOC_CURRENT_TEST;

typedef struct
{
	ADC_CURRENT_SAMPLE sample;
	float iu, iv, iw;
	float id, iq, theta;
	uint32_t period_cycles;
	uint32_t peak_cycles;
	FOC_OPEN_LOOP_TEST test;
} FOC_FEEDBACK;

static volatile FOC_FEEDBACK feedback;
static float offset_u;
static float offset_w;
static uint16_t encoder_zero;
static const float amp_per_count = (3.3f / 4096.0f) / 0.044f;

static void FOC_OpenLoopStop(OPEN_LOOP_STATE state)
{
    PWM_OutputDisable();
    feedback.test.ud = 0.0f;
    feedback.test.state = state;
}

static void FOC_OpenLoopTest(const Clarke *phase)
{
	static float sum_iu, sum_iw;
	static uint32_t press_ticks;
	static uint32_t run_ticks;
	const float theta = 0.0f;
	
	const Key_GPIO *key = &Key_GPIO_List[KEY1];
	const int pressed = GPIO_ReadInputDataBit(key -> GPIO_Port, key -> GPIO_Pin) == Bit_RESET;
    const float vbus = (float)AD_GetValue(Ubus) * ((3.3f / 4096.0f) * 11.0f);
    feedback.test.vbus = vbus;

	if (feedback.test.state == OPEN_LOOP_WAIT_RELEASE)
	{
		if (!pressed)
			feedback.test.state = OPEN_LOOP_WAIT_PRESS;
		return;
	}
	if (feedback.test.state == OPEN_LOOP_WAIT_PRESS)
	{
		if (!pressed)
		{
			press_ticks = 0;
			return;
		}
		if (++press_ticks < 200)
			return;
		feedback.test.state = OPEN_LOOP_RUNNING;
	}
    if (feedback.test.state != OPEN_LOOP_RUNNING)
        return;
    if (!pressed || run_ticks >= 6000)
    {
        FOC_OpenLoopStop(OPEN_LOOP_STOPPED);
        return;
    }

    if ((OPEN_LOOP_POWER_TEST && !(vbus >= 10.0f && vbus <= 13.5f)) ||
        fabsf(phase->Iu) > 1.2f || fabsf(phase->Iv) > 1.2f ||
        fabsf(phase->Iw) > 1.2f)
    {
        FOC_OpenLoopStop(OPEN_LOOP_FAULT);
        return;
    }

	const float two_pi = 6.283185307f;
	const float voltage_ratio = (run_ticks < 2000U) ? (float)run_ticks / 2000.0f : 1.0f;

    if (run_ticks >= 5000U)
    {
        const float speed_ratio = (run_ticks < 10000U) ? (float)(run_ticks - 5000U) / 5000.0f : 1.0f;
    }
    IPark voltage = {.Ds = 0.10f * voltage_ratio, .Theta = theta};
    IParkCale(&voltage);

    SVPWM pwm = {.Ualpha = voltage.Alpha, .Ubeta = voltage.Beta};
    if (!SvpwmCale(&pwm, OPEN_LOOP_POWER_TEST ? vbus : 12.0f))
    {
        FOC_OpenLoopStop(OPEN_LOOP_FAULT);
        return;
    }
    const float arr = (float)(PWM_TIM_PERIOD - 1U);
    const uint16_t ccr_u = (uint16_t)((1.0f - pwm.Ta) * arr + 0.5f);
    const uint16_t ccr_v = (uint16_t)((1.0f - pwm.Tb) * arr + 0.5f);
    const uint16_t ccr_w = (uint16_t)((1.0f - pwm.Tc) * arr + 0.5f);

    PWM_SetCompare_CH1(ccr_u);
    PWM_SetCompare_CH2(ccr_v);
    PWM_SetCompare_CH3(ccr_w);

    feedback.test.theta = theta;
    feedback.test.ud = voltage.Ds;
    feedback.test.ccr_u = ccr_u;
    feedback.test.ccr_v = ccr_v;
    feedback.test.ccr_w = ccr_w;

    if (OPEN_LOOP_POWER_TEST && run_ticks == 0U)
        PWM_OutputEnable();

	if (run_ticks >= 3000U)
	{
		sum_iu += phase->Iu;
		sum_iw += phase->Iw;

		const float count = (float)(run_ticks - 3000U + 1U);

		feedback.test.mean_iu = sum_iu / count;
		feedback.test.mean_iw = sum_iw / count;
	}
	run_ticks++;
}

//static float FOC_TestPi(PID_Pos *pi, float voltage_limit)
//{
//	const float previous_sum = pi -> increment;
//	PID_Position(pi);
//	const float output = limit_value(pi -> out, voltage_limit, -voltage_limit);
//	if ((pi -> out - output) * pi -> err > 0.0f)
//		pi -> increment = previous_sum;
//	
//	return output;
//}

//static FOC_CURRENT_TEST FOC_CurrentLoopTest(float theta)
//{
//    static PID_Pos pi_id = {.p = 1.0f, .i = 0.05f, .point_limits = 12.0f};
//    static PID_Pos pi_iq = {.p = 1.0f, .i = 0.05f, .point_limits = 12.0f};
//	static uint32_t step;

//	const float vbus = 12.0f;
//	const float voltage_limit = 0.6f;
//	const float r = 1.0f;
//	const float ts_over_l = 0.0001f / 0.01f;

//	if (step < 2000)
//		pi_iq.set = 0.5f;
//	else if (step < 4000)
//		pi_iq.set = 1.0f;
//	else
//		pi_iq.set = -0.5f;
//	
//	if (++step == 6000)
//		step = 0;
//	FOC_CURRENT_TEST result = {0};
//	result.iq_ref = pi_iq.set;
//    result.iq = pi_iq.actual;
//    result.id = pi_id.actual;
//    result.vd = FOC_TestPi(&pi_id, voltage_limit);
//    result.vq = FOC_TestPi(&pi_iq, voltage_limit);

//    IPark voltage = {.Ds = result.vd, .Qs = result.vq, .Theta = theta};
//    IParkCale(&voltage);
//    SVPWM pwm = {.Ualpha = voltage.Alpha, .Ubeta = voltage.Beta, .Ta = 0.5f, .Tb = 0.5f, .Tc = 0.5f};
//	result.valid = SvpwmCale(&pwm, vbus);

//	const float arr = (float)(PWM_TIM_PERIOD - 1);
//    result.ccr_u = (uint16_t)((1.0f - pwm.Ta) * arr + 0.5f);
//    result.ccr_v = (uint16_t)((1.0f - pwm.Tb) * arr + 0.5f);
//    result.ccr_w = (uint16_t)((1.0f - pwm.Tc) * arr + 0.5f);

//	PWM_SetCompare_CH1(result.ccr_u);
//    PWM_SetCompare_CH2(result.ccr_v);
//    PWM_SetCompare_CH3(result.ccr_w);

//    const float ccr_mean = (result.ccr_u + result.ccr_v + result.ccr_w) / 3.0f;
//    const float volts_per_count = vbus / arr;

//    Park applied = {.Alpha = (ccr_mean - result.ccr_u) * volts_per_count, .Beta = (result.ccr_w - result.ccr_v) * volts_per_count * 0.577350269f, .Theta = theta};
//	ParkCale(&applied);

//    pi_id.actual += ts_over_l * (applied.Ds - r * pi_id.actual);
//    pi_iq.actual += ts_over_l * (applied.Qs - r * pi_iq.actual);

//	return result;
//}

static void FOC_UpdataFeedback(const ADC_CURRENT_SAMPLE *sample)
{
	static uint32_t previous_start;
	const uint32_t start = DWT -> CYCCNT;
	const uint32_t counts_per_rev = 4096;
	const uint32_t pole_pairs = 10;

	const uint16_t relative_count = (uint16_t)(Encoder_GetCount() - encoder_zero);
	const uint32_t electrical_count = ((uint32_t)relative_count * pole_pairs) % counts_per_rev;

	Clarke phase = {0};
	phase.Iu = ((float)sample -> raw_u - offset_u) * amp_per_count;
	phase.Iw = ((float)sample -> raw_w - offset_w) * amp_per_count;
	phase.Iv = -phase.Iu - phase.Iw;
	ClarkeCale(&phase);

    Park dq = {0};
    dq.Alpha = phase.Alpha;
    dq.Beta = phase.Beta;
    dq.Theta = (float)electrical_count * (6.283185307f / (float)counts_per_rev);
    ParkCale(&dq);

	feedback.sample = *sample;
    feedback.iu = phase.Iu;
    feedback.iv = phase.Iv;
    feedback.iw = phase.Iw;
    feedback.id = dq.Ds;
    feedback.iq = dq.Qs;
    feedback.theta = dq.Theta;

	feedback.period_cycles = (previous_start == 0) ? 0 : start - previous_start;
	previous_start = start;

	FOC_OpenLoopTest(&phase);

	const uint32_t elapsed = DWT -> CYCCNT - start;
	if (elapsed > feedback.peak_cycles)
		feedback.peak_cycles = elapsed;
}

int main(void)
{
	Delay_Init(168);		//初始化延时函数（F407主频168MHz）
	VOFA_Init(115200);		//初始化VOFA串口通信（波特率115200）
	LED_Init();				//初始化LED
	AD_Init();				//初始化ADC
    Encoder_Init();
	Key_Init();
	PWM_Init();				//初始化PWM
	PowerHold_Init();
	PowerHold_Set(ON);
	PWM_SetCompareAll(PWM_TIM_PERIOD / 2U);

	Delay_ms(20);

	const uint32_t sample_count = 256;
	int32_t sum_u = 0;
	int32_t sum_w = 0;

	float data[14] = {0};
	uint32_t tick = 0;

	for (uint32_t i = 0; i < sample_count; i++)
	{
		const ADC_CURRENT_SAMPLE sample = AD_GetCurrentSample();
		sum_u += sample.raw_u;
		sum_w += sample.raw_w;
		Delay_ms(1);
	}

	offset_u = (float)sum_u / (float)sample_count;
	offset_w = (float)sum_w / (float)sample_count;
	encoder_zero = Encoder_GetCount();

	CoreDebug -> DEMCR |= CoreDebug_DEMCR_TRCENA_Msk;
	DWT -> CYCCNT = 0;
	DWT -> CTRL |= DWT_CTRL_CYCCNTENA_Msk;

	AD_SetCurrentCallback(FOC_UpdataFeedback);

	/*
	PWM_SetCompareAll(PWM_TIM_PERIOD / 2);
	Delay_ms(1000);
	PWM_OutputEnable();
	LED_Set(GREEN);
	*/

	while(1)
	{
		VOFA_Process();//处理VOFA串口接收数据

		const uint32_t primask = __get_PRIMASK();
		__disable_irq();
		const FOC_FEEDBACK latest = feedback;
		__set_PRIMASK(primask);

		data[0] = latest.test.theta;       // 指令电角度，rad
		data[1] = latest.theta;            // 编码器电角度，rad
		data[2] = latest.test.ud;          // 指令电压，V
		data[3] = latest.test.vbus;        // 实测母线电压，V
		data[4] = latest.iu;
		data[5] = latest.iv;
		data[6] = latest.iw;
		data[7] = (float)latest.test.state;
		data[8] = (float)latest.test.ccr_u;
		data[9] = (float)latest.test.ccr_v;
		data[10] = (float)latest.test.ccr_w;
		data[11] = (float)latest.peak_cycles / 168.0f;
		data[12] = latest.test.mean_iu;
		data[13] = latest.test.mean_iw;
		VOFA(data, 14);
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
