#include "MotorApp.h"

static FOC_ALIGN align;
static float offset_u, offset_w;
static const float amp_per_count = BOARD_ADC_VREF_V / (BOARD_ADC_FULL_SCALE * BOARD_CURRENT_GAIN_VA);
static const float volt_per_count = BOARD_ADC_VREF_V * BOARD_VBUS_DIVIDER / BOARD_ADC_FULL_SCALE;

static void CalibrateCurrentOffset(void)
{
    const uint32_t samples = 256U;
    uint32_t sum_u = 0;
    uint32_t sum_w = 0;
    uint32_t last = 0;

    Delay_ms(20);

    for (uint32_t i = 0; i < samples; ++i)
    {
        const ADC_CURRENT_SAMPLE sample = AD_GetCurrentSample();
        if (sample.sequence == last)
        {
            align.state = FOC_ALIGN_FAULT;
            LED_Set(RED);
            return;
        }
        last = sample.sequence;
        sum_u += sample.raw_u;
        sum_w += sample.raw_w;
        Delay_ms(1);
    }
    offset_u = (float)sum_u / samples;
    offset_w = (float)sum_w / samples;

    if (offset_u <= 1800.0f || offset_u >= 2300.0f || offset_w <= 1800.0f || offset_w >= 2300.0f)
    {
        align.state = FOC_ALIGN_FAULT;
        LED_Set(RED);
    }
}

static void MotorData_Measure(MOTOR_INPUT *input, const ADC_CURRENT_SAMPLE *sample)
{
    static float filtered_peak;
    static uint8_t previous_over;

    input -> count = Encoder_GetCount();
    input -> vbus = (float)AD_GetValue(Ubus) * volt_per_count;

    input -> iu = ((float)sample -> raw_u - offset_u) * amp_per_count;
    input -> iw = ((float)sample -> raw_w - offset_w) * amp_per_count;
    const float iv = -input -> iu - input -> iw;
    input->i_peak = fmaxf(fabsf(iv), fmaxf(fabsf(input -> iu), fabsf(input -> iw)));

    filtered_peak += MOTOR_OC_FILTER_ALPHA * (input -> i_peak - filtered_peak);
    input->filtered_i_peak = filtered_peak;

    const float fast_counts = MOTOR_OC_FAST_A / amp_per_count;
    const uint8_t raw_fast = fabsf((float)sample -> u1 - offset_u) > fast_counts || fabsf((float)sample -> u2 - offset_u) > fast_counts || fabsf((float)sample -> w1 - offset_w) > fast_counts || fabsf((float)sample -> w2 - offset_w) > fast_counts;
    
    const uint8_t avg_fast = input -> i_peak > MOTOR_OC_FAST_A;
    const uint8_t sustained = filtered_peak > MOTOR_OC_FILTERED_A || (previous_over && input -> i_peak > MOTOR_OC_FILTERED_A);
    previous_over = input -> i_peak > MOTOR_OC_FILTERED_A;
    input -> over = raw_fast || avg_fast || sustained;

    input -> drive_ok = input -> vbus >= BOARD_VBUS_PROTECT_MIN_V && input -> vbus <= BOARD_VBUS_PROTECT_MAX_V && !input -> over;
}

static uint8_t Motor_ApplyPwm(SVPWM *pwm, float vbus, uint32_t tick)
{
    if (!SvpwmCale(pwm, vbus))
        return 0;

    const float arr = (float)(PWM_TIM_PERIOD - 1U);
    PWM_SetCompare_CH1((uint16_t)((1.0f - pwm -> Ta) * arr + 0.5f));
    PWM_SetCompare_CH2((uint16_t)((1.0f - pwm -> Tb) * arr + 0.5f));
    PWM_SetCompare_CH3((uint16_t)((1.0f - pwm -> Tc) * arr + 0.5f));
    if (tick == 1U)
        PWM_OutputEnable();
    else if (!(PWM_TIM->BDTR & TIM_BDTR_MOE))
        return 0;

    return 1;
}

static void Motor_EnterFault(void)
{
    PWM_SetZeroVector();
    align.state = FOC_ALIGN_FAULT;
}

void MotorApp_Init(void)
{
    PWM_SetZeroVector();
    CalibrateCurrentOffset();
}

void MotorApp_Update(const ADC_CURRENT_SAMPLE *sample)
{
    static uint16_t anchor;
    static uint32_t stable_ticks;

    if (align.state == FOC_ALIGN_DONE || align.state == FOC_ALIGN_FAULT || align.state == FOC_ALIGN_STOPPED)
        return;
    MOTOR_INPUT input;
    MotorData_Measure(&input, sample);

    if (Key_Check(KEY3, KEY_HOLD))
    {
        PWM_SetZeroVector();
        align.state = FOC_ALIGN_STOPPED;
        LED_Set(NONE);
        return;
    }

    if (align.state == FOC_ALIGN_IDLE)
    {
        const uint16_t move = (uint16_t)(input.count - anchor);
        const uint32_t stable_target = FOC_MS_TO_TICKS(500U);

        if (!input.drive_ok || (move > FOC_ALIGN_STABLE_COUNTS && move < 65536U - FOC_ALIGN_STABLE_COUNTS))
        {
            anchor = input.count;
            stable_ticks = 0;
            return;
        }
        if (stable_ticks < stable_target)
        {
            ++stable_ticks;
            if (stable_ticks < stable_target)
                return;
        }
        if (input.filtered_i_peak > MOTOR_OC_IDLE_A || input.i_peak > MOTOR_OC_FILTERED_A)
            return;
        if (!FOC_AlignmentInit(&align, 1))
        {
            Motor_EnterFault();
            LED_Set(RED);
            return;
        }
        LED_Set(BLUE);
    }

    if (!input.drive_ok)
    {
        Motor_EnterFault();
        LED_Set(RED);
        return;
    }

    SVPWM pwm;
    switch (FOC_Alignment(&align, &pwm, input.count))
    {
        case FOC_ALIGN_RUNNING:
            if (!Motor_ApplyPwm(&pwm, input.vbus, align.tick))
            {
                Motor_EnterFault();
                LED_Set(RED);
            }
            return;
        case FOC_ALIGN_DONE:
            PWM_SetZeroVector();
            LED_Set(GREEN);
            return;
        case FOC_ALIGN_FAULT:
            Motor_EnterFault();
            LED_Set(RED);
            return;
        case FOC_ALIGN_STOPPED:
            PWM_SetZeroVector();
            LED_Set(NONE);
            return;
        default:
            Motor_EnterFault();
            LED_Set(RED);
            return;
    }
}
