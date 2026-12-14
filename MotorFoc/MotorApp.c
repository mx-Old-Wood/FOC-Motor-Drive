#include "MotorApp.h"

static FOC_ALIGN align;
static float offset_u, offset_w;
static float amp_per_count = BOARD_ADC_VREF_V / (BOARD_ADC_FULL_SCALE * BOARD_CURRENT_GAIN_VA);
static float volt_per_count = BOARD_ADC_VREF_V * BOARD_VBUS_DIVIDER / BOARD_ADC_FULL_SCALE;

static void CalibrateCurrentOffset(void)
{
    const uint32_t samples = 256U;
    uint32_t sum_u = 0;
    uint32_t sum_w = 0;
    uint32_t last = 0;

    PWM_SetZeroVector();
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

void MotorApp_Init(void)
{
    PWM_SetZeroVector();
    CalibrateCurrentOffset();
}


