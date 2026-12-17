#include "MotorApp.h"

static FOC_ALIGN align;
static MOTOR_DRIVE drive;
static uint8_t bias_ready;
static float offset_u, offset_w;
static float feedback_bias_u, feedback_bias_w;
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

static void Motor_EnterFault(void)
{
    PWM_SetZeroVector();
    drive.tick = 0U;
    drive.iq_ref = 0.0f;
    align.state = FOC_ALIGN_FAULT;
    LED_Set(RED);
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

    filtered_peak = LowPass_Update(filtered_peak, input -> i_peak, MOTOR_OC_FILTER_ALPHA);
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
    return (PWM_TIM->BDTR & TIM_BDTR_MOE) != 0U;
}

static uint8_t Motor_UpdateCurrent(const MOTOR_INPUT *input, float id_ref, float iq_ref)
{
    Clarke *phase = &drive.phase;
    Park dq = {0};
    IPark voltage = {0};
    SVPWM pwm = {0};

    phase -> Iu = LowPass_Update(phase -> Iu, input->iu, FOC_CURRENT_FILTER_ALPHA);
    phase -> Iw = LowPass_Update(phase -> Iw, input->iw, FOC_CURRENT_FILTER_ALPHA);
    phase -> Iv = -(phase -> Iu + phase -> Iw);

    ClarkeCale(phase);
    dq.Theta = FOC_ElectricalAngle(input -> count, align.midpoint_count);
    dq.Alpha = phase -> Alpha;
    dq.Beta = phase -> Beta;
    ParkCale(&dq);

    FOC_CurrentLoop(&drive.current, &dq, &voltage, id_ref, iq_ref);
    pwm.Ualpha = voltage.Alpha;
    pwm.Ubeta = voltage.Beta;
    return Motor_ApplyPwm(&pwm, input -> vbus, ++drive.tick);
}

static uint8_t Motor_UpdateSpeed(uint16_t count, float target_rpm)
{
    const int32_t delta = CountDelta(count, drive.previous);
    const float sample_hz = (float)FOC_SPEED_FREQ_HZ;
    const float step = FOC_SPEED_ACCEL_RPM_S / sample_hz;
    const float raw_rpm = (float)delta * (60.0f * sample_hz / ENCODER_COUNTS_PER_REV);
    drive.previous = count;
    drive.rpm = LowPass_Update(drive.rpm, raw_rpm, FOC_SPEED_FILTER_ALPHA);

    if (fabsf(raw_rpm) > MOTOR_SPEED_TRIP_RPM)
        return 0;
    drive.ref_rpm += limit_value(target_rpm - drive.ref_rpm, step, -step);
    
    if (fabsf(drive.ref_rpm) > MOTOR_STALL_REF_RPM && fabsf(drive.rpm) < MOTOR_STALL_MIN_RPM)
    {
        if (++drive.stalled >= FOC_MS_TO_TICKS(MOTOR_STALL_MS) / FOC_SPEED_DIVIDER)
            return 0;
    }
    else
        drive.stalled = 0U;
    drive.iq_ref = FOC_SpeedLoopUpdate(&drive.speed, drive.ref_rpm, drive.rpm);
    return 1;
}

static uint8_t Motor_UpdateIdleBias(const MOTOR_INPUT *input, const ADC_CURRENT_SAMPLE *sample)
{
    static uint16_t anchor;
    static uint32_t tick, sum_u, sum_w;
    const uint32_t wait = FOC_MS_TO_TICKS(MOTOR_BIAS_WAIT_MS);
    const uint32_t samples = MOTOR_BIAS_SAMPLES;

    if (tick == 0U)
        anchor = input->count;

    const int32_t move = CountDelta(input->count, anchor);
    if (input->filtered_i_peak > MOTOR_OC_IDLE_A || move < -FOC_ALIGN_STABLE_COUNTS || move > FOC_ALIGN_STABLE_COUNTS || Key_GetState(KEY1) || Key_GetState(KEY2) || Key_GetState(KEY3))
    {
        tick = sum_u = sum_w = 0;
        return 1;
    }
    if (tick < wait)
    {
        ++tick;
        return 1;
    }

    float u, w;
    if (!bias_ready)
    {
        sum_u += sample -> raw_u;
        sum_w += sample -> raw_w;
        if (++tick < wait + samples)
            return 1;
        u = ((float)sum_u / samples - offset_u) * amp_per_count;
        w = ((float)sum_w / samples - offset_w) * amp_per_count;
    }
    else
    {
        u = LowPass_Update(feedback_bias_u, input->iu, MOTOR_BIAS_ALPHA);
        w = LowPass_Update(feedback_bias_w, input->iw, MOTOR_BIAS_ALPHA);
    }

    if (fabsf(u) > MOTOR_BIAS_LIMIT_A || fabsf(w) > MOTOR_BIAS_LIMIT_A ||
        fabsf(u + w) > MOTOR_BIAS_LIMIT_A)
        return 0;

    feedback_bias_u = u;
    feedback_bias_w = w;
    if (!bias_ready)
    {
        bias_ready = 1;
        LED_Set(WHITE);
    }
    return 1;
}

static int8_t Motor_SelectDirection(const MOTOR_INPUT *input)
{
    static uint16_t anchor;
    static uint32_t released;
    static int8_t selected;
    static int8_t next = 1;

    const uint8_t start = Key_GetState(KEY1);
    const uint8_t select = Key_GetState(KEY2);
    const int32_t move = CountDelta(input -> count, anchor);

    if (Key_GetState(KEY3) || (start && select) || input -> filtered_i_peak > MOTOR_OC_IDLE_A || move < -FOC_ALIGN_STABLE_COUNTS || move > FOC_ALIGN_STABLE_COUNTS)
    {
        if (selected)
            LED_Set(WHITE);
        selected = 0;
        released = 0U;
        anchor = input -> count;
        return 0;
    }

    if (released < FOC_MS_TO_TICKS(MOTOR_KEY_RELEASE_MS))
    {
        if (!released)
            anchor = input -> count;

        released = (start || select) ? 0U : released + 1U;
        return 0;
    }
    if (select && Key_Check(KEY2, KEY_HOLD))
    {
        released = 0U;
        selected = next;
        next = -next;

        LED_Set(selected > 0 ? CYAN : PURPLE);
    }
    if (!selected || !start || !Key_Check(KEY1, KEY_HOLD) || input -> i_peak > MOTOR_OC_FILTERED_A)
        return 0;

    const int8_t direction = selected;
    selected = 0;
    released = 0U;

    return direction;  
}

static void Motor_RunSpeed(const MOTOR_INPUT *input)
{
    if (drive.tick == 0U)
    {
        const int8_t direction = Motor_SelectDirection(input);

        if (direction == 0)
            return;

        drive = (MOTOR_DRIVE){0};
        drive.direction = direction;
        drive.origin = drive.previous = input -> count;

        FOC_CurrentLoopInit(&drive.current, 0.0f, 0.0f);
        FOC_SpeedLoopInit(&drive.speed);
        LED_Set(BLUE);
    }
    else
    {
        // 以本轮指令方向为正，正反转共用同一组行程限制。
        const int32_t travel = drive.direction * CountDelta(input -> count, drive.origin);
        const uint32_t run_ticks = FOC_MS_TO_TICKS(MOTOR_SPEED_RUN_MS);
        const uint32_t stop_ticks = FOC_MS_TO_TICKS(MOTOR_SPEED_STOP_MS);

        if (travel < -(int32_t)MOTOR_REVERSE_LIMIT_COUNTS ||
            travel >= (int32_t)MOTOR_TRAVEL_LIMIT_COUNTS ||
            (drive.tick == run_ticks && travel < (int32_t)MOTOR_START_MIN_COUNTS))
        {
            Motor_EnterFault();
            return;
        }

        if (!Key_GetState(KEY1) || Key_GetState(KEY2) || Key_GetState(KEY3) ||
            drive.tick >= run_ticks + stop_ticks)
        {
            PWM_SetZeroVector();
            drive.tick = 0U;
            drive.iq_ref = 0.0f;
            LED_Set(WHITE);
            return;
        }
        if (drive.tick % FOC_SPEED_DIVIDER == 0U)
        {
            const float target = drive.tick < run_ticks
                               ? drive.direction * MOTOR_SPEED_DEFAULT_RPM : 0.0f;

            if (!Motor_UpdateSpeed(input -> count, target))
            {
                Motor_EnterFault();
                return;
            }
        }
    }
    if (!Motor_UpdateCurrent(input, 0.0f, drive.iq_ref))
        Motor_EnterFault();
}

void MotorApp_Init(void)
{
    PWM_SetZeroVector();

    // 本板 TIM5 时钟为 84 MHz，普通睡眠期间保持计数。
    RCC_APB1PeriphClockCmd(RCC_APB1Periph_TIM5, ENABLE);
    RCC_APB1PeriphClockLPModeCmd(RCC_APB1Periph_TIM5, ENABLE);
    TIM5->PSC = 0U;
    TIM5->ARR = 0xFFFFFFFFU;
    TIM5->EGR = TIM_EGR_UG;
    TIM5->CR1 = TIM_CR1_CEN;

    CalibrateCurrentOffset();
}

void MotorApp_Update(const ADC_CURRENT_SAMPLE *sample)
{
    static uint16_t anchor;
    static uint32_t stable_ticks;
    static uint32_t last_time;

    if (align.state == FOC_ALIGN_FAULT || align.state == FOC_ALIGN_STOPPED)
        return;

    // 相邻 ADC 回调的间隔，使用无符号差值处理 TIM5 回绕。
    const uint32_t now = TIM5->CNT;
    const uint32_t period = now - last_time;
    last_time = now;

    MOTOR_INPUT input;
    MotorData_Measure(&input, sample);

    const uint8_t active = align.state == FOC_ALIGN_RUNNING || drive.tick != 0U;
    const uint8_t enabled = (PWM_TIM->BDTR & TIM_BDTR_MOE) != 0U;
    const uint8_t bad_period = period < MOTOR_TIM5_MIN_TICKS || period > MOTOR_TIM5_MAX_TICKS;

    if (active != enabled || (active && bad_period) ||
        (align.state != FOC_ALIGN_IDLE && !input.drive_ok))
    {
        Motor_EnterFault();
        return;
    }

    if (align.state == FOC_ALIGN_DONE)
    {
        if (drive.tick == 0 && !Motor_UpdateIdleBias(&input, sample))
        {
            Motor_EnterFault();
            return;
        }
        if (!bias_ready)
            return;
        input.iu -= feedback_bias_u;
        input.iw -= feedback_bias_w;
        Motor_RunSpeed(&input);
        return;
    }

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
        const uint32_t stable_target = FOC_MS_TO_TICKS(600U);

        if (!input.drive_ok || Key_GetState(KEY1) || Key_GetState(KEY2) ||
            (move > FOC_ALIGN_STABLE_COUNTS && move < 65536U - FOC_ALIGN_STABLE_COUNTS))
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
            return;
        }
        LED_Set(BLUE);
    }

    SVPWM pwm;
    switch (FOC_Alignment(&align, &pwm, input.count))
    {
        case FOC_ALIGN_RUNNING:
            if (!Motor_ApplyPwm(&pwm, input.vbus, align.tick))
            {
                Motor_EnterFault();
            }
            return;
        case FOC_ALIGN_DONE:
            PWM_SetZeroVector();
            LED_Set(GREEN);
            return;
        case FOC_ALIGN_STOPPED:
            PWM_SetZeroVector();
            LED_Set(NONE);
            return;
        case FOC_ALIGN_FAULT:
        default:
            Motor_EnterFault();
            return;
    }
}
