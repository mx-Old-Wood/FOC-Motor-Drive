#include "MotorApp.h"

static FOC_ALIGN align;
static MOTOR_DRIVE drive;
static uint8_t bias_ready;
static uint8_t use_pot = 0;
static float pot_ratio;
static float offset_u, offset_w;
static float feedback_bias_u, feedback_bias_w;
static const float amp_per_count = BOARD_ADC_VREF_V / (BOARD_ADC_FULL_SCALE * BOARD_CURRENT_GAIN_VA);
static const float volt_per_count = BOARD_ADC_VREF_V * BOARD_VBUS_DIVIDER / BOARD_ADC_FULL_SCALE;

/**
  *  @brief		上电校准相电流零点
  *  @param		无
  *  @retval	无
  *  @memo		阻塞约276ms,仅初始化调用
  **/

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

/**
  *  @brief		进入故障保护状态
  *  @param		无
  *  @retval	无
  *  @memo		关闭PWM并置故障标志
  **/

static void Motor_EnterFault(void)
{
    PWM_SetZeroVector();
    drive.tick = 0U;
    drive.iq_ref = 0.0f;
    align.state = FOC_ALIGN_FAULT;
    LED_Set(RED);
}

/**
  *  @brief		采集电流电压并检测过流
  *  @param		input: 输出测量结构, sample: ADC原始采样
  *  @retval	无
  *  @memo		输出过流与驱动允许标志
  **/

static void MotorData_Measure(MOTOR_INPUT *input, const ADC_CURRENT_SAMPLE *sample)
{
    static uint8_t previous_over;
    static float filtered_peak;
    static float filtered_vbus;
    const float v1 = sample->vbus1 * volt_per_count;
    const float v2 = sample->vbus2 * volt_per_count;
    const uint8_t bus_ok = sample->vbus_ready && v1 >= BOARD_VBUS_PROTECT_MIN_V && v1 <= BOARD_VBUS_PROTECT_MAX_V && v2 >= BOARD_VBUS_PROTECT_MIN_V && v2 <= BOARD_VBUS_PROTECT_MAX_V;

    if (bus_ok)
    {
        const float vbus_raw = 0.5f * (v1 + v2);
        if (filtered_vbus == 0.0f)
            filtered_vbus = vbus_raw;
        else
            filtered_vbus = LowPass_Update(filtered_vbus, vbus_raw, 0.05f);
    }
    else
        filtered_vbus = 0.0f;

    input -> count = Encoder_GetCount();
    input -> vbus = filtered_vbus;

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

    input -> drive_ok = bus_ok && !input -> over;
}

/**
  *  @brief		计算并滤波电机转速
  *  @param		count: 当前编码器计数
  *  @retval	1=正常, 0=超速
  *  @memo		需按速度环周期调用
  **/

static uint8_t Motor_MeasureSpeed(uint16_t count)
{
    const int32_t delta = CountDelta(count, drive.previous);
    const float raw_rpm = (float)delta * (60.0f * FOC_SPEED_FREQ_HZ / ENCODER_COUNTS_PER_REV);
    drive.previous = count;

    if (fabsf(raw_rpm) > MOTOR_SPEED_TRIP_RPM)
        return 0;
    drive.rpm = LowPass_Update(drive.rpm, raw_rpm, FOC_SPEED_FILTER_ALPHA);
    return 1;
}

/**
  *  @brief		计算SVPWM并写入比较值
  *  @param		pwm: 电压矢量, vbus: 母线电压, tick: 运行拍数
  *  @retval	1=输出已使能, 0=失败
  *  @memo		首拍tick为1时使能MOE
  **/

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

/**
  *  @brief		执行电流环并更新PWM
  *  @param		input: 测量输入, id_ref: d轴给定, iq_ref: q轴给定
  *  @retval	1=正常, 0=失败
  *  @memo		每次调用递增运行拍计数
  **/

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

/**
  *  @brief		更新速度环与斜坡给定
  *  @param		target_rpm: 目标转速, measured_rpm: 实测转速
  *  @retval	1=正常, 0=堵转
  *  @memo		含斜坡限速与堵转检测
  **/

static uint8_t Motor_UpdateSpeed(float target_rpm, float measured_rpm)
{
    const float step = FOC_SPEED_ACCEL_RPM_S / (float)FOC_SPEED_FREQ_HZ;
    drive.ref_rpm += limit_value(target_rpm - drive.ref_rpm, step, -step);
    
    if (fabsf(drive.ref_rpm) > MOTOR_STALL_REF_RPM && fabsf(measured_rpm) < MOTOR_STALL_MIN_RPM)
    {
        if (++drive.stalled >= FOC_MS_TO_TICKS(MOTOR_STALL_MS) / FOC_SPEED_DIVIDER)
            return 0;
    }
    else
        drive.stalled = 0U;
    drive.iq_ref = FOC_SpeedLoopUpdate(&drive.speed, drive.ref_rpm, measured_rpm);
    return 1;
}

/**
  *  @brief		更新位置环并生成速度给定
  *  @param		target_deg: 目标角度, count: 编码器计数
  *  @retval	1=正常, 0=超出行程
  *  @memo		行程超限时返回0
  **/

static uint8_t Motor_UpdatePosition(float target_deg, uint16_t count)
{
    const int32_t travel = CountDelta(count, drive.origin);  
    const int32_t limit = (int32_t)MOTOR_TRAVEL_LIMIT_COUNTS;
    const float deg_per_count = 360.0f / (float)ENCODER_COUNTS_PER_REV;
    const float measured_deg = travel * deg_per_count;
    if (travel <= -limit || travel >= limit)
        return 0;
    drive.target_rpm = FOC_PositionLoopUpdate(&drive.position, target_deg, measured_deg);
    return 1;
}

/**
  *  @brief		待机时估算并更新电流零偏
  *  @param		input: 输入测量, sample: ADC原始采样
  *  @retval	1=正常, 0=零偏超限
  *  @memo		需转子静止且无按键干扰
  **/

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

/**
  *  @brief		用LED显示当前运行状态
  *  @param		无
  *  @retval	无
  *  @memo		方向为0时显示白色
  **/

static void Motor_ShowMode(void)
{
    if (drive.direction == 0)
    {
        LED_Set(WHITE);
        return;
    }
    switch (drive.mode)
    {
        case MOTOR_MODE_CURRENT:
            LED_Set(CYAN);
            break;
        case MOTOR_MODE_SPEED:
            LED_Set(GREEN);
            break;
        case MOTOR_MODE_POSITION:
            LED_Set(PURPLE);
            break;
        default:
            LED_Set(WHITE);
            break;
    }
}

/**
  *  @brief		读取并滤波电位器给定
  *  @param		alpha: 低通滤波系数
  *  @retval	1=成功, 0=ADC值无效
  *  @memo		ratio为0时清除残余滤波值
  **/

static uint8_t Motor_ReadPot(float alpha)
{
    const int16_t raw = AD_GetValue(POT);
    if (raw < 0 || raw >= (int32_t)BOARD_ADC_FULL_SCALE)
        return 0;
    const float ratio = raw <= MOTOR_POT_ZERO_RAW ? 0.0f : (float)(raw - MOTOR_POT_ZERO_RAW) / (BOARD_ADC_FULL_SCALE - 1.0f - MOTOR_POT_ZERO_RAW);
    pot_ratio = LowPass_Update(pot_ratio, ratio, alpha);
    if (ratio == 0.0f && pot_ratio < 0.002f)
        pot_ratio = 0.0f;
    return 1;
}

/**
  *  @brief		处理按键并判断是否启动
  *  @param		input: 当前输入测量
  *  @retval	1=请求启动, 0=无请求
  *  @memo		要求转子静止且无过流
  **/

static uint8_t Motor_KeyTask(const MOTOR_INPUT *input)
{
    static uint16_t anchor;
    static uint32_t stable_ticks;
    static uint8_t anchor_valid;
    const uint8_t key1 = Key_Check(KEY1, KEY_DOWN);
    const uint8_t key2 = Key_TakeEvent(KEY2) & (KEY_SINGLE | KEY_DOUBLE | KEY_LONG);
    const uint32_t stable_target = FOC_MS_TO_TICKS(MOTOR_START_STABLE_MS);

    if (!anchor_valid)
    {
        anchor = input -> count;
        stable_ticks = 0U;
        anchor_valid = 1U;
    }
    const int32_t move = CountDelta(input -> count, anchor);
    const uint8_t steady = (move >= -FOC_ALIGN_STABLE_COUNTS && move <=  FOC_ALIGN_STABLE_COUNTS);
    const uint8_t high = input -> filtered_i_peak > MOTOR_OC_IDLE_A;

    if (!steady || high || (stable_ticks < stable_target && Key_GetState(KEY2)))
    {
        if (stable_ticks == stable_target)
            LED_Set(YELLOW);
        anchor = input -> count;
        stable_ticks = 0U;
        Key_Clear();
        return 0;
    }
    if (stable_ticks < stable_target)
    {
        if (++stable_ticks == stable_target)
            Motor_ShowMode();
        return 0;
    }
    switch (key2)
    {
        case KEY_SINGLE:
            drive.mode++;
            if (drive.mode > MOTOR_MODE_POSITION)
                drive.mode = MOTOR_MODE_CURRENT;
            break;
        case KEY_DOUBLE:
            if (drive.direction == 0)
            {
                drive.direction = 1;
                break;
            }
            drive.direction = -drive.direction;
            break;
        case KEY_LONG:
            use_pot ^= 1;
            LED_Set(use_pot ? YELLOW : WHITE);
            return 0;
        default:
            break;
    }
    if (key2 || Key_Check(KEY2, KEY_UP))
        Motor_ShowMode();
    if (!key1 || key2 || Key_GetState(KEY2))
         return 0U;
    if (drive.direction == 0 || input->drive_ok == 0U || drive.mode < MOTOR_MODE_CURRENT || drive.mode > MOTOR_MODE_POSITION)
        return 0U;

    stable_ticks = 0U;
    anchor_valid = 0U;
    return 1U;
}

/**
  *  @brief		按当前模式和方向启动电机
  *  @param		input: 当前输入测量
  *  @retval	无
  *  @memo		会清零并重建drive状态
  **/

static void Motor_Start(const MOTOR_INPUT *input)
{
    const int8_t direction = drive.direction;
    const MOTOR_MODE mode = drive.mode;

    drive = (MOTOR_DRIVE){0};
    drive.direction = direction;
    drive.mode = mode;
    drive.origin = drive.previous = input->count;

    if (use_pot && !Motor_ReadPot(1.0f))
    {
        Motor_EnterFault();
        return;
    }
    FOC_CurrentLoopInit(&drive.current, 0.0f, 0.0f);
    FOC_SpeedLoopInit(&drive.speed);
    FOC_PositionLoopInit(&drive.position);
    if (!Motor_UpdateCurrent(input, 0.0f, 0.0f))
    {
        Motor_EnterFault();
        return;
    }
    LED_Set(BLUE);
}

/**
  *  @brief		停止电机并清除运行状态
  *  @param		无
  *  @retval	无
  *  @memo		关闭PWM输出
  **/

static void Motor_Stop(void)
{
    PWM_SetZeroVector();
    drive.tick = 0U;
    drive.iq_ref = 0.0f;
    LED_Set(WHITE);
}


/**
  *  @brief		按当前模式执行三环控制
  *  @param		input: 当前输入测量
  *  @retval	无
  *  @memo		故障时进入保护状态
  **/

static void Motor_RunMode(const MOTOR_INPUT *input)
{
    const uint8_t speed_due = (drive.tick % FOC_SPEED_DIVIDER == 0);
    const uint8_t position_due = (drive.tick % FOC_POSITION_DIVIDER == 0);

    if (use_pot && position_due && !Motor_ReadPot(MOTOR_POT_ALPHA))
    {
        Motor_EnterFault();
        return;
    }
    if (speed_due && !Motor_MeasureSpeed(input -> count))
    {
        Motor_EnterFault();
        return;
    }
    switch (drive.mode)
    {
        case MOTOR_MODE_CURRENT:
            drive.iq_ref = drive.direction * MOTOR_POT_MAX_CUR *  (use_pot ? pot_ratio : 1.0f);
            break;
        case MOTOR_MODE_SPEED:
            if (speed_due)
            {
                const float rpm = use_pot ? pot_ratio * MOTOR_POT_MAX_RPM : MOTOR_SPEED_DEFAULT_RPM;
                drive.target_rpm = drive.direction * rpm;
            }
            break;
        case MOTOR_MODE_POSITION:
            if (position_due)
            {
                const float scale = use_pot ? pot_ratio : 1.0f;
                const float target_deg = drive.direction * scale * MOTOR_POT_MAX_POS;
                if (!Motor_UpdatePosition(target_deg, input->count))
                {
                    Motor_EnterFault();
                    return;
                }
            }
            break;
        default: 
            Motor_Stop();
            return;
    }
    if (drive.mode != MOTOR_MODE_CURRENT && speed_due)      
    {                                                       
        if (!Motor_UpdateSpeed(drive.target_rpm, drive.rpm))
        {
            Motor_EnterFault();
            return;
        }
    }
    if (!Motor_UpdateCurrent(input, 0.0f, drive.iq_ref))
        Motor_EnterFault();
}

/**
  *  @brief		获取VOFA调试数据快照
  *  @param		out: 输出数据结构指针
  *  @retval	无
  *  @memo		关中断保证数据一致
  **/

void MotorAPP_Get_VOFA_Data(MOTOR_VOFA_DATA *out)
{
    if (out == NULL)
        return;

    const uint32_t primask = __get_PRIMASK();
    __disable_irq();
    out -> mode = (uint8_t)drive.mode;
    out -> fault = (align.state == FOC_ALIGN_FAULT) ? 1U : 0U;
    out -> rpm = drive.rpm;
    out -> ref_rpm = drive.ref_rpm;
    out -> iq_ref = drive.iq_ref;
    out -> id = drive.current.id_pi.actual;
    out -> iq = drive.current.iq_pi.actual;
    out -> vq = drive.current.iq_pi.out;
    __set_PRIMASK(primask);
}

/**
  *  @brief		初始化电机应用与TIM5时基
  *  @param		无
  *  @retval	无
  *  @memo		会阻塞校准电流零点
  **/

void MotorApp_Init(void)
{
    PWM_SetZeroVector();

    // 本板 TIM5 时钟为 84 MHz，普通睡眠期间保持计数。
    RCC_APB1PeriphClockCmd(RCC_APB1Periph_TIM5, ENABLE);
    RCC_APB1PeriphClockLPModeCmd(RCC_APB1Periph_TIM5, ENABLE);
    TIM5 -> PSC = 0U;
    TIM5 -> ARR = 0xFFFFFFFFU;
    TIM5 -> EGR = TIM_EGR_UG;
    TIM5 -> CR1 = TIM_CR1_CEN;

    drive.mode = MOTOR_MODE_CURRENT;
    CalibrateCurrentOffset();
}

/**
  *  @brief		ADC采样完成回调与FOC主流程
  *  @param		sample: ADC注入采样结果
  *  @retval	无
  *  @memo		在ADC中断中调用
  **/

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
    const uint8_t enabled = (PWM_TIM -> BDTR & TIM_BDTR_MOE) != 0U;
    const uint8_t bad_period = period < MOTOR_TIM5_MIN_TICKS || period > MOTOR_TIM5_MAX_TICKS;

    if (active != enabled || (active && bad_period) || (align.state != FOC_ALIGN_IDLE && !input.drive_ok))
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
        if (drive.tick == 0U)
        {
            if (Motor_KeyTask(&input))
                Motor_Start(&input);
            return;
        }
        if (Key_Check(KEY1, KEY_DOWN))
        {
            Motor_Stop();
            return;
        }
        Motor_RunMode(&input);
        return;
    }

    if (align.state == FOC_ALIGN_IDLE)
    {
        const uint16_t move = (uint16_t)(input.count - anchor);
        const uint32_t stable_target = FOC_MS_TO_TICKS(600U);

        if (!input.drive_ok || Key_GetState(KEY1) || Key_GetState(KEY2) || (move > FOC_ALIGN_STABLE_COUNTS && move < 65536U - FOC_ALIGN_STABLE_COUNTS))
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
            LED_Set(YELLOW);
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
