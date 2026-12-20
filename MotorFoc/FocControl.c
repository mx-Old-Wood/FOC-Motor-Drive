#include "FocControl.h"

/**
  *  @brief		单轴电流PI计算与限幅
  *  @param		pi: PI结构指针, reference: 电流给定, measured: 电流反馈, voltage_limit: 电压限幅
  *  @retval	限幅后的电压输出
  *  @memo		饱和时回退积分累加
  **/

static float FOC_CurrentPi(PID_Pos *pi, float reference, float measured, float voltage_limit)
{
    const float previous_sum = pi -> increment;
    pi -> set = reference;
    pi -> actual = measured;
    PID_Position(pi);

    const float output = limit_value(pi -> out, voltage_limit, -voltage_limit);
    if ((pi -> out - output) * pi->err > 0.0f)
        pi -> increment = previous_sum;

    return output;
}

/**
  *  @brief		计算16位编码器计数差值
  *  @param		count: 当前计数, reference: 参考计数
  *  @retval	有符号差值
  *  @memo		自动处理16位计数器回绕
  **/

int32_t CountDelta(uint16_t count, uint16_t reference)
{
    const uint16_t delta = (uint16_t)(count - reference);
    return delta < 32768 ? (int32_t)delta : (int32_t)delta - 65536;
}

/**
  *  @brief		计算电机电角度
  *  @param		count: 编码器计数, midpoint_count: 零位中点计数
  *  @retval	电角度(rad)
  *  @memo		输出范围为0~2π
  **/

float FOC_ElectricalAngle(uint16_t count, uint16_t midpoint_count)
{
    const int32_t cpr = (int32_t)ENCODER_COUNTS_PER_REV;
    const int32_t delta = CountDelta(count, midpoint_count);
    int32_t phase = (delta * (int32_t)MOTOR_POLE_PAIRS) % cpr;

    if (phase < 0)
        phase += cpr;
    
    return (float)phase * (FOC_TWO_PI / (float)cpr);
}

/**
  *  @brief		初始化电流环PI参数
  *  @param		loop: 电流环指针, vd_initial: d轴初始电压, vq_initial: q轴初始电压
  *  @retval	无
  *  @memo		用于启动时预置PI积分
  **/

void FOC_CurrentLoopInit(FOC_CURRENT_LOOP *loop, float vd_initial, float vq_initial)
{
    *loop = (FOC_CURRENT_LOOP){0};

    loop -> id_pi.p = FOC_CURRENT_KP;
    loop -> id_pi.i = FOC_CURRENT_KI;
    loop -> vd_limit = FOC_CURRENT_VD_LIMIT_V;
    loop -> id_pi.point_limits = loop -> vd_limit / loop -> id_pi.i;
    loop -> id_pi.increment = vd_initial / loop->id_pi.i;

    loop -> iq_pi.p = FOC_CURRENT_KP;
    loop -> iq_pi.i = FOC_CURRENT_KI;
    loop -> vq_limit = FOC_CURRENT_VQ_LIMIT_V;
    loop -> iq_pi.point_limits = loop -> vq_limit / loop -> iq_pi.i;
    loop -> iq_pi.increment = vq_initial / loop->iq_pi.i;
}

/**
  *  @brief		初始化速度环PI参数
  *  @param		loop: 速度环指针
  *  @retval	无
  *  @memo		使用MotorConfig速度环参数
  **/

void FOC_SpeedLoopInit(FOC_SPEED_LOOP *loop)
{
    *loop = (FOC_SPEED_LOOP){0};

    loop -> pi.p = FOC_SPEED_KP;
    loop -> pi.i = FOC_SPEED_KI;
    loop -> iq_limit = FOC_SPEED_IQ_LIMIT_A;
    loop -> pi.point_limits = loop -> iq_limit / loop -> pi.i;
}

/**
  *  @brief		初始化位置环PID参数
  *  @param		loop: 位置环指针
  *  @retval	无
  *  @memo		使用MotorConfig位置环参数
  **/

void FOC_PositionLoopInit(FOC_POSITION_LOOP *loop)
{
    *loop = (FOC_POSITION_LOOP){0};

    loop -> pid.p = FOC_POSITION_KP;
    loop -> pid.i = FOC_POSITION_KI;
    loop -> pid.d = FOC_POSITION_KD;
    loop -> speed_limit = FOC_POSITION_SPEED_LIMIT;
}

/**
  *  @brief		执行dq轴电流环与反变换
  *  @param		loop: 电流环指针, dq: 电流与角度, voltage: 输出电压, id_ref: d轴给定, iq_ref: q轴给定
  *  @retval	无
  *  @memo		输出供SVPWM使用
  **/

void FOC_CurrentLoop(FOC_CURRENT_LOOP *loop, const Park *dq, IPark *voltage, float id_ref, float iq_ref)
{
    voltage -> Theta = dq -> Theta;
    voltage -> Ds = FOC_CurrentPi(&loop -> id_pi, id_ref, dq -> Ds, loop -> vd_limit);
    voltage -> Qs = FOC_CurrentPi(&loop -> iq_pi, iq_ref, dq -> Qs, loop -> vq_limit);
    IParkCale(voltage);
}

/**
  *  @brief		更新速度环并输出iq给定
  *  @param		loop: 速度环指针, ref_rpm: 给定转速, measured_rpm: 实测转速
  *  @retval	限幅后的iq给定(A)
  *  @memo		饱和时回退积分累加
  **/

float FOC_SpeedLoopUpdate(FOC_SPEED_LOOP *loop, float ref_rpm, float measured_rpm)
{
    PID_Pos *pi = &loop -> pi;
    const float previous_sum = pi->increment;

    pi -> set = ref_rpm;
    pi -> actual = measured_rpm;
    PID_Position(pi);

    const float iq_ref = limit_value(pi->out, loop->iq_limit, -loop->iq_limit);
    if ((pi -> out - iq_ref) * pi -> err > 0.0f)
        pi -> increment = previous_sum;

    return iq_ref;
}

/**
  *  @brief		更新位置环并输出转速给定
  *  @param		loop: 位置环指针, ref_deg: 给定角度, measured_deg: 实测角度
  *  @retval	限幅后的转速给定(rpm)
  *  @memo		无
  **/

float FOC_PositionLoopUpdate(FOC_POSITION_LOOP *loop, float ref_deg, float measured_deg)
{
    PID_Pos *pid = &loop -> pid;

    pid->set = ref_deg;
    pid->actual = measured_deg;
    PID_Position(pid);

    return limit_value(pid -> out, loop -> speed_limit, -loop -> speed_limit);
}

/**
  *  @brief		生成标定过渡圆弧电压矢量
  *  @param		pwm: PWM结构指针, beta_sign: beta轴方向, progress: 过渡进度0~1
  *  @retval	无
  *  @memo		内部使用
  **/

static void AlignArc(SVPWM *pwm, float beta_sign, float progress)
{
    const float alpha = FOC_ALIGN_ALPHA_VOLTAGE;
    const float beta = FOC_ALIGN_BETA_VOLTAGE;

    if (progress <= 0.0f)
    {
        pwm -> Ualpha = 0.0f;
        pwm -> Ubeta = beta_sign * beta;
        return;
    }
    if (progress >= 1.0f)
    {
        pwm -> Ualpha = alpha;
        pwm -> Ubeta = 0.0f;
        return;
    }
    IPark voltage = {0};
    voltage.Theta = FOC_HALF_PI * (1.0f - progress);
    voltage.Ds = beta + (alpha - beta) * progress;
    IParkCale(&voltage);

    pwm -> Ualpha = voltage.Alpha;
    pwm -> Ubeta = beta_sign * voltage.Beta;
}

/**
  *  @brief		启动零位标定流程
  *  @param		align: 标定状态指针, direction: 起始方向(+1/-1)
  *  @retval	1=启动成功, 0=无效
  *  @memo		运行中不可重复启动
  **/

uint8_t FOC_AlignmentInit(FOC_ALIGN *align, int8_t direction)
{
    if ((align -> state == FOC_ALIGN_RUNNING) || (direction != 1 && direction != -1))
        return 0;
    *align = (FOC_ALIGN){.state = FOC_ALIGN_RUNNING, .direction = direction};
    return 1;
}

/**
  *  @brief		推进零位标定状态机
  *  @param		align: 标定状态指针, pwm: 输出电压矢量, count: 编码器计数
  *  @retval	当前标定状态
  *  @memo		每拍调用一次,失败置FAULT
  **/

FOC_ALIGN_STATE FOC_Alignment(FOC_ALIGN *align, SVPWM *pwm, uint16_t count)
{
    *pwm = (SVPWM){0};

    if (align -> state != FOC_ALIGN_RUNNING)
        return align -> state;
    
    const uint32_t tick = align -> tick;
    if (tick == 0)
        align -> start_count = count;
    
    const int32_t travel = CountDelta(count, align -> start_count);
    if (travel < -FOC_ALIGN_TRAVEL_LIMIT_COUNTS || travel > FOC_ALIGN_TRAVEL_LIMIT_COUNTS)
    {
        align -> state = FOC_ALIGN_FAULT;
        return align -> state;
    }
    
    if (tick >= FOC_ALIGN_STABLE_START_TICK)
    {
        if (tick == FOC_ALIGN_STABLE_START_TICK)
            align -> stable_count = count;

        const int32_t drift = CountDelta(count, align -> stable_count);
        if (drift < -FOC_ALIGN_STABLE_COUNTS || drift > FOC_ALIGN_STABLE_COUNTS)
        {
            align -> state = FOC_ALIGN_FAULT;
            return align -> state;
        }
    }

    if (tick >= FOC_ALIGN_END_TICK)
    {
        align -> zero_count = count;
        const int32_t sign = -align -> direction;
        const int32_t delta = CountDelta(align -> beta2_count, align -> beta1_count);
        const int32_t span = sign * delta;
        const int32_t first = sign * CountDelta(align -> alpha_count, align -> beta1_count);
        const int32_t last = sign * CountDelta(align -> zero_count, align -> beta1_count);
        const int32_t repeat = CountDelta(align -> zero_count, align -> alpha_count);
        const float expected = (float)ENCODER_COUNTS_PER_REV / (2 * MOTOR_POLE_PAIRS);
        const float tolerance = expected * FOC_ALIGN_BETA_TOL_PERCENT / 100.0f;

        if ((float)span < expected - tolerance || (float)span > expected + tolerance || first <= 0 || first >= span || last < FOC_ALIGN_MIN_RESPONSE_COUNTS || last >= span || repeat < -FOC_ALIGN_REPEAT_COUNTS || repeat > FOC_ALIGN_REPEAT_COUNTS)
        {
            align -> state = FOC_ALIGN_FAULT;
            return align -> state;
        }

        align -> midpoint_count = (uint16_t)((int32_t)align -> beta1_count + delta / 2);
        align -> state = FOC_ALIGN_DONE;
        return align -> state;
    }

    const uint32_t stage = tick / FOC_ALIGN_STAGE_TICKS;
    const uint32_t t = tick % FOC_ALIGN_STAGE_TICKS;
    const float dir = (float)align -> direction;
    const float ramp = t < FOC_ALIGN_RAMP_TICKS ? (float)t / (float)FOC_ALIGN_RAMP_TICKS : 1.0f;

    switch (stage)
    {
    case 0:
        pwm -> Ubeta = dir * FOC_ALIGN_BETA_VOLTAGE * ramp;
        break;
    case 1:
        if (t == 0)
            align -> beta1_count = count;
        AlignArc(pwm, dir, ramp);
        break;
    case 2:
        if (t == 0)
            align -> alpha_count = count;
        AlignArc(pwm, -dir, 1.0f - ramp);
        break;
    case 3:
        if (t == 0)
            align -> beta2_count = count;
        AlignArc(pwm, -dir, ramp);
        break;

    default:
        break;
    }

    align -> tick++;
    return align -> state;
}
