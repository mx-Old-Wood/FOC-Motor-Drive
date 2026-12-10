#include "MotorConfig.h"
#include "FocControl.h"

static int32_t CountDelta(uint16_t count, uint16_t reference)
{
    const uint16_t delta = (uint16_t)(count - reference);
    return delta < 32768 ? (int32_t)delta : (int32_t)delta - 65536;
}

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

void FOC_CurrentLoopInit(FOC_CURRENT_LOOP *loop, float vd_initial, float vq_initial)
{
    *loop = (FOC_CURRENT_LOOP){0};

    loop -> id_pi.p = 0.08f;
    loop -> id_pi.i = 0.019f;
    loop -> vd_limit = 0.45f;
    loop -> id_pi.point_limits = loop -> vd_limit / loop -> id_pi.i;
    loop -> id_pi.increment = vd_initial / loop->id_pi.i;

    loop -> iq_pi.p = 0.08f;
    loop -> iq_pi.i = 0.019f;
    loop -> vq_limit = 0.15f;
    loop -> iq_pi.point_limits = loop -> vq_limit / loop -> iq_pi.i;
    loop -> iq_pi.increment = vq_initial / loop->iq_pi.i;
}

void FOC_SpeedLoopInit(PID_Pos *pi)
{
    const float integral_iq_limit = 0.60f;  // 积分项限幅，单位 A
    *pi = (PID_Pos){0};

    pi -> p = 0.002f;
    pi -> i = 0.00025f;
    pi -> point_limits = integral_iq_limit / pi -> i;
}

void FOC_PositionLoopInit(PID_Pos *pid)
{
    *pid = (PID_Pos){0};

    pid -> p = 2.0f;
    pid -> i = 0.0f;
    pid -> d = 0.0f;
}

void FOC_CurrentLoop(FOC_CURRENT_LOOP *loop, const Park *dq, float id_ref, float iq_ref, IPark *voltage)
{
    voltage -> Theta = dq -> Theta;
    voltage -> Ds = FOC_CurrentPi(&loop -> id_pi, id_ref, dq -> Ds, loop -> vd_limit);
    voltage -> Qs = FOC_CurrentPi(&loop -> iq_pi, iq_ref, dq -> Qs, loop -> vq_limit);
    IParkCale(voltage);
}

float FOC_SpeedLoopUpdate(PID_Pos *pi, float ref_rpm, float measured_rpm, float iq_min, float iq_max)
{
    const float previous_sum = pi->increment;

    pi -> set = ref_rpm;
    pi -> actual = measured_rpm;
    PID_Position(pi);

    const float iq_ref = limit_value(pi->out, iq_max, iq_min);
    if ((pi -> out - iq_ref) * pi -> err > 0.0f)
        pi -> increment = previous_sum;

    return iq_ref;
}

float FOC_PositionLoopUpdate(PID_Pos *pid, float speed_limit_rpm)
{
    PID_Position(pid);

    return limit_value(pid -> out, speed_limit_rpm, -speed_limit_rpm);
}

uint8_t FOC_AlignmentInit(FOC_ALIGN *align)
{
    if ((align -> state == FOC_ALIGN_RUNNING) || (align -> state == FOC_ALIGN_ZERO_HOLD))
        return 0;
    *align = (FOC_ALIGN){ .state = FOC_ALIGN_RUNNING };
    return 1;
}

FOC_ALIGN_STATE FOC_Alignment(FOC_ALIGN *align, SVPWM *pwm, uint16_t count)
{
    *pwm = (SVPWM){0};

    if (align -> state != FOC_ALIGN_RUNNING && align -> state != FOC_ALIGN_ZERO_HOLD)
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
    
    if(tick == FOC_ALIGN_ALPHA_START_TICK)
        align -> beta_count = count;

    if (tick >= FOC_ALIGN_STABLE_START_TICK)
    {
        if (tick == FOC_ALIGN_STABLE_START_TICK)
            align -> stable_count = count;

        const uint16_t reference = align->state == FOC_ALIGN_ZERO_HOLD ? align->zero_count : align->stable_count;
        const int32_t drift = CountDelta(count, reference);
        if (drift < -FOC_ALIGN_STABLE_COUNTS || drift > FOC_ALIGN_STABLE_COUNTS)
        {
            align -> state = FOC_ALIGN_FAULT;
            return align -> state;
        }
    }

    if (tick == FOC_ALIGN_END_TICK)
    {
        const int32_t response = CountDelta(count, align -> beta_count);
        if (response > -FOC_ALIGN_MIN_RESPONSE_COUNTS && response < FOC_ALIGN_MIN_RESPONSE_COUNTS)
        {
            align->state = FOC_ALIGN_FAULT;
            return align->state;
        }
        align->zero_count = count;
        align->state = FOC_ALIGN_ZERO_HOLD;
    }

    if (tick >= FOC_ALIGN_STOP_TICK)
    {
        align->state = FOC_ALIGN_DONE;
        return align->state;
    }

    if (tick < FOC_ALIGN_ALPHA_START_TICK)
    {
        const float ramp = tick < FOC_ALIGN_RAMP_TICKS ? (float)tick / FOC_ALIGN_RAMP_TICKS : 1.0f;
        pwm -> Ubeta = -FOC_ALIGN_BETA_VOLTAGE * ramp;
    }
    else if (tick < FOC_ALIGN_ALPHA_HOLD_TICK)
    {
        const float ramp = (float)(tick - FOC_ALIGN_ALPHA_START_TICK) / (float)FOC_ALIGN_RAMP_TICKS;
        IPark voltage = {0};
        voltage.Theta = -1.570796327f * (1.0f + ramp);
        voltage.Ds = FOC_ALIGN_BETA_VOLTAGE + (FOC_ALIGN_ALPHA_VOLTAGE - FOC_ALIGN_BETA_VOLTAGE) * ramp;
        IParkCale(&voltage);
        pwm -> Ualpha = voltage.Alpha;
        pwm -> Ubeta = voltage.Beta;
    }
    else
        pwm -> Ualpha = -FOC_ALIGN_ALPHA_VOLTAGE;
    
    align -> tick++;
    return align -> state;
}
