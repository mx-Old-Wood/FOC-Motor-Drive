#include "FocControl.h"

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
