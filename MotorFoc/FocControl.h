#ifndef __FOCCONTROL_H__
#define __FOCCONTROL_H__

#include "FocMath.h"
#include "PID.h"

typedef struct
{
    PID_Pos id_pi;          // d轴电流环PI控制器(id→vd)
    PID_Pos iq_pi;          // q轴电流环PI控制器(iq→vq)
    float vd_limit;         // d轴电压输出限幅(V)
    float vq_limit;         // q轴电压输出限幅(V)
} FOC_CURRENT_LOOP;

void FOC_CurrentLoopInit(FOC_CURRENT_LOOP *loop, float vd_initial, float vq_initial);
void FOC_SpeedLoopInit(PID_Pos *pi);
void FOC_CurrentLoop(FOC_CURRENT_LOOP *loop, const Park *dq, float id_ref, float iq_ref, IPark *voltage);
float FOC_SpeedLoopUpdate(PID_Pos *pi, float ref_rpm, float measured_rpm, float iq_min, float iq_max);

#endif
