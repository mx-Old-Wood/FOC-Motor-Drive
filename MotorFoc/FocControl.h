#ifndef __FOCCONTROL_H__
#define __FOCCONTROL_H__

#include "MotorConfig.h"
#include "Filtering.h"
#include "FocMath.h"
#include "PID.h"

#define FOC_MS_TO_TICKS(ms)         ((FOC_CURRENT_FREQ_HZ * (ms)) / 1000U)
#define FOC_ALIGN_RAMP_TICKS        FOC_MS_TO_TICKS(FOC_ALIGN_RAMP_MS)
#define FOC_ALIGN_HOLD_TICKS        FOC_MS_TO_TICKS(FOC_ALIGN_HOLD_MS)
#define FOC_ALIGN_STABLE_TICKS      FOC_MS_TO_TICKS(FOC_ALIGN_STABLE_MS)
#define FOC_ALIGN_STAGE_TICKS       (FOC_ALIGN_RAMP_TICKS + FOC_ALIGN_HOLD_TICKS)
#define FOC_ALIGN_STAGE_COUNT       (4U)

#define FOC_ALIGN_END_TICK          (FOC_ALIGN_STAGE_COUNT * FOC_ALIGN_STAGE_TICKS)
#define FOC_ALIGN_STABLE_START_TICK (FOC_ALIGN_END_TICK - FOC_ALIGN_STABLE_TICKS)

typedef struct
{
    PID_Pos id_pi;                  // d轴电流环PI控制器(id→vd)
    PID_Pos iq_pi;                  // q轴电流环PI控制器(iq→vq)
    float vd_limit;                 // d轴电压输出限幅(V)
    float vq_limit;                 // q轴电压输出限幅(V)
} FOC_CURRENT_LOOP;

typedef struct
{
    PID_Pos pi;                     // 速度环PI控制器(转速→iq)
    float iq_limit;                 // 输出(iq)限幅(A)
} FOC_SPEED_LOOP;

typedef struct
{
    PID_Pos pid;                    // 位置环PID控制器(角度→转速)
    float speed_limit;              // 输出(转速)限幅(rpm)
} FOC_POSITION_LOOP;

typedef enum
{
    FOC_ALIGN_IDLE = 0,             // 未启动
    FOC_ALIGN_RUNNING,              // 标定进行中
    FOC_ALIGN_DONE,                 // 标定完成
    FOC_ALIGN_FAULT,                // 标定失败
    FOC_ALIGN_STOPPED               // 手动停止(保留,当前未使用)
} FOC_ALIGN_STATE;

typedef struct
{
    FOC_ALIGN_STATE state;          // 零位标定流程状态
    uint32_t tick;                  // 标定拍数计数器
    int8_t direction;               // +1从+β开始，-1从-β开始

    uint16_t start_count;           // 标定开始时编码器计数
    uint16_t stable_count;          // 静止检查基准位置

    uint16_t beta1_count;           // 第一侧β轴吸附时编码器计数
    uint16_t alpha_count;           // 第一次α轴吸附时编码器计数
    uint16_t beta2_count;           // 第二侧β轴吸附时编码器计数
    uint16_t zero_count;            // 零位标定完成时编码器计数

    uint16_t midpoint_count;        // 两侧β中点，DONE后有效
} FOC_ALIGN;

int32_t CountDelta(uint16_t count, uint16_t reference);
float FOC_ElectricalAngle(uint16_t count, uint16_t midpoint_count);
void FOC_CurrentLoopInit(FOC_CURRENT_LOOP *loop, float vd_initial, float vq_initial);
void FOC_SpeedLoopInit(FOC_SPEED_LOOP *loop);
void FOC_PositionLoopInit(FOC_POSITION_LOOP *loop);
void FOC_CurrentLoop(FOC_CURRENT_LOOP *loop, const Park *dq, IPark *voltage, float id_ref, float iq_ref);
float FOC_SpeedLoopUpdate(FOC_SPEED_LOOP *loop, float ref_rpm, float measured_rpm);
float FOC_PositionLoopUpdate(FOC_POSITION_LOOP *loop, float ref_deg, float measured_deg);
uint8_t FOC_AlignmentInit(FOC_ALIGN *align, int8_t direction);
FOC_ALIGN_STATE FOC_Alignment(FOC_ALIGN *align, SVPWM *pwm, uint16_t count);

#endif
