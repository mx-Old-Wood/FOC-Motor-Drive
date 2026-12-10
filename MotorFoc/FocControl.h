#ifndef __FOCCONTROL_H__
#define __FOCCONTROL_H__

#include "FocMath.h"
#include "PID.h"

#define FOC_ALIGN_ALPHA_VOLTAGE         (0.20f)         // -α 保持电压 (V)
#define FOC_ALIGN_BETA_VOLTAGE          (0.18f)         // -β 对齐电压 (V)

#define FOC_ALIGN_RAMP_TICKS            (2000U)         // 软启动斜坡时长 (拍, 200ms)
#define FOC_ALIGN_HOLD_TICKS            (10000U)        // 各段保持时长 (拍, 1s)
#define FOC_ALIGN_ZERO_HOLD_TICKS       (10000U)        // 零位保持验证时长 (拍, 1s)
#define FOC_ALIGN_STABLE_WINDOW_TICKS   (500U)          // 静止校验窗口 (拍, 50ms)

#define FOC_ALIGN_STABLE_COUNTS         (4U)            // 静止校验允许漂移 (计数)
#define FOC_ALIGN_TRAVEL_LIMIT_COUNTS   (512U)          // 对齐过程允许位移上限 (计数)
#define FOC_ALIGN_MIN_RESPONSE_COUNTS   (5U)            // 换轴响应最小位移 (计数)

#define FOC_ALIGN_ALPHA_START_TICK      (FOC_ALIGN_RAMP_TICKS + FOC_ALIGN_HOLD_TICKS)           // 换轴开始拍数(β保持结束)
#define FOC_ALIGN_ALPHA_HOLD_TICK       (FOC_ALIGN_ALPHA_START_TICK + FOC_ALIGN_RAMP_TICKS)     // 换轴结束拍数(进入α保持)
#define FOC_ALIGN_END_TICK              (FOC_ALIGN_ALPHA_HOLD_TICK + FOC_ALIGN_HOLD_TICKS)      // 对齐结束拍数(记录零位)
#define FOC_ALIGN_STABLE_START_TICK     (FOC_ALIGN_END_TICK - FOC_ALIGN_STABLE_WINDOW_TICKS)    // 静止校验窗口起点
#define FOC_ALIGN_STOP_TICK             (FOC_ALIGN_END_TICK + FOC_ALIGN_ZERO_HOLD_TICKS)        // 零位保持验证结束拍数

typedef struct
{
    PID_Pos id_pi;              // d轴电流环PI控制器(id→vd)
    PID_Pos iq_pi;              // q轴电流环PI控制器(iq→vq)
    float vd_limit;             // d轴电压输出限幅(V)
    float vq_limit;             // q轴电压输出限幅(V)
} FOC_CURRENT_LOOP;

typedef enum
{
    FOC_ALIGN_IDLE = 0,         // 未启动(上电初始态)
    FOC_ALIGN_RUNNING,          // 对齐进行中
    FOC_ALIGN_ZERO_HOLD,        // 零位保持验证中
    FOC_ALIGN_DONE,             // 对齐与零点标定完成
    FOC_ALIGN_FAULT             // 保护触发,需重新启动
} FOC_ALIGN_STATE;

typedef struct
{
    FOC_ALIGN_STATE state;      // 零位标定流程状态
    uint16_t start_count;       // 启动首拍计数(位移参考)
    uint16_t stable_count;      // 静止校验基准计数
    uint16_t beta_count;        // 换轴前的计数，用来检查是否跟随
    uint16_t zero_count;        // 锁存的机械零位
    uint32_t tick;              // 10kHz拍计数
} FOC_ALIGN;

void FOC_CurrentLoopInit(FOC_CURRENT_LOOP *loop, float vd_initial, float vq_initial);
void FOC_SpeedLoopInit(PID_Pos *pi);
void FOC_PositionLoopInit(PID_Pos *pid);
void FOC_CurrentLoop(FOC_CURRENT_LOOP *loop, const Park *dq, float id_ref, float iq_ref, IPark *voltage);
float FOC_SpeedLoopUpdate(PID_Pos *pi, float ref_rpm, float measured_rpm, float iq_min, float iq_max);
float FOC_PositionLoopUpdate(PID_Pos *pid, float speed_limit_rpm);
uint8_t FOC_AlignmentInit(FOC_ALIGN *align);
FOC_ALIGN_STATE FOC_Alignment(FOC_ALIGN *align, SVPWM *pwm, uint16_t count);

#endif
