#ifndef __MOTORAPP_H__
#define __MOTORAPP_H__

#include "FocControl.h"
#include "Encoder.h"
#include "Delay.h"
#include <math.h>
#include "ADC.h"
#include "LED.h"
#include "PWM.h"
#include "Key.h"

typedef enum
{
    MOTOR_MODE_ZERO_CAL = 0,                            // 零位标定(保留,当前未使用)
    MOTOR_MODE_CURRENT,                                 // 电流环闭环
    MOTOR_MODE_SPEED,                                   // 速度环闭环
    MOTOR_MODE_POSITION                                 // 位置环闭环
} MOTOR_MODE;

typedef struct
{
    uint16_t count;                                     // 方向修正后的编码器计数
    float vbus;                                         // 母线电压 (V)
    float iu;                                           // U相电流 (A)
    float iw;                                           // W相电流 (A)
    float i_peak;                                       // 三相电流瞬时最大绝对值 (A)
    float filtered_i_peak;                              // i_peak 一阶低通滤波值 (A)
    uint8_t over;                                       // 过流标志(1=过流)
    uint8_t drive_ok;                                   // 驱动允许标志(母线正常且未过流)
} MOTOR_INPUT;

typedef struct
{
    FOC_CURRENT_LOOP current;                           // 电流环(双轴PI与电压限幅)
    FOC_SPEED_LOOP speed;                               // 速度环(PI与iq限幅)
    FOC_POSITION_LOOP position;                         // 位置环PID
    MOTOR_MODE mode;                                    // 运行模式
    Clarke phase;                                       // 相电流滤波与Clarke结果
    uint32_t tick;                                      // 本轮运行拍计数(0=未运行)
    uint16_t origin;                                    // 本轮起点编码器计数
    uint16_t previous;                                  // 上次测速时的编码器计数
    int8_t direction;                                   // 本轮运行方向(+1/-1,0=未选择)
    float target_rpm;                                   // 速度环目标转速(rpm)
    float rpm;                                          // 低通滤波后的实测转速(rpm)
    float ref_rpm;                                      // 斜坡限制后的给定转速(rpm)
    float iq_ref;                                       // q轴电流给定(A)
    uint16_t stalled;                                   // 堵转持续计数(速度环节拍)
} MOTOR_DRIVE;

typedef struct
{
    uint8_t mode;                                       // 当前运行模式
    uint8_t fault;                                      // 故障标志
    float rpm;                                          // 实测转速
    float ref_rpm;                                      // 斜坡后给定转速
    float iq_ref;                                       // q轴电流给定
    float id;                                           // d轴实测电流
    float iq;                                           // q轴实测电流
    float vq;                                           // q轴电压(PI限幅前输出)
} MOTOR_VOFA_DATA;

void MotorAPP_Get_VOFA_Data(MOTOR_VOFA_DATA *out);
void MotorApp_Init(void);
void MotorApp_Update(const ADC_CURRENT_SAMPLE *sample);

#endif
