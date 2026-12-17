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

typedef struct
{
    uint16_t count;                                     // 编码器原始计数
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
    FOC_CURRENT_LOOP current;
    FOC_SPEED_LOOP speed;
    Clarke phase;
    uint32_t tick;
    uint16_t origin;
    uint16_t previous;
    int8_t direction;
    float rpm;
    float ref_rpm;
    float iq_ref;
    uint16_t stalled;
} MOTOR_DRIVE;

void MotorApp_Init(void);
void MotorApp_Update(const ADC_CURRENT_SAMPLE *sample);

#endif
