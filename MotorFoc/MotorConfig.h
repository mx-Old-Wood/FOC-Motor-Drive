#ifndef __MOTOR_CONFIG_H__
#define __MOTOR_CONFIG_H__

/* ================= 电机本体 ================= */
#define MOTOR_POLE_PAIRS            (10U)                               // 极对数: 电角度 = 机械角度 × 该值
#define MOTOR_PHASE_RESISTANCE      (1.0f)                              // 相电阻 (Ω)
#define MOTOR_PHASE_INDUCTANCE      (0.01f)                             // 相电感 (H)
#define MOTOR_RATED_CURRENT_A       (2.0f)                              // 额定/保护电流 (A)

/* ================= 编码器 ================= */
#define ENCODER_PPR                 (1024U)                             // 编码器线数 (pulses per rev)
#define ENCODER_DECODE_X            (4U)                                // 解码倍频: 须与编码器采集初始化中配置一致
#define ENCODER_COUNTS_PER_REV      (ENCODER_PPR * ENCODER_DECODE_X)    // 1024×4 = 4096
#define ENCODER_DIRECTION           (1)                                 // 1: A 超前 B 为正; -1: 接线相反时改 -1

/* ================= 功率板/采样链路 ================= */
#define BOARD_ADC_VREF_V            (3.3f)                              // ADC 参考电压 (V)
#define BOARD_ADC_FULL_SCALE        (4096.0f)                           // 12 位满量程
#define BOARD_CURRENT_GAIN_VA       (0.044f)                            // 电流采样灵敏度 (V/A)
#define BOARD_VBUS_DIVIDER          (11.0f)                             // 母线分压比
#define BOARD_VBUS_NOMINAL_V        (12.0f)                             // 标称母线电压 (V)
#define BOARD_VBUS_PROTECT_MIN_V    (10.0f)                             // 母线欠压保护电压 (V)
#define BOARD_VBUS_PROTECT_MAX_V    (13.5f)                             // 母线过压保护电压 (V)

#endif
