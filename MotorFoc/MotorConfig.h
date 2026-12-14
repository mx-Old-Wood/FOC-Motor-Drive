#ifndef __MOTOR_CONFIG_H__
#define __MOTOR_CONFIG_H__

/* ================= 电机本体 ================= */
#define MOTOR_POLE_PAIRS                (14U)                               // 极对数: 电角度 = 机械角度 × 该值
#define MOTOR_PHASE_RESISTANCE          (5.16f)                             // 相电阻 (Ω)
#define MOTOR_PHASE_INDUCTANCE          (0.00238f)                          // 相电感 (H)
#define MOTOR_RATED_CURRENT_A           (0.9f)                              // 额定/保护电流 (A)

/* ================= 编码器 ================= */
#define ENCODER_PPR                     (1024U)                             // 编码器线数 (pulses per rev)
#define ENCODER_DECODE_X                (4U)                                // 解码倍频: 须与编码器采集初始化中配置一致
#define ENCODER_COUNTS_PER_REV          (ENCODER_PPR * ENCODER_DECODE_X)    // 1024×4 = 4096
#define ENCODER_DIRECTION               (-1)                                // 1: A 超前 B 为正; -1: 接线相反时改 -1

/* ================= 功率板/采样链路 ================= */
#define BOARD_ADC_VREF_V                (3.3f)                              // ADC 参考电压 (V)
#define BOARD_ADC_FULL_SCALE            (4096.0f)                           // 12 位满量程
#define BOARD_CURRENT_GAIN_VA           (0.044f)                            // 电流采样灵敏度 (V/A)
#define BOARD_VBUS_DIVIDER              (11.0f)                             // 母线分压比
#define BOARD_VBUS_NOMINAL_V            (12.0f)                             // 标称母线电压 (V)
#define BOARD_VBUS_PROTECT_MIN_V        (10.0f)                             // 母线欠压保护电压 (V)
#define BOARD_VBUS_PROTECT_MAX_V        (13.5f)                             // 母线过压保护电压 (V)

/* ================= 电流保护 ================= */
#define MOTOR_OC_FAST_A                 (0.95f)                             // 瞬时过流门限 (A): 单拍超限即判过流
#define MOTOR_OC_FILTERED_A             (0.60f)                             // 持续过流/迟滞门限 (A)
#define MOTOR_OC_IDLE_A                 (0.30f)                             // 待机残余电流门限 (A): 启动前检查
#define MOTOR_OC_FILTER_ALPHA           (0.27f)                             // 过流低通系数: 10kHz 下截止约 500Hz

/* ================= 电压开环零位标定 ================= */
#define FOC_CONTROL_FREQ_HZ             (10000U)                            // 控制频率 Hz
#define FOC_ALIGN_ALPHA_VOLTAGE         (1.10f)                             // ±α吸附电压 V
#define FOC_ALIGN_BETA_VOLTAGE          (1.10f)                             // ±β吸附电压 V

#define FOC_ALIGN_RAMP_MS               (200U)                              // 软启动或换轴时间
#define FOC_ALIGN_HOLD_MS               (1000U)                             // 每段吸附保持时间
#define FOC_ALIGN_STABLE_MS             (50U)                               // 静止检查时间

#define FOC_ALIGN_BETA_TOL_PERCENT      (20U)                               // β轴跨距允许误差 %
#define FOC_ALIGN_MIN_RESPONSE_COUNTS   (5)                                 // 最小响应位移
#define FOC_ALIGN_REPEAT_COUNTS         (16)                                // 重复吸附允许偏差
#define FOC_ALIGN_STABLE_COUNTS         (4)                                 // 静止允许漂移
#define FOC_ALIGN_TRAVEL_LIMIT_COUNTS   (512)                               // 最大允许位移

#endif
