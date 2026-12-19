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

/* ================= 电压开环零位标定 ================= */
#define FOC_ALIGN_ALPHA_VOLTAGE         (0.90f)                             // ±α吸附电压 V
#define FOC_ALIGN_BETA_VOLTAGE          (0.90f)                             // ±β吸附电压 V

#define FOC_ALIGN_RAMP_MS               (200U)                              // 软启动或换轴时间
#define FOC_ALIGN_HOLD_MS               (1000U)                             // 每段吸附保持时间
#define FOC_ALIGN_STABLE_MS             (50U)                               // 静止检查时间

#define FOC_ALIGN_BETA_TOL_PERCENT      (20U)                               // β轴跨距允许误差 %
#define FOC_ALIGN_MIN_RESPONSE_COUNTS   (5)                                 // 最小响应位移
#define FOC_ALIGN_REPEAT_COUNTS         (16)                                // 重复吸附允许偏差
#define FOC_ALIGN_STABLE_COUNTS         (4)                                 // 静止允许漂移
#define FOC_ALIGN_TRAVEL_LIMIT_COUNTS   (512)                               // 最大允许位移

/* ================= 电流环 ================= */
#define FOC_CURRENT_FREQ_HZ             (10000U)                            // 电流环更新频率及控制基准频率 (Hz)
#define FOC_CURRENT_KP                  (1.60f)                             // 比例系数
#define FOC_CURRENT_KI                  (0.34f)                             // 离散积分系数
#define FOC_CURRENT_VD_LIMIT_V          (1.90f)                             // d轴电压限幅 (V)
#define FOC_CURRENT_VQ_LIMIT_V          (1.90f)                             // q轴电压限幅 (V)
#define FOC_CURRENT_FILTER_ALPHA        (0.27f)                             // 相电流低通系数

/* ================= 速度环 ================= */
#define FOC_SPEED_FREQ_HZ               (500U)                              // 速度环更新频率 (Hz)
#define FOC_SPEED_DIVIDER               (FOC_CURRENT_FREQ_HZ / FOC_SPEED_FREQ_HZ)
#define FOC_SPEED_KP                    (0.003f)                            // 比例系数
#define FOC_SPEED_KI                    (0.000038f)                         // 离散积分系数
#define FOC_SPEED_FILTER_ALPHA          (0.34f)                             // 转速低通系数
#define FOC_SPEED_IQ_LIMIT_A            (0.08f)                             // q轴电流给定限幅 (A)
#define FOC_SPEED_ACCEL_RPM_S           (350.0f)                            // 给定转速变化率 (rpm/s)

/* ================= 位置环 ================= */
#define FOC_POSITION_FREQ_HZ            (100U)
#define FOC_POSITION_DIVIDER            (FOC_CURRENT_FREQ_HZ / FOC_POSITION_FREQ_HZ)
#define FOC_POSITION_KP                 (2.0f)                              // 比例系数
#define FOC_POSITION_KI                 (0.0f)                              // 离散积分系数
#define FOC_POSITION_KD                 (0.0f)                              // 微分系数
#define FOC_POSITION_SPEED_LIMIT        (30.0f)                             // 速度给定限幅

/* ================= 电流保护 ================= */
#define MOTOR_OC_FAST_A                 (0.95f)                             // 瞬时过流门限 (A): 单拍超限即判过流
#define MOTOR_OC_FILTERED_A             (0.60f)                             // 持续过流/迟滞门限 (A)
#define MOTOR_OC_IDLE_A                 (0.30f)                             // 待机残余电流门限 (A): 启动前检查
#define MOTOR_OC_FILTER_ALPHA           (0.27f)                             // 过流低通系数: 10kHz 下截止约 500Hz

/* ================= 速度保护 ================= */
#define MOTOR_SPEED_TRIP_RPM            (90.0f)                             // 超速保护 (rpm)
#define MOTOR_STALL_REF_RPM             (10.0f)                             // 堵转检测给定转速
#define MOTOR_STALL_MIN_RPM             (3.0f)                              // 堵转检测实际转速
#define MOTOR_STALL_MS                  (250U)                              // 堵转持续时间 (ms)

/* ================= 电流采样零偏校准 ================= */
#define MOTOR_BIAS_WAIT_MS              (300U)                              // 关断后等待静止 (ms)
#define MOTOR_BIAS_SAMPLES              (4096U)                             // 首次测零的采样拍数
#define MOTOR_BIAS_ALPHA                (0.0005f)                           // 待机期间零偏慢速跟踪系数
#define MOTOR_BIAS_LIMIT_A              (0.08f)                             // 允许的最大零偏修正量 (A)

/* ================= 速度给定 ================= */
#define MOTOR_SPEED_DEFAULT_RPM         (30.0f)                             // 当前空载短测固定转速 (rpm)，KEY2 选向
#define MOTOR_SPEED_MIN_RPM             (10.0f)
#define MOTOR_SPEED_MAX_RPM             (30.0f)

/* ================= 按键控制 ================= */
#define MOTOR_KEY_RELEASE_MS            (250U)                              // 选向或启动前的松键时间 (ms)

/* ================= 控制周期监测 ================= */
#define MOTOR_TIM5_CLOCK_HZ             (84000000U)                         // TIM5 计数时钟 (Hz)
#define MOTOR_TIM5_MIN_TICKS            (4200U)                             // TIM5 计数下限，84 MHz 下为 50 μs
#define MOTOR_TIM5_MAX_TICKS            (15000U)                            // TIM5 计数上限，84 MHz 下约为 179 μs
#define VOFA_PERIOD_MS                  (1U)                                // VOFA 处理周期 (ms)
#define VOFA_PERIOD_TICKS               ((MOTOR_TIM5_CLOCK_HZ / 1000U) * VOFA_PERIOD_MS)

/* ================= 空载短测保护 ================= */
#define MOTOR_START_STABLE_MS           (250U)                              // 启动前要求转子连续静止的时间 (ms)
#define MOTOR_SPEED_STOP_MS             (250U)                              // 给定回零到关闭 PWM (ms)
#define MOTOR_START_MIN_COUNTS          (100)                               // 给定开始回零时的最小正向净位移 (格)
#define MOTOR_TRAVEL_LIMIT_COUNTS       (ENCODER_COUNTS_PER_REV)            // 沿指令方向达到该格数时保护停机

/* ================= 电位器给定 ================= */
#define MOTOR_POT_MAX_CUR               (0.023f)
#define MOTOR_POT_MAX_RPM               (40.0f)
#define MOTOR_POT_MAX_POS               (270.0f)
#define MOTOR_POT_ZERO_RAW              (50)
#define MOTOR_POT_ALPHA                 (0.20f)

#endif
