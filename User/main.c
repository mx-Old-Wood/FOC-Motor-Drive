#include "stm32f4xx.h"
#include "FocMath.h"
#include "FocControl.h"
#include "Encoder.h"
#include "Power.h"
#include "Delay.h"
#include "math.h"
#include "VOFA.h"
#include "LED.h"
#include "PWM.h"
#include "ADC.h"
#include "Key.h"

/*
static const uint16_t pwm_test_compare[] = 
{
	PWM_TIM_PERIOD * 90 / 100,
	PWM_TIM_PERIOD * 75 / 100,
	PWM_TIM_PERIOD * 50 / 100,
	PWM_TIM_PERIOD * 25 / 100,
	PWM_TIM_PERIOD * 10 / 100
};
*/

#define OPEN_LOOP_POWER_TEST 1  // 0：观察CCR，1：允许短时使能PWM
#define CURRENT_TEST_USE_PI 1
#define CURRENT_TEST_FIXED_ANGLE 0
#define CURRENT_TEST_TORQUE_RAMP 0  // 1：测试起转电流，0：测试速度环
#define CURRENT_TEST_BREAKAWAY 1    // 标定后的纯电流环使用短行程起转电流测试
#define CURRENT_TEST_ANGLE_COMPARISON 1  // 串口选电流环和速度环的补偿档
#define SPEED_TEST_STEP_RESPONSE 1     // 运行中做100至80再回100rpm的速度阶跃
#define POSITION_TEST_ENABLE 1         // KEY1进入位置测试
#define POSITION_TEST_POT_ENABLE 1      // 1：电位器给定，0：按键往返
#define SPEED_TEST_REVERSAL 1          // 起转一圈后减速至零，再反向运行
#define SPEED_TEST_FIXED_ENABLE 0      // 纯速度环对照，0：恢复位置往返
#define CLOSED_LOOP_TEST_BIDIRECTIONAL 1  // KEY2选择反转，关闭后恢复原阶跃对照

static const uint16_t test_angle_advance_counts[VOFA_TEST_ANGLE_COUNT] =
{
    [VOFA_TEST_ANGLE_BASELINE] = 290U,  // 25.49度电角度
    [VOFA_TEST_ANGLE_LOW] = 176U,       // 15.47度电角度
    [VOFA_TEST_ANGLE_HIGH] = 404U,      // 35.51度电角度
    [VOFA_TEST_ANGLE_ZERO] = 0U        // 直接使用标定零位
};

enum
{
    SPEED_TEST_START_TICK = 2500U,
    SPEED_TEST_RAMP_TICKS = 4000U,
    SPEED_TEST_START_COUNTS = 96,  // 起转超时前至少同向移动约8.4度机械角
    SPEED_TEST_HANDOFF_COUNTS = 24, // 交接前确认至少同向移动约2.1度机械角
    SPEED_TEST_HIGH_RPM = 100,
    SPEED_TEST_HIGH_RUN_TICKS = 50000U,
    SPEED_TEST_STEP_LOW_RPM = 80,
    SPEED_TEST_STEP_HOLD_TICKS = 6000U,  // 10kHz下保持80rpm约0.6s
    SPEED_TEST_CALIBRATION_COUNTS = 256,  // 换向试验首次标定后，只验证正向短行程
    SPEED_TEST_ZERO_TICKS = 4000U,     // 换向前保持零速给定0.4s
    SPEED_TEST_REVERSE_HOLD_TICKS = 8000U,  // 反向给定达到目标后运行0.8s
    POSITION_TEST_TARGET_COUNTS = 1024, // 约90度机械角
    POSITION_TEST_TOLERANCE_COUNTS = 23, // 约2度机械角
    POSITION_TEST_TRAVEL_LIMIT_COUNTS = 2048,
    POSITION_TEST_SPEED_LIMIT_RPM = 100,
    POSITION_TEST_MOVE_TICKS = 8000U, // 10kHz下，每段轨迹约0.8s
    SPEED_TEST_FIXED_TRAVEL_COUNTS = 1536, // 135度机械角
    POSITION_TEST_SETTLE_SAMPLES = 30,  // 100Hz下连续0.3s
    POSITION_TEST_RUN_TICKS = SPEED_TEST_START_TICK + 80000U,
    POSITION_TEST_POT_RUN_TICKS = SPEED_TEST_START_TICK + 200000U,
    POSITION_TEST_POT_RELEASE_TICKS = 100U,
    POSITION_TEST_POT_ADC_MAX = 4095,
    POSITION_TEST_POT_ADC_CENTER = 2048,
    POSITION_TEST_POT_ADC_DEADBAND = 64,
    POSITION_TEST_POT_STEP_COUNTS = 24, // 每10ms最多更新约2.1度机械角
    SPEED_TEST_HIGH_TURNS = 4,  // 延长100rpm测试，观察速度稳定后的波动
    SPEED_SAMPLE_TICKS = 100U,  // 10kHz电流环下，每10ms更新一次速度
    SPEED_TEST_AVERAGE_TICKS = 2000U, // 平均转速窗口约200ms
    CURRENT_TEST_HOLD_TICKS = 25000U,
    CURRENT_TRAVEL_RAMP_TICKS = CURRENT_TEST_BREAKAWAY ? 12000U : 2000U,
    CURRENT_TRAVEL_HOLD_TICKS = CURRENT_TEST_BREAKAWAY ? 3000U : 15000U,
    CURRENT_TEST_BREAKAWAY_COUNTS = 48, // 约4.22度机械角
    SPEED_TEST_START_TIMEOUT_TICK = SPEED_TEST_START_TICK + SPEED_TEST_RAMP_TICKS + CURRENT_TEST_HOLD_TICKS,
    SPEED_TEST_FOLLOWUP_TICKS = 10000U,
    CURRENT_TEST_RUN_TICKS = SPEED_TEST_START_TIMEOUT_TICK +
        (CURRENT_TEST_TORQUE_RAMP ? 0U : SPEED_TEST_FOLLOWUP_TICKS),
    CURRENT_TEST_RAMP_DOWN_TICKS = 2000U,
    CURRENT_TEST_TRAVEL_COUNTS = CURRENT_TEST_TORQUE_RAMP ? 1024 : 2048,  // 4096格/圈
    CURRENT_STATS_TICKS = 500U,
    CURRENT_STATS_OFF_WAIT_TICKS = 1000U
};

typedef enum
{
    OPEN_LOOP_WAIT_RELEASE,
    OPEN_LOOP_WAIT_PRESS,
    OPEN_LOOP_RUNNING,
    OPEN_LOOP_STOPPED,
    OPEN_LOOP_FAULT
} OPEN_LOOP_STATE;

typedef enum
{
    OPEN_LOOP_END_NONE,
    OPEN_LOOP_END_TARGET,
    OPEN_LOOP_END_TIMEOUT,
    OPEN_LOOP_END_KEY_RELEASE,
    OPEN_LOOP_END_FAULT,
    OPEN_LOOP_END_NO_START,
    OPEN_LOOP_END_TRAVEL_LIMIT
} OPEN_LOOP_END_REASON;

typedef enum
{
    SPEED_INTEGRAL_ROLLBACK_DISABLED,
    SPEED_INTEGRAL_ROLLBACK_PENDING,
    SPEED_INTEGRAL_ROLLBACK_APPLIED
} SPEED_INTEGRAL_ROLLBACK;

typedef enum
{
    POSITION_TEST_DISABLED,
    POSITION_TEST_OUTBOUND,
    POSITION_TEST_RETURN,
    POSITION_TEST_DONE,
    POSITION_TEST_POT
} POSITION_TEST_STAGE;

typedef enum
{
    SPEED_HANDOFF_DISABLED,
    SPEED_HANDOFF_WAITING,
    SPEED_HANDOFF_DONE
} SPEED_HANDOFF_STATE;

enum
{
    OPEN_LOOP_FAULT_VBUS = 1U,
    OPEN_LOOP_FAULT_CURRENT = 2U,
    OPEN_LOOP_FAULT_SVPWM = 4U
};

typedef struct
{
    float id_mean, iq_mean;
    float id_pp, iq_pp;
    uint8_t ready;
} FOC_CURRENT_STATS;

typedef struct
{
    float mean[2];
    uint16_t pp[2];
} FOC_ADC_STATS;

typedef struct
{
    float theta;
    float ud;
    float id_ref;
    float iq_ref;
    float speed_ref_rpm;
    float speed_target_rpm;
    float speed_mean_rpm;
    float speed_pi_iq_request;
    float travel_limit_iq_ref;
    uint32_t reversal_start_tick;
    int32_t position_target_counts;
    float position_ref_counts;
    float position_drive_iq_limit;
    int32_t travel_count;
    uint8_t position_settle_samples;
    VOFA_PositionTestMode position_test_mode;
    uint16_t travel_start_count;
    uint32_t alignment_electrical_offset;
    uint32_t reference_electrical_offset;
    uint32_t vq_stats_ticks;
    uint32_t vq_limit_ticks;

    float vq;
    float vbus;
    uint32_t fault_tick;
    float fault_phase_current_max;
    uint16_t ccr_w;
    uint8_t fault_flags;
	float mean_iu;
	float mean_iw;
	int32_t beta_count;
	int32_t alpha_mid_count;
	int32_t alpha_end_count;
	uint32_t completed_runs;
    OPEN_LOOP_STATE state;
    OPEN_LOOP_END_REASON end_reason;
    SPEED_HANDOFF_STATE speed_handoff;
    POSITION_TEST_STAGE position_stage;
    uint8_t reference_offset_valid;
    uint8_t speed_loop_active;
    uint8_t speed_test_low_ki;
    uint8_t speed_sample_ticks;
    SPEED_INTEGRAL_ROLLBACK speed_integral_rollback;
    uint8_t travel_started;
    uint8_t current_only;
    uint8_t current_reverse;
    uint8_t fixed_speed_test;
    uint8_t alignment_skipped;
    FOC_CURRENT_STATS run_stats, off_stats;
    FOC_ADC_STATS off_adc;
} FOC_OPEN_LOOP_TEST;

typedef struct 
{
	float iq_ref;
	float iq, id;
	float vd, vq;
	uint16_t ccr_u, ccr_v, ccr_w;
	int valid;
} FOC_CURRENT_TEST;

typedef struct
{
	ADC_CURRENT_SAMPLE sample;
	float iu, iv, iw;
	float id, iq, theta;
	float speed_sample_ms;
	uint32_t period_cycles;
	uint32_t peak_cycles;
	float speed_rpm;
	float speed_filtered_rpm;
	FOC_OPEN_LOOP_TEST test;
} FOC_FEEDBACK;

static volatile FOC_FEEDBACK feedback =
{
    .test =
    {
        .beta_count = 32768,
        .alpha_mid_count = 32768,
        .alpha_end_count = 32768,
        .speed_sample_ticks = SPEED_SAMPLE_TICKS
    }
};

static float offset_u;
static float offset_w;
static uint16_t encoder_origin;
static volatile uint32_t encoder_electrical_offset;
static const uint32_t encoder_counts_per_rev = 4096U;
static const uint32_t motor_pole_pairs = 10U;
static const float amp_per_count = (3.3f / 4096.0f) / 0.044f;

static int32_t FOC_CountDelta(uint16_t count, uint16_t reference)
{
	const uint16_t delta = (uint16_t)(count - reference);
	return (delta < 32768U) ? (int32_t)delta : (int32_t)delta - 65536;
}

static uint8_t FOC_UpdateSpeed(uint16_t count, uint32_t now)
{
	static uint16_t last_count;
	static uint32_t last_cycles, ticks;
	static uint8_t initialized;

	if (!initialized)
	{
		last_count = count;
		last_cycles = now;
		initialized = 1;
		return 0;
	}

	if (++ticks < feedback.test.speed_sample_ticks)
		return 0;

	const int32_t delta = FOC_CountDelta(count, last_count);
	const float dt = (float)(now - last_cycles) / (float)SystemCoreClock;
	const float speed_filter_time = 0.010f;
	feedback.speed_sample_ms = dt * 1000.0f;

	feedback.speed_rpm = (float)delta * 60.0f / ((float)encoder_counts_per_rev * dt);
	feedback.speed_filtered_rpm += dt / (speed_filter_time + dt)
	                               * (feedback.speed_rpm - feedback.speed_filtered_rpm);
	last_count = count;
	last_cycles = now;
	ticks = 0;

	return 1;
}
static uint32_t FOC_RawElectricalCount(uint16_t count)
{
	const uint16_t relative_count = (uint16_t)(count - encoder_origin);
	return ((uint32_t)relative_count * motor_pole_pairs) % encoder_counts_per_rev;
}

static void FOC_CollectCurrentStats(const Park *dq, uint32_t index,
                                    volatile FOC_CURRENT_STATS *result)
{
    static float id_sum, iq_sum;
    static float id_min, id_max, iq_min, iq_max;

    if (index == 0U)
    {
        id_sum = iq_sum = 0.0f;
        id_min = id_max = dq->Ds;
        iq_min = iq_max = dq->Qs;
    }

    id_sum += dq->Ds;
    iq_sum += dq->Qs;

    if (dq->Ds < id_min)
        id_min = dq->Ds;
    if (dq->Ds > id_max)
        id_max = dq->Ds;
    if (dq->Qs < iq_min)
        iq_min = dq->Qs;
    if (dq->Qs > iq_max)
        iq_max = dq->Qs;

    if (index == CURRENT_STATS_TICKS - 1U)
    {
        result->id_mean = id_sum / (float)CURRENT_STATS_TICKS;
        result->iq_mean = iq_sum / (float)CURRENT_STATS_TICKS;
        result->id_pp = id_max - id_min;
        result->iq_pp = iq_max - iq_min;
        result->ready = 1U;
    }
}

static void FOC_OpenLoopStop(OPEN_LOOP_END_REASON reason)
{
    PWM_OutputDisable();
    PWM_SetCompareAll(PWM_TIM_PERIOD / 2U);
    feedback.test.ud = 0.0f;
    feedback.test.id_ref = 0.0f;
    feedback.test.iq_ref = 0.0f;
    feedback.test.speed_ref_rpm = 0.0f;
    feedback.test.vq = 0.0f;
    feedback.test.end_reason = reason;
    feedback.test.state = (reason == OPEN_LOOP_END_FAULT) ? OPEN_LOOP_FAULT : OPEN_LOOP_STOPPED;
}

static uint8_t FOC_IsCurrentTravelTest(void)
{
    return feedback.test.current_only && feedback.test.alignment_skipped;
}

static uint8_t FOC_IsFixedSpeedTest(void)
{
    return feedback.test.fixed_speed_test && feedback.test.alignment_skipped;
}

static uint32_t FOC_TestRunTicks(void)
{
    if (FOC_IsCurrentTravelTest())
        return SPEED_TEST_START_TICK + CURRENT_TRAVEL_RAMP_TICKS + CURRENT_TRAVEL_HOLD_TICKS;

    if (FOC_IsFixedSpeedTest() && fabsf(feedback.test.speed_target_rpm) == (float)SPEED_TEST_HIGH_RPM)
        return SPEED_TEST_HIGH_RUN_TICKS;

    if (feedback.test.position_stage == POSITION_TEST_POT)
        return POSITION_TEST_POT_RUN_TICKS;

    return feedback.test.position_stage != POSITION_TEST_DISABLED
        ? POSITION_TEST_RUN_TICKS : CURRENT_TEST_RUN_TICKS;
}

static int32_t FOC_TestPotTarget(int16_t adc)
{
    const int32_t offset = (int32_t)adc - POSITION_TEST_POT_ADC_CENTER;
    if (offset > POSITION_TEST_POT_ADC_DEADBAND)
        return (offset - POSITION_TEST_POT_ADC_DEADBAND) * POSITION_TEST_TARGET_COUNTS /
            (POSITION_TEST_POT_ADC_MAX - POSITION_TEST_POT_ADC_CENTER - POSITION_TEST_POT_ADC_DEADBAND);
    if (offset < -POSITION_TEST_POT_ADC_DEADBAND)
        return (offset + POSITION_TEST_POT_ADC_DEADBAND) * POSITION_TEST_TARGET_COUNTS /
            (POSITION_TEST_POT_ADC_CENTER - POSITION_TEST_POT_ADC_DEADBAND);

    return 0;
}

static float FOC_TestPositionSpeedReference(uint32_t tick, float ramp, uint8_t speed_updated)
{
    static uint32_t leg_start_tick;
    static int32_t leg_start_count;
    static PID_Pos position_pid;
    const uint8_t pot_control = feedback.test.position_stage == POSITION_TEST_POT;

    if (tick == SPEED_TEST_START_TICK)
    {
        leg_start_tick = tick;
        leg_start_count = 0;
        FOC_PositionLoopInit(&position_pid);
    }

    if (!pot_control && speed_updated && tick - leg_start_tick >= POSITION_TEST_MOVE_TICKS)
    {
        const int32_t error = feedback.test.position_target_counts - feedback.test.travel_count;
        const uint8_t in_position = error >= -POSITION_TEST_TOLERANCE_COUNTS &&
                                    error <= POSITION_TEST_TOLERANCE_COUNTS;
        if (in_position && fabsf(feedback.speed_filtered_rpm) <= 5.0f)
        {
            if (++feedback.test.position_settle_samples >= POSITION_TEST_SETTLE_SAMPLES)
            {
                feedback.test.position_settle_samples = 0U;
                if (feedback.test.position_stage == POSITION_TEST_OUTBOUND)
                {
                    leg_start_tick = tick;
                    leg_start_count = feedback.test.position_target_counts;
                    feedback.test.position_target_counts = 0;
                    feedback.test.position_stage = POSITION_TEST_RETURN;
                }
                else
                {
                    feedback.test.position_stage = POSITION_TEST_DONE;
                    return 0.0f;
                }
            }
        }
        else
            feedback.test.position_settle_samples = 0U;
    }

    if (pot_control)
    {
        if (speed_updated)
        {
            feedback.test.position_target_counts = FOC_TestPotTarget(AD_GetValue(POT));
            const float step_limit = (float)POSITION_TEST_POT_STEP_COUNTS;
            const float delta = (float)feedback.test.position_target_counts - feedback.test.position_ref_counts;
            feedback.test.position_ref_counts += limit_value(delta, step_limit, -step_limit);
        }
    }
    else
    {
        const uint32_t elapsed = tick - leg_start_tick;
        const float t = elapsed >= POSITION_TEST_MOVE_TICKS
            ? 1.0f : (float)elapsed / (float)POSITION_TEST_MOVE_TICKS;
        // 五次多项式插值，两端的速度和加速度为零。
        const float progress = t * t * t * (10.0f + t * (-15.0f + 6.0f * t));
        feedback.test.position_ref_counts = leg_start_count +
            (feedback.test.position_target_counts - leg_start_count) * progress;
    }

    const float degrees_per_count = 360.0f / (float)encoder_counts_per_rev;
    position_pid.set = feedback.test.position_ref_counts * degrees_per_count;
    position_pid.actual = (float)feedback.test.travel_count * degrees_per_count;
    const float speed_limit = (float)POSITION_TEST_SPEED_LIMIT_RPM * ramp;
    return FOC_PositionLoopUpdate(&position_pid, speed_limit);
}

static float FOC_TestIqReference(uint32_t tick, uint8_t speed_updated)
{
    static PID_Pos speed_pi;
    static float iq_ref;
    static float speed_sum;
    static uint8_t speed_samples;
    static uint32_t step_start_tick;
    const float iq_limit = 0.60f;

    if (!CURRENT_TEST_TORQUE_RAMP && tick == 0U)
    {
        FOC_SpeedLoopInit(&speed_pi);
        if (feedback.test.speed_test_low_ki)
            speed_pi.i = 0.00020f;
        // 换算单拍积分增益，保持每秒积分强度一致。
        speed_pi.i *= (float)feedback.test.speed_sample_ticks / (float)SPEED_SAMPLE_TICKS;
        speed_pi.point_limits = iq_limit / speed_pi.i;
        iq_ref = 0.0f;
        speed_sum = 0.0f;
        speed_samples = 0U;
        step_start_tick = 0U;
    }

    if (tick < SPEED_TEST_START_TICK || tick >= FOC_TestRunTicks())
    {
        feedback.test.speed_ref_rpm = 0.0f;
        return 0.0f;
    }

    if (FOC_IsCurrentTravelTest())
    {
        const float iq_target = CURRENT_TEST_BREAKAWAY ? iq_limit : 0.50f;
        const float iq_test = feedback.test.current_reverse ? -iq_target : iq_target;
        const float progress = fminf((float)(tick - SPEED_TEST_START_TICK) / CURRENT_TRAVEL_RAMP_TICKS, 1.0f);
        return iq_test * progress;
    }

    const float progress = limit_value(
        (float)(tick - SPEED_TEST_START_TICK) / (float)SPEED_TEST_RAMP_TICKS,
        1.0f, 0.0f);
    if (CURRENT_TEST_TORQUE_RAMP)
        return iq_limit * progress;

    if (feedback.test.current_only)
        return (feedback.test.current_reverse ? -iq_limit : iq_limit) * progress;

    const float target_rpm = feedback.test.speed_target_rpm;
    const float direction = target_rpm < 0.0f ? -1.0f : 1.0f;

    // 从斜坡起点开始运行速度PI，输出作为q轴电流给定。
    feedback.test.speed_ref_rpm = target_rpm * progress;
    if (FOC_IsFixedSpeedTest())
    {
        // 两档使用同一加速斜率，10kHz下每秒100rpm。
        const float ramp_rpm = (float)(tick - SPEED_TEST_START_TICK) * (40.0f / SPEED_TEST_RAMP_TICKS);
        feedback.test.speed_ref_rpm = direction * fminf(ramp_rpm, fabsf(target_rpm));
    }
    else if (feedback.test.position_stage != POSITION_TEST_DISABLED)
        feedback.test.speed_ref_rpm = FOC_TestPositionSpeedReference(tick, progress, speed_updated);
    else if (SPEED_TEST_REVERSAL && CURRENT_TEST_ANGLE_COMPARISON &&
        feedback.test.alignment_skipped && fabsf(target_rpm) == (float)SPEED_TEST_HIGH_RPM)
    {
        // 起转一圈后按原斜坡速率减速，经过零速保持，再反向加速。
        if (feedback.test.reversal_start_tick == 0U && progress >= 1.0f &&
            direction * feedback.test.travel_count >= (float)encoder_counts_per_rev)
            feedback.test.reversal_start_tick = tick;

        if (feedback.test.reversal_start_tick != 0U)
        {
            const uint32_t elapsed = tick - feedback.test.reversal_start_tick;
            if (elapsed < SPEED_TEST_RAMP_TICKS)
                feedback.test.speed_ref_rpm = target_rpm * (1.0f - (float)elapsed / SPEED_TEST_RAMP_TICKS);
            else if (elapsed < SPEED_TEST_RAMP_TICKS + SPEED_TEST_ZERO_TICKS)
                feedback.test.speed_ref_rpm = 0.0f;
            else
            {
                const float reverse_progress = (float)(elapsed - SPEED_TEST_RAMP_TICKS - SPEED_TEST_ZERO_TICKS)
                    / SPEED_TEST_RAMP_TICKS;
                feedback.test.speed_ref_rpm = -target_rpm * fminf(reverse_progress, 1.0f);
            }
        }
    }
    else if (SPEED_TEST_STEP_RESPONSE && CURRENT_TEST_ANGLE_COMPARISON &&
        feedback.test.alignment_skipped && fabsf(target_rpm) == (float)SPEED_TEST_HIGH_RPM)
    {
        // 完成一圈再做速度阶跃，给起转瞬态留出时间。
        if (step_start_tick == 0U && direction * feedback.test.travel_count >= (float)encoder_counts_per_rev)
            step_start_tick = tick;

        if (step_start_tick != 0U && tick - step_start_tick < SPEED_TEST_STEP_HOLD_TICKS)
            feedback.test.speed_ref_rpm = direction * (float)SPEED_TEST_STEP_LOW_RPM;
    }
    if (speed_updated)
    {
        const float ref_rpm = feedback.test.speed_ref_rpm;
        const float measured_rpm = feedback.speed_filtered_rpm;
        if (feedback.test.speed_handoff == SPEED_HANDOFF_WAITING &&
            direction * feedback.test.travel_count >= SPEED_TEST_HANDOFF_COUNTS &&
            direction * measured_rpm >= 15.0f)
        {
            const float handoff_iq = direction * fminf(direction * iq_ref, 0.15f);
            const float error = ref_rpm - measured_rpm;
            // 预置积分和，扣除PID本拍将累加的误差，使本拍输出为交接电流。
            speed_pi.increment = (handoff_iq - speed_pi.p * error) / speed_pi.i - error;
            feedback.test.speed_handoff = SPEED_HANDOFF_DONE;
        }
        // 速度环对照中，仅在同向实测转速高于给定时允许小幅反向转矩。
        const uint8_t allow_braking = CURRENT_TEST_ANGLE_COMPARISON && feedback.test.alignment_skipped &&
                                      direction * (feedback.speed_rpm - ref_rpm) > 0.0f;
        const float braking_iq = allow_braking ? 0.10f : 0.0f;
        float iq_min = direction > 0.0f ? -braking_iq : -iq_limit;
        float iq_max = direction > 0.0f ? iq_limit : braking_iq;
        int8_t braking_direction = 0;
        if (feedback.test.position_stage != POSITION_TEST_DISABLED)
        {
            // 已在运动时限制反向制动电流，接近静止时允许两向起步。
            iq_min = measured_rpm > 5.0f || feedback.speed_rpm > 5.0f ? -0.10f : -iq_limit;
            iq_max = measured_rpm < -5.0f || feedback.speed_rpm < -5.0f ? 0.10f : iq_limit;

            const float approach_direction = feedback.test.position_stage == POSITION_TEST_POT
                ? (speed_pi.increment < 0.0f ? -1.0f : 1.0f)
                : (feedback.test.position_stage == POSITION_TEST_OUTBOUND ? direction : -direction);
            const int32_t past_target = feedback.test.travel_count - feedback.test.position_target_counts;
            // 需往回修正且超过允许误差时，清除仍将转子推离目标的积分。
            if (approach_direction * past_target > POSITION_TEST_TOLERANCE_COUNTS &&
                ref_rpm * (ref_rpm - measured_rpm) > 0.0f &&
                ref_rpm * speed_pi.increment < 0.0f)
                speed_pi.increment = 0.0f;

            const float overspeed_margin_rpm = 15.0f;
            const float cutoff_overspeed_rpm = 45.0f;
            const int32_t braking_zone_counts = 128; // 距终点约11.25度机械角
            const int8_t motion_direction = measured_rpm < 0.0f ? -1 : 1;
            const float overspeed_rpm = fabsf(measured_rpm) - fmaxf(motion_direction * ref_rpm, 0.0f);
            feedback.test.position_drive_iq_limit = -1.0f;
            if (overspeed_rpm > overspeed_margin_rpm)
            {
                const int32_t terminal_zone_counts = 256; // 终点前后约22.5度机械角
                const float remaining_counts = -motion_direction * past_target;
                if (feedback.test.position_test_mode == VOFA_POSITION_TERMINAL_BRAKING &&
                    motion_direction == approach_direction && fabsf(remaining_counts) <= terminal_zone_counts)
                {
                    const float terminal_braking_iq = 0.25f;
                    if (motion_direction > 0)
                        iq_min = -terminal_braking_iq;
                    else
                        iq_max = terminal_braking_iq;
                }

                float drive_iq_limit = 0.0f;
                // 朝终点运动且仍有余量时，同向电流上限随超速量线性收紧。
                if (feedback.test.position_test_mode == VOFA_POSITION_SOFT_LIMIT && remaining_counts > braking_zone_counts)
                {
                    const float remaining = (cutoff_overspeed_rpm - overspeed_rpm) /
                                            (cutoff_overspeed_rpm - overspeed_margin_rpm);
                    drive_iq_limit = iq_limit * fmaxf(remaining, 0.0f);
                }
                if (motion_direction > 0)
                    iq_max = drive_iq_limit;
                else
                    iq_min = -drive_iq_limit;

                feedback.test.position_drive_iq_limit = drive_iq_limit;
                braking_direction = motion_direction;
            }

            if (feedback.test.position_test_mode == VOFA_POSITION_EARLY_BRAKING)
            {
                const float degrees_per_count = 360.0f / (float)encoder_counts_per_rev;
                const float remaining_deg = -approach_direction * past_target * degrees_per_count;
                const float approach_rpm = approach_direction * feedback.speed_rpm;
                const float reaction_s = 0.020f;
                const float braking_deceleration_rpm_s = 1800.0f;
                // 预留测速和制动响应时间，随后按恒减速度估算到零速的距离。
                const float stopping_deg = 6.0f * approach_rpm *
                    (reaction_s + approach_rpm / (2.0f * braking_deceleration_rpm_s));
                if (remaining_deg > 0.0f && remaining_deg <= 36.0f &&
                    approach_rpm >= 20.0f && approach_direction * measured_rpm > 5.0f &&
                    stopping_deg > remaining_deg)
                {
                    const float braking_iq = 0.10f * fminf((stopping_deg - remaining_deg) / 3.0f, 1.0f);
                    if (approach_direction > 0.0f)
                        iq_max = fminf(iq_max, -braking_iq);
                    else
                        iq_min = fmaxf(iq_min, braking_iq);

                    feedback.test.position_drive_iq_limit = -braking_iq;
                    braking_direction = (int8_t)approach_direction;
                }
            }
        }
        else if (feedback.test.reversal_start_tick != 0U)
        {
            // PI连续运行。跨零速时限制与当前运动方向相反的制动电流。
            iq_min = ref_rpm >= 0.0f || measured_rpm > 5.0f || feedback.speed_rpm > 5.0f
                ? -0.10f : -iq_limit;
            iq_max = ref_rpm <= 0.0f || measured_rpm < -5.0f || feedback.speed_rpm < -5.0f
                ? 0.10f : iq_limit;
        }
        // 起转后首次超速时，回退四分之一的同向积分，本轮只执行一次。
        if (feedback.test.speed_integral_rollback == SPEED_INTEGRAL_ROLLBACK_PENDING &&
            direction * ref_rpm >= 30.0f && direction * (measured_rpm - ref_rpm) >= 10.0f &&
            direction * speed_pi.increment > 0.0f)
        {
            speed_pi.increment *= 0.75f;
            feedback.test.speed_integral_rollback = SPEED_INTEGRAL_ROLLBACK_APPLIED;
        }
        iq_ref = FOC_SpeedLoopUpdate(&speed_pi, ref_rpm, measured_rpm, iq_min, iq_max);
        if (FOC_IsFixedSpeedTest())
            feedback.test.speed_pi_iq_request = speed_pi.out;
        if (braking_direction * (speed_pi.out - iq_ref) > 0.0f)
        {
            // 同向驱动电流被削减时，按限幅后的电流给定回算积分。
            const float integral_sum =
                (iq_ref - speed_pi.proportion - speed_pi.differential) / speed_pi.i;
            speed_pi.increment = limit_value(integral_sum, speed_pi.point_limits, -speed_pi.point_limits);
        }
        feedback.test.speed_loop_active = 1U;

        speed_sum += feedback.speed_rpm;
        if (++speed_samples * feedback.test.speed_sample_ticks >= SPEED_TEST_AVERAGE_TICKS)
        {
            feedback.test.speed_mean_rpm = speed_sum / (float)speed_samples;
            speed_sum = 0.0f;
            speed_samples = 0U;
        }
    }

    return iq_ref;
}

static float FOC_CurrentLoopTest(const Park *dq, uint32_t tick, float alpha_voltage,
                                 SVPWM *pwm, uint8_t speed_updated);

static void FOC_CollectOffAdc(const ADC_CURRENT_SAMPLE *sample, uint32_t index)
{
	static uint32_t sum[2];
	static uint16_t low[2], high[2];
	const uint16_t raw[2] = {sample -> raw_u, sample -> raw_w};

	for (uint8_t i = 0; i < 2; i++)
	{
		if (index == 0)
		{
			sum[i] = 0;
			low[i] = raw[i];
			high[i] = raw[i];
		}

		sum[i] += raw[i];
		if (raw[i] < low[i])
			low[i] = raw[i];
		if (raw[i] > high[i])
			high[i] = raw[i];
		if (index == CURRENT_STATS_TICKS - 1)
		{
            feedback.test.off_adc.mean[i] = (float)sum[i] / (float)CURRENT_STATS_TICKS;
            feedback.test.off_adc.pp[i] = (uint16_t)(high[i] - low[i]);
		}
	}
}

static void FOC_OpenLoopTest(const Clarke *phase, const Park *dq,
                             const ADC_CURRENT_SAMPLE *sample, uint16_t count,
                             uint8_t speed_updated)
{
	static float sum_iu, sum_iw;
	static uint32_t key_ticks;
	static uint32_t run_ticks;
	static uint32_t off_ticks_left;
	static uint16_t beta_count;
	static uint16_t alpha_mid_count;
	static uint8_t reuse_reference_offset;

	const uint32_t ramp_ticks = 2000U;
	const uint32_t hold_ticks = 10000U;
	const uint32_t alpha_start_tick = ramp_ticks + hold_ticks;
	const uint32_t alpha_hold_start_tick = alpha_start_tick + ramp_ticks;
	const uint32_t alpha_mid_tick = alpha_hold_start_tick + hold_ticks / 2U;
	const uint32_t align_end_tick = alpha_hold_start_tick + hold_ticks;
	const float beta_voltage = 0.18f;
	const float alpha_voltage = 0.20f;
	const float nominal_vbus = 12.0f;

	const int pressed = Key_GetState(KEY1) == KEY_PRESSED;
    const float vbus = (float)AD_GetValue(Ubus) * ((3.3f / 4096.0f) * 11.0f);
    feedback.test.vbus = vbus;

    if (off_ticks_left > 0U)
    {
        if (off_ticks_left <= CURRENT_STATS_TICKS)
        {
            const uint32_t index = CURRENT_STATS_TICKS - off_ticks_left;
            FOC_CollectOffAdc(sample, index);
            FOC_CollectCurrentStats(dq, index, &feedback.test.off_stats);
        }
        --off_ticks_left;
    }

	if (feedback.test.state == OPEN_LOOP_WAIT_RELEASE ||
		feedback.test.state == OPEN_LOOP_STOPPED)
	{
		if (pressed)
		{
			key_ticks = 0U;
			return;
		}
		if (++key_ticks >= 500U)
		{
			key_ticks = 0U;
			feedback.test.state = OPEN_LOOP_WAIT_PRESS;
		}
		return;
	}
	if (feedback.test.state == OPEN_LOOP_WAIT_PRESS)
	{
		if (!pressed)
		{
			key_ticks = 0U;
			return;
		}
		if (++key_ticks < 200U)
			return;

		key_ticks = 0U;
		const int key2_pressed = Key_GetState(KEY2) == KEY_PRESSED;
		const uint8_t current_only = Key_GetState(KEY3) == KEY_PRESSED;
		if ((POSITION_TEST_ENABLE || SPEED_TEST_FIXED_ENABLE) && !CURRENT_TEST_TORQUE_RAMP && !current_only &&
		    !feedback.test.reference_offset_valid)
			return;
		// 双向试验先保存零位，反转时从已校准的转子角度起步。
		if (CLOSED_LOOP_TEST_BIDIRECTIONAL && CURRENT_TEST_ANGLE_COMPARISON &&
		    !CURRENT_TEST_TORQUE_RAMP && key2_pressed && !feedback.test.reference_offset_valid)
			return;

		run_ticks = 0U;
		off_ticks_left = 0U;
		feedback.test.run_stats = (FOC_CURRENT_STATS){0};
		feedback.test.off_stats = (FOC_CURRENT_STATS){0};
		feedback.test.off_adc = (FOC_ADC_STATS){0};
		feedback.test.travel_limit_iq_ref = 0.0f;
		feedback.test.reversal_start_tick = 0U;
		feedback.test.position_stage = POSITION_TEST_DISABLED;
		feedback.test.position_target_counts = 0;
		feedback.test.position_ref_counts = 0.0f;
		feedback.test.position_settle_samples = 0U;
		feedback.test.travel_count = 0;
		feedback.test.travel_started = 0U;
		feedback.test.speed_loop_active = 0U;
		feedback.test.speed_test_low_ki = 0U;
		feedback.test.speed_sample_ticks = SPEED_SAMPLE_TICKS;
		feedback.test.speed_integral_rollback = SPEED_INTEGRAL_ROLLBACK_DISABLED;
		feedback.test.speed_mean_rpm = 0.0f;
		feedback.test.speed_pi_iq_request = 0.0f;
		feedback.test.vq_stats_ticks = 0U;
		feedback.test.vq_limit_ticks = 0U;
		feedback.test.end_reason = OPEN_LOOP_END_NONE;
		feedback.test.fixed_speed_test = !CURRENT_TEST_TORQUE_RAMP && !current_only &&
		    (SPEED_TEST_FIXED_ENABLE || (POSITION_TEST_ENABLE && POSITION_TEST_POT_ENABLE && VOFA_GetFixedSpeedTest()));
		if (!CURRENT_TEST_TORQUE_RAMP)
		{
			// KEY3在启动时选中电流环对照，按电流斜坡起转。
			feedback.test.current_only = current_only;
			feedback.test.current_reverse = feedback.test.current_only && key2_pressed &&
			                                (CLOSED_LOOP_TEST_BIDIRECTIONAL || !CURRENT_TEST_ANGLE_COMPARISON);
			if (feedback.test.fixed_speed_test)
			{
				const float speed_rpm = (float)VOFA_GetSpeedTestRpm();
				// 启动时锁存本轮测速与速度PI周期。
				if (VOFA_GetSpeedTestPeriod() == 5U)
					feedback.test.speed_sample_ticks = SPEED_SAMPLE_TICKS / 2U;
				if (VOFA_GetSpeedTestIntegralRollback())
					feedback.test.speed_integral_rollback = SPEED_INTEGRAL_ROLLBACK_PENDING;
				feedback.test.speed_target_rpm = key2_pressed ? -speed_rpm : speed_rpm;
			}
			else if (CLOSED_LOOP_TEST_BIDIRECTIONAL && CURRENT_TEST_ANGLE_COMPARISON)
				feedback.test.speed_target_rpm = key2_pressed ? -(float)SPEED_TEST_HIGH_RPM : (float)SPEED_TEST_HIGH_RPM;
			else if (SPEED_TEST_STEP_RESPONSE && CURRENT_TEST_ANGLE_COMPARISON && !feedback.test.current_only)
			{
				feedback.test.speed_target_rpm = (float)SPEED_TEST_HIGH_RPM;
				feedback.test.speed_test_low_ki = key2_pressed;
			}
			else if (CURRENT_TEST_ANGLE_COMPARISON)
				feedback.test.speed_target_rpm = key2_pressed ? 30.0f : (float)SPEED_TEST_HIGH_RPM;
			else
				feedback.test.speed_target_rpm = key2_pressed ? 40.0f : 30.0f;
		}
		// 角度对照使用纯电流环首次成功运行时保存的零位。
		reuse_reference_offset = feedback.test.reference_offset_valid &&
		                         (CURRENT_TEST_TORQUE_RAMP ? key2_pressed :
		                          (CURRENT_TEST_ANGLE_COMPARISON || feedback.test.current_only));
		feedback.test.alignment_skipped = OPEN_LOOP_POWER_TEST && CURRENT_TEST_USE_PI &&
		                                 !CURRENT_TEST_TORQUE_RAMP && reuse_reference_offset;
		if (feedback.test.alignment_skipped)
		{
			// 复用同次上电保存的零位，从停机位置进入电流环。
			encoder_electrical_offset = feedback.test.reference_electrical_offset;
			const uint8_t select_angle = (CURRENT_TEST_BREAKAWAY && FOC_IsCurrentTravelTest()) || FOC_IsFixedSpeedTest();
			if (select_angle || (CURRENT_TEST_ANGLE_COMPARISON &&
			    (CLOSED_LOOP_TEST_BIDIRECTIONAL || !(feedback.test.current_only && key2_pressed))))
			{
				VOFA_TestAngle angle = VOFA_TEST_ANGLE_HIGH;
				if (select_angle)
					angle = VOFA_GetBreakawayAngle();
				else if (!CLOSED_LOOP_TEST_BIDIRECTIONAL && !(SPEED_TEST_STEP_RESPONSE && !feedback.test.current_only))
					angle = VOFA_GetTestAngle();
				const uint32_t angle_advance_counts = test_angle_advance_counts[angle];
				// 电角度由原始角度减去偏置得到，减小偏置使电角度增加。
				encoder_electrical_offset = (encoder_electrical_offset +
				                             encoder_counts_per_rev - angle_advance_counts) %
				                            encoder_counts_per_rev;
			}
			if (POSITION_TEST_ENABLE && !feedback.test.current_only && !FOC_IsFixedSpeedTest())
			{
				// 启动时锁存限流方式，本轮往返使用同一设置。
				feedback.test.position_drive_iq_limit = -1.0f;
				if (POSITION_TEST_POT_ENABLE)
				{
					feedback.test.position_test_mode = VOFA_POSITION_BASELINE;
					feedback.test.position_stage = POSITION_TEST_POT;
				}
				else
				{
					feedback.test.position_test_mode = VOFA_GetPositionTestMode();
					feedback.test.position_stage = POSITION_TEST_OUTBOUND;
					feedback.test.position_target_counts = key2_pressed
					    ? -POSITION_TEST_TARGET_COUNTS : POSITION_TEST_TARGET_COUNTS;
				}
			}
			run_ticks = align_end_tick;
		}
		feedback.test.speed_handoff = feedback.test.position_stage == POSITION_TEST_DISABLED &&
		    !CLOSED_LOOP_TEST_BIDIRECTIONAL && !SPEED_TEST_STEP_RESPONSE &&
		    CURRENT_TEST_ANGLE_COMPARISON &&
		    feedback.test.alignment_skipped && !feedback.test.current_only &&
		    feedback.test.speed_target_rpm == (float)SPEED_TEST_HIGH_RPM && VOFA_GetStartHandoff()
		    ? SPEED_HANDOFF_WAITING : SPEED_HANDOFF_DISABLED;
		feedback.test.state = OPEN_LOOP_RUNNING;
	}
    if (feedback.test.state != OPEN_LOOP_RUNNING)
        return;
    const uint32_t stop_tick = align_end_tick +
        (OPEN_LOOP_POWER_TEST ? FOC_TestRunTicks() + CURRENT_TEST_RAMP_DOWN_TICKS : 0U);
    const uint8_t pot_control = feedback.test.position_stage == POSITION_TEST_POT;
    if (pot_control)
        key_ticks = pressed ? 0U : key_ticks + 1U;
    const uint8_t key_released = pot_control ? key_ticks >= POSITION_TEST_POT_RELEASE_TICKS : !pressed;
    if (key_released || run_ticks >= stop_tick)
    {
        key_ticks = 0U;
        const int timed_out = run_ticks >= stop_tick;
        FOC_OpenLoopStop(timed_out ? OPEN_LOOP_END_TIMEOUT : OPEN_LOOP_END_KEY_RELEASE);
        if (timed_out && feedback.test.run_stats.ready)
            off_ticks_left = CURRENT_STATS_OFF_WAIT_TICKS + CURRENT_STATS_TICKS;
        return;
    }

	const float phase_current_max = fmaxf(fabsf(phase->Iu), fmaxf(fabsf(phase->Iv), fabsf(phase->Iw)));

    const uint8_t fault_flags =
        ((OPEN_LOOP_POWER_TEST && !(vbus >= 10.0f && vbus <= 13.5f)) ? OPEN_LOOP_FAULT_VBUS : 0U) |
        (phase_current_max > 2.0f ? OPEN_LOOP_FAULT_CURRENT : 0U);
    if (fault_flags != 0U)
    {
        feedback.test.fault_flags = fault_flags;
        feedback.test.fault_tick = run_ticks;
        feedback.test.fault_phase_current_max = phase_current_max;
        FOC_OpenLoopStop(OPEN_LOOP_END_FAULT);
        return;
    }

    const uint32_t travel_start_tick = align_end_tick + SPEED_TEST_START_TICK;
    if (CURRENT_TEST_USE_PI && OPEN_LOOP_POWER_TEST && run_ticks >= travel_start_tick)
    {
        if (run_ticks == travel_start_tick)
        {
            feedback.test.travel_start_count = count;
            feedback.test.travel_started = 1U;
        }

        const int32_t travel = FOC_CountDelta(count, feedback.test.travel_start_count);
        feedback.test.travel_count = travel;
        if (feedback.test.position_stage != POSITION_TEST_DISABLED)
        {
            if (travel >= POSITION_TEST_TRAVEL_LIMIT_COUNTS || travel <= -POSITION_TEST_TRAVEL_LIMIT_COUNTS)
            {
                FOC_OpenLoopStop(OPEN_LOOP_END_TRAVEL_LIMIT);
                return;
            }
            if (feedback.test.position_stage == POSITION_TEST_DONE)
            {
                FOC_OpenLoopStop(OPEN_LOOP_END_TARGET);
                off_ticks_left = CURRENT_STATS_OFF_WAIT_TICKS + CURRENT_STATS_TICKS;
                return;
            }
        }

        const uint8_t use_current_ramp = CURRENT_TEST_TORQUE_RAMP || feedback.test.current_only;
        const uint8_t fixed_speed_test = FOC_IsFixedSpeedTest();
        const uint8_t extended_speed_test = (CURRENT_TEST_ANGLE_COMPARISON || fixed_speed_test) &&
            !use_current_ramp && feedback.test.alignment_skipped &&
            fabsf(feedback.test.speed_target_rpm) == (float)SPEED_TEST_HIGH_RPM;
        const uint32_t speed_test_turns = extended_speed_test ? SPEED_TEST_HIGH_TURNS : 1U;
        const uint8_t short_calibration_check = (SPEED_TEST_REVERSAL || POSITION_TEST_ENABLE) &&
            CURRENT_TEST_ANGLE_COMPARISON &&
            !CURRENT_TEST_TORQUE_RAMP && feedback.test.current_only && !reuse_reference_offset;
        int32_t current_travel_counts = short_calibration_check
            ? SPEED_TEST_CALIBRATION_COUNTS : CURRENT_TEST_TRAVEL_COUNTS;
        if (FOC_IsCurrentTravelTest())
            current_travel_counts = CURRENT_TEST_BREAKAWAY ? CURRENT_TEST_BREAKAWAY_COUNTS : POSITION_TEST_TARGET_COUNTS;
        const int32_t speed_travel_counts = fixed_speed_test && !extended_speed_test
            ? SPEED_TEST_FIXED_TRAVEL_COUNTS : (int32_t)(encoder_counts_per_rev * speed_test_turns);
        const int32_t travel_limit_counts = use_current_ramp ? current_travel_counts : speed_travel_counts;
        const uint8_t reversal_complete = feedback.test.reversal_start_tick != 0U &&
            run_ticks - align_end_tick - feedback.test.reversal_start_tick >=
                2U * SPEED_TEST_RAMP_TICKS + SPEED_TEST_ZERO_TICKS + SPEED_TEST_REVERSE_HOLD_TICKS;
        if (travel >= travel_limit_counts || travel <= -travel_limit_counts || reversal_complete)
        {
            if (use_current_ramp && !reuse_reference_offset &&
                (!short_calibration_check || travel >= SPEED_TEST_CALIBRATION_COUNTS))
            {
                feedback.test.reference_electrical_offset = encoder_electrical_offset;
                feedback.test.reference_offset_valid = 1U;
            }
            feedback.test.travel_limit_iq_ref = feedback.test.iq_ref;
            const uint8_t wrong_direction =
                (CURRENT_TEST_BREAKAWAY && FOC_IsCurrentTravelTest() &&
                 (feedback.test.current_reverse ? travel > 0 : travel < 0)) ||
                (fixed_speed_test && extended_speed_test &&
                 (feedback.test.speed_target_rpm < 0.0f ? travel > 0 : travel < 0));
            FOC_OpenLoopStop(wrong_direction ? OPEN_LOOP_END_TRAVEL_LIMIT : OPEN_LOOP_END_TARGET);
            off_ticks_left = CURRENT_STATS_OFF_WAIT_TICKS + CURRENT_STATS_TICKS;
            return;
        }

        if (!CURRENT_TEST_TORQUE_RAMP && !feedback.test.current_only &&
            feedback.test.position_stage == POSITION_TEST_DISABLED &&
            feedback.test.reversal_start_tick == 0U &&
            run_ticks == align_end_tick + SPEED_TEST_START_TIMEOUT_TICK)
        {
            const int32_t direction = feedback.test.speed_target_rpm < 0.0f ? -1 : 1;
            if (direction * travel < SPEED_TEST_START_COUNTS)
            {
                FOC_OpenLoopStop(OPEN_LOOP_END_NO_START);
                off_ticks_left = CURRENT_STATS_OFF_WAIT_TICKS + CURRENT_STATS_TICKS;
                return;
            }
        }
    }

	const float voltage_ratio =
		(run_ticks < ramp_ticks) ? (float)run_ticks / (float)ramp_ticks : 1.0f;
	float voltage;
	float theta;
	SVPWM pwm = {0};

	// The reference PWM2 mapping adds the modulation to CCR.
	// Negate its vectors for the (1 - duty) mapping below.
	if (CURRENT_TEST_USE_PI && run_ticks >= align_end_tick)
	{
		theta = dq->Theta;
		const float initial_voltage = feedback.test.alignment_skipped ? 0.0f : alpha_voltage;
		voltage = FOC_CurrentLoopTest(dq, run_ticks - align_end_tick,
									initial_voltage, &pwm, speed_updated);
	}
	else if (run_ticks < alpha_start_tick)
	{
		theta = -1.570796327f;
		voltage = beta_voltage * voltage_ratio;
		pwm.Ubeta = -voltage;
	}
	else if (run_ticks < alpha_hold_start_tick)
	{
		// 由-beta轴平滑转向-alpha轴，同时渐变电压幅值。
		const float progress = (float)(run_ticks - alpha_start_tick) / (float)ramp_ticks;
		theta = -1.570796327f * (1.0f + progress);
		voltage = beta_voltage + (alpha_voltage - beta_voltage) * progress;
		IPark alignment = {.Ds = voltage, .Qs = 0.0f, .Theta = theta};
		IParkCale(&alignment);
		pwm.Ualpha = alignment.Alpha;
		pwm.Ubeta = alignment.Beta;
	}
	else
	{
		theta = 3.141592654f;
		voltage = alpha_voltage;
		pwm.Ualpha = -voltage;
	}

    if (!SvpwmCale(&pwm, nominal_vbus))
    {
        feedback.test.fault_flags = OPEN_LOOP_FAULT_SVPWM;
        feedback.test.fault_tick = run_ticks;
        feedback.test.fault_phase_current_max = phase_current_max;
        FOC_OpenLoopStop(OPEN_LOOP_END_FAULT);
        return;
    }
    const float arr = (float)(PWM_TIM_PERIOD - 1U);
    const uint16_t ccr_u = (uint16_t)((1.0f - pwm.Ta) * arr + 0.5f);
    const uint16_t ccr_v = (uint16_t)((1.0f - pwm.Tb) * arr + 0.5f);
    const uint16_t ccr_w = (uint16_t)((1.0f - pwm.Tc) * arr + 0.5f);

    PWM_SetCompare_CH1(ccr_u);
    PWM_SetCompare_CH2(ccr_v);
    PWM_SetCompare_CH3(ccr_w);

    feedback.test.theta = theta;
    feedback.test.ud = voltage;
    feedback.test.ccr_w = ccr_w;

    const uint32_t pwm_start_tick = feedback.test.alignment_skipped ? align_end_tick : 0U;
    if (OPEN_LOOP_POWER_TEST && run_ticks == pwm_start_tick)
        PWM_OutputEnable();

	if (OPEN_LOOP_POWER_TEST && run_ticks == alpha_start_tick - 1U)
		beta_count = Encoder_GetCount();
	else if (OPEN_LOOP_POWER_TEST && run_ticks == alpha_mid_tick - 1U)
		alpha_mid_count = Encoder_GetCount();

	const uint32_t mean_end_tick = align_end_tick - 1U;
	const uint32_t mean_start_tick = mean_end_tick - 499U;

	if (run_ticks == mean_start_tick)
	{
		sum_iu = 0.0f;
		sum_iw = 0.0f;
	}

	if (run_ticks >= mean_start_tick && run_ticks <= mean_end_tick)
	{
		sum_iu += phase->Iu;
		sum_iw += phase->Iw;

		if (run_ticks == mean_end_tick)
		{
			if (OPEN_LOOP_POWER_TEST)
			{
				const uint16_t alpha_count = Encoder_GetCount();
				feedback.test.beta_count = FOC_CountDelta(beta_count, encoder_origin);
				feedback.test.alpha_mid_count = FOC_CountDelta(alpha_mid_count, encoder_origin);
				feedback.test.alpha_end_count = FOC_CountDelta(alpha_count, encoder_origin);

				// At the -alpha alignment position, theta is pi.
				const uint32_t alignment_offset =
					(FOC_RawElectricalCount(alpha_count) + encoder_counts_per_rev / 2U)
					% encoder_counts_per_rev;
				feedback.test.alignment_electrical_offset = alignment_offset;
				encoder_electrical_offset = reuse_reference_offset
					? feedback.test.reference_electrical_offset : alignment_offset;
				feedback.test.completed_runs++;
			}
			feedback.test.mean_iu = sum_iu / 500.0f;
			feedback.test.mean_iw = sum_iw / 500.0f;
		}
	}
	run_ticks++;
}

static float FOC_CurrentLoopTest(const Park *dq, uint32_t tick, float alpha_voltage,
                                 SVPWM *pwm, uint8_t speed_updated)
{
	static FOC_CURRENT_LOOP current_loop;
	static float id_start;

    const float id_target = 0.0f;
    const uint32_t run_ticks = FOC_TestRunTicks();
    const float iq_ref = FOC_TestIqReference(tick, speed_updated);
    float id_ref;
    IPark voltage = {.Theta = dq->Theta};

	if (tick == 0)
	{
        Park applied = {.Alpha = -alpha_voltage, .Theta = dq->Theta};
        ParkCale(&applied);
        id_start = feedback.test.alignment_skipped ? 0.0f : dq->Ds;
		id_ref = id_start;
        voltage.Ds = applied.Ds;
        voltage.Qs = applied.Qs;

        FOC_CurrentLoopInit(&current_loop, voltage.Ds, voltage.Qs);
        current_loop.vq_limit = CURRENT_TEST_TORQUE_RAMP ? 0.20f : 0.30f;
        current_loop.iq_pi.point_limits = current_loop.vq_limit / current_loop.iq_pi.i;
        IParkCale(&voltage);
	}
    else
    {
        if (tick < run_ticks)
        {
            const float progress = (tick < 2000U)
                ? (float)tick / 2000.0f : 1.0f;
            id_ref = id_start + (id_target - id_start) * progress;
        }
        else
        {
            const float progress = (float)(tick - run_ticks)
                / (float)(CURRENT_TEST_RAMP_DOWN_TICKS - 1U);
            id_ref = id_target * (1.0f - progress);
        }

        FOC_CurrentLoop(&current_loop, dq, id_ref, iq_ref, &voltage);
    }

    if (tick >= SPEED_TEST_START_TICK && tick < run_ticks)
    {
        const uint32_t index = (tick - SPEED_TEST_START_TICK) % CURRENT_STATS_TICKS;
        FOC_CollectCurrentStats(dq, index, &feedback.test.run_stats);
    }

    if (tick < run_ticks)
    {
        const uint32_t ramp_ticks = FOC_IsCurrentTravelTest() ? CURRENT_TRAVEL_RAMP_TICKS : SPEED_TEST_RAMP_TICKS;
        const uint8_t ramp_complete = tick >= SPEED_TEST_START_TICK + ramp_ticks;
        const uint8_t use_current_ramp = CURRENT_TEST_TORQUE_RAMP || feedback.test.current_only;
        if (use_current_ramp ? ramp_complete : feedback.test.speed_loop_active)
        {
            feedback.test.vq_stats_ticks++;
            feedback.test.vq_limit_ticks += fabsf(voltage.Qs) >= current_loop.vq_limit;
        }
    }

    pwm->Ualpha = voltage.Alpha;
    pwm->Ubeta = voltage.Beta;
    feedback.test.id_ref = id_ref;
    feedback.test.iq_ref = iq_ref;
    feedback.test.vq = voltage.Qs;
    return voltage.Ds;
}

static void FOC_UpdataFeedback(const ADC_CURRENT_SAMPLE *sample)
{
	static uint32_t previous_start;
	if (feedback.test.state == OPEN_LOOP_FAULT)
		return;
	const uint32_t start = DWT -> CYCCNT;


	Clarke phase = {0};
	phase.Iu = ((float)sample -> raw_u - offset_u) * amp_per_count;
	phase.Iw = ((float)sample -> raw_w - offset_w) * amp_per_count;
	phase.Iv = -phase.Iu - phase.Iw;
	ClarkeCale(&phase);

	const uint16_t count = Encoder_GetCount();
	const uint8_t speed_updated = FOC_UpdateSpeed(count, start);
	const uint32_t raw_electrical_count = FOC_RawElectricalCount(count);
	const uint32_t electrical_count = (raw_electrical_count + encoder_counts_per_rev - encoder_electrical_offset) % encoder_counts_per_rev;

    Park dq = {0};
    dq.Alpha = phase.Alpha;
    dq.Beta = phase.Beta;
	const float encoder_theta = (float)electrical_count * (6.283185307f / (float)encoder_counts_per_rev);
	dq.Theta = (CURRENT_TEST_USE_PI && CURRENT_TEST_FIXED_ANGLE) ? 3.141592654f : encoder_theta;
    ParkCale(&dq);
    FOC_OpenLoopTest(&phase, &dq, sample, count, speed_updated);

	feedback.sample = *sample;
    feedback.iu = phase.Iu;
    feedback.iv = phase.Iv;
    feedback.iw = phase.Iw;
    feedback.id = dq.Ds;
    feedback.iq = dq.Qs;
    feedback.theta = encoder_theta;

	feedback.period_cycles = (previous_start == 0) ? 0 : start - previous_start;
	previous_start = start;

	const uint32_t elapsed = DWT -> CYCCNT - start;
	if (elapsed > feedback.peak_cycles)
		feedback.peak_cycles = elapsed;
}

int main(void)
{
	Delay_Init(168);		//初始化延时函数（F407主频168MHz）
	VOFA_Init(115200);		//初始化VOFA串口通信（波特率115200）
	LED_Init();				//初始化LED
	AD_Init();				//初始化ADC
    Encoder_Init();
	Key_Init();
	PWM_Init();				//初始化PWM
	PowerHold_Init();
	PowerHold_Set(ON);
	PWM_SetCompareAll(PWM_TIM_PERIOD / 2U);

	Delay_ms(20);

	const uint32_t sample_count = 256;
	int32_t sum_u = 0;
	int32_t sum_w = 0;

	float data[16] = {0};
	uint32_t tick = 0;

	for (uint32_t i = 0; i < sample_count; i++)
	{
		const ADC_CURRENT_SAMPLE sample = AD_GetCurrentSample();
		sum_u += sample.raw_u;
		sum_w += sample.raw_w;
		Delay_ms(1);
	}

	offset_u = (float)sum_u / (float)sample_count;
	offset_w = (float)sum_w / (float)sample_count;
	encoder_origin = Encoder_GetCount();

	CoreDebug -> DEMCR |= CoreDebug_DEMCR_TRCENA_Msk;
	DWT -> CYCCNT = 0;
	DWT -> CTRL |= DWT_CTRL_CYCCNTENA_Msk;

	AD_SetCurrentCallback(FOC_UpdataFeedback);

	/*
	PWM_SetCompareAll(PWM_TIM_PERIOD / 2);
	Delay_ms(1000);
	PWM_OutputEnable();
	LED_Set(GREEN);
	*/

	while(1)
	{
		VOFA_Process();//处理VOFA串口接收数据

		const uint32_t primask = __get_PRIMASK();
		__disable_irq();
		const FOC_FEEDBACK latest = feedback;
		const uint32_t electrical_offset = encoder_electrical_offset;
		const uint16_t count = Encoder_GetCount();
		__set_PRIMASK(primask);
		const int32_t relative_count = latest.test.travel_started
			? FOC_CountDelta(count, latest.test.travel_start_count)
			: 0;

		data[0] = latest.speed_rpm;
		data[1] = CURRENT_TEST_TORQUE_RAMP
			? latest.test.travel_limit_iq_ref : latest.test.speed_ref_rpm;
		data[2] = (SPEED_TEST_REVERSAL || POSITION_TEST_ENABLE) &&
		          !CURRENT_TEST_TORQUE_RAMP && latest.test.state == OPEN_LOOP_RUNNING
			? latest.test.vbus : latest.test.run_stats.iq_mean;
		data[3] = CURRENT_TEST_TORQUE_RAMP
			? latest.test.run_stats.iq_pp
			: (float)relative_count * (360.0f / (float)encoder_counts_per_rev);
		data[4] = CURRENT_TEST_TORQUE_RAMP
			? (latest.test.reference_offset_valid
			   ? (float)latest.test.reference_electrical_offset * (360.0f / (float)encoder_counts_per_rev)
			   : -1.0f)
			: latest.speed_filtered_rpm;
		data[5] = CURRENT_TEST_TORQUE_RAMP
			? (float)electrical_offset * (360.0f / (float)encoder_counts_per_rev)
			: latest.test.speed_mean_rpm;
		data[6] = (float)latest.test.end_reason;
		data[7] = (float)latest.test.state;
		data[8] = latest.test.vq;
		if (CURRENT_TEST_ANGLE_COMPARISON && latest.test.state == OPEN_LOOP_WAIT_PRESS)
		{
			// 等待按键时回传已选补偿角度，运行时仍回传Vq。
			const VOFA_TestAngle angle = CLOSED_LOOP_TEST_BIDIRECTIONAL
			    ? VOFA_TEST_ANGLE_HIGH : VOFA_GetTestAngle();
			data[8] = (float)test_angle_advance_counts[angle] * (360.0f / (float)encoder_counts_per_rev);
		}
		data[9] = (float)(latest.test.run_stats.ready + latest.test.off_stats.ready);
		data[10] = CURRENT_TEST_TORQUE_RAMP
			? (float)latest.test.alignment_electrical_offset * (360.0f / (float)encoder_counts_per_rev)
			: (float)latest.test.speed_loop_active;
		if (!CURRENT_TEST_TORQUE_RAMP &&
		    (latest.test.current_only || (latest.test.state <= OPEN_LOOP_WAIT_PRESS &&
		                                 latest.test.end_reason == OPEN_LOOP_END_NONE)))
		{
			// -2：未保存零位，2：零位已保存，1：本轮跳过吸合。
			data[10] = latest.test.alignment_skipped ? 1.0f :
			           (latest.test.reference_offset_valid ? 2.0f : -2.0f);
		}
		data[11] = latest.test.vq_stats_ticks > 0U
			? 100.0f * (float)latest.test.vq_limit_ticks / (float)latest.test.vq_stats_ticks
			: (CURRENT_TEST_TORQUE_RAMP ? 0.0f : -1.0f);
		data[12] = latest.id;
		data[13] = latest.iq;
		data[14] = latest.test.iq_ref;
		data[15] = (float)latest.test.travel_count;

		if (!CURRENT_TEST_TORQUE_RAMP && latest.test.current_only && latest.test.travel_started)
		{
			const float degrees_per_electrical_count = 360.0f / (float)encoder_counts_per_rev;
			data[1] = (float)electrical_offset * degrees_per_electrical_count;
			if (latest.test.alignment_skipped)
			{
				data[5] = -1.0f;
				data[9] = (float)FOC_CountDelta(latest.test.travel_start_count, encoder_origin);
				data[10] = CURRENT_TEST_BREAKAWAY ? 18.0f : 8.0f;
				if (CURRENT_TEST_BREAKAWAY)
				{
					const uint32_t applied_counts = (latest.test.reference_electrical_offset +
					    encoder_counts_per_rev - electrical_offset) % encoder_counts_per_rev;
					data[5] = (float)applied_counts * degrees_per_electrical_count;
					data[11] = latest.test.run_stats.iq_mean; // 最近一个完整50ms窗口的Iq均值
					if (latest.test.state == OPEN_LOOP_STOPPED &&
					    latest.test.end_reason == OPEN_LOOP_END_TARGET)
						data[14] = latest.test.travel_limit_iq_ref; // 关PWM前的给定
				}
			}
			else
			{
				data[4] = (float)FOC_CountDelta(latest.test.travel_start_count, encoder_origin);
				data[5] = (float)latest.test.alignment_electrical_offset * degrees_per_electrical_count;
				data[9] = (float)FOC_CountDelta((uint16_t)latest.test.alpha_end_count,
				                               (uint16_t)latest.test.alpha_mid_count);
			}
		}
		if (!CURRENT_TEST_TORQUE_RAMP && CURRENT_TEST_ANGLE_COMPARISON &&
		    !latest.test.current_only && latest.test.alignment_skipped && latest.test.travel_started)
		{
			data[5] = (float)electrical_offset * (360.0f / (float)encoder_counts_per_rev);
			data[9] = (float)FOC_CountDelta(latest.test.travel_start_count, encoder_origin);
		}
		if (CURRENT_TEST_ANGLE_COMPARISON && latest.test.state == OPEN_LOOP_WAIT_PRESS)
			data[9] = VOFA_GetStartHandoff() ? -2.0f : -1.0f;  // 待机时回传交接模式
		if (latest.test.speed_handoff == SPEED_HANDOFF_DONE)
			data[10] = 3.0f;  // 速度PI已从起转交接电流接管
		if (latest.test.speed_loop_active && latest.test.speed_test_low_ki)
			data[10] = 4.0f;  // 速度阶跃试验使用较小的Ki
		if (latest.test.position_stage != POSITION_TEST_DISABLED)
		{
			data[5] = (float)latest.test.position_target_counts * (360.0f / (float)encoder_counts_per_rev);
			const float mode = 10.0f * (float)latest.test.position_test_mode;
			data[10] = 4.0f + mode + (float)latest.test.position_stage; // 原版5至7，渐变限流15至17，终点制动25至27，提前制动35至37
			data[11] = latest.test.position_ref_counts * (360.0f / (float)encoder_counts_per_rev);
			data[15] = latest.test.position_drive_iq_limit; // -1：未干预，其余为朝目标方向的电流上限
		}
		if (latest.test.fixed_speed_test && latest.test.alignment_skipped &&
		    latest.test.state >= OPEN_LOOP_RUNNING)
		{
			data[5] = latest.test.speed_target_rpm;
			// 固定速度对照：9 原版，19 等待回退，20 已回退。
			data[10] = latest.test.speed_integral_rollback == SPEED_INTEGRAL_ROLLBACK_DISABLED
			    ? 9.0f : 18.0f + (float)latest.test.speed_integral_rollback;
			const uint32_t applied_counts = (latest.test.reference_electrical_offset +
			    encoder_counts_per_rev - electrical_offset) % encoder_counts_per_rev;
			// 100rpm多圈测试回传速度环运行期间的Vq限幅比例。
			data[15] = fabsf(latest.test.speed_target_rpm) == (float)SPEED_TEST_HIGH_RPM
			    ? data[11] : latest.test.speed_pi_iq_request;
			data[11] = (float)applied_counts * (360.0f / (float)encoder_counts_per_rev);
			data[12] = latest.speed_sample_ms; // 实测测速周期，单位ms
		}
		if ((POSITION_TEST_ENABLE || SPEED_TEST_FIXED_ENABLE) && latest.test.state == OPEN_LOOP_WAIT_PRESS)
		{
			data[9] = (float)FOC_CountDelta(count, encoder_origin);
			data[15] = (float)VOFA_GetPositionTestMode();
			if (SPEED_TEST_FIXED_ENABLE)
			{
				data[5] = (float)VOFA_GetSpeedTestRpm();
				data[12] = (float)VOFA_GetSpeedTestPeriod();
				data[15] = (float)VOFA_GetSpeedTestIntegralRollback();
			}
			else if (POSITION_TEST_ENABLE)
			{
				data[5] = (float)POSITION_TEST_SPEED_LIMIT_RPM;
				if (POSITION_TEST_POT_ENABLE)
					data[11] = (float)VOFA_GetFixedSpeedTest();
			}
			if ((CURRENT_TEST_BREAKAWAY || SPEED_TEST_FIXED_ENABLE) && latest.test.reference_offset_valid)
				data[1] = (float)test_angle_advance_counts[VOFA_GetBreakawayAngle()] *
				          (360.0f / (float)encoder_counts_per_rev);
		}
		if (POSITION_TEST_ENABLE && POSITION_TEST_POT_ENABLE && !SPEED_TEST_FIXED_ENABLE &&
		    (latest.test.state <= OPEN_LOOP_WAIT_PRESS || latest.test.position_stage == POSITION_TEST_POT))
			data[12] = (float)AD_GetValue(POT); // 电位器原始ADC值
		// 故障后回传触发当拍的记录，复位前保留。
		if (latest.test.state == OPEN_LOOP_FAULT)
		{
			data[2] = (float)latest.test.fault_tick;
			data[5] = (float)latest.test.fault_flags;
			data[8] = latest.test.vbus;
			data[9] = latest.test.fault_phase_current_max;
		}
		VOFA(data, 16);
		// 16 路帧在 115200 波特率下约需 6 ms，速度测试约每 10 ms 回传一帧。
		Delay_ms(CURRENT_TEST_TORQUE_RAMP ? 20 : 3);

        // data[0] = pi_id.set;
        // data[1] = id_feedback;
        // data[2] = pi_iq.set;
		// data[3] = iq_feedback;
		// data[4] = pi_id.out;
		// data[5] = pi_iq.out;
		// data[6] = (float)valid;
		// data[7] = (float)test_step * sim_ts;
		// VOFA(data, 8);

		// if (tick % 10U == 0U)
		// {
		// 	const uint16_t count = Encoder_GetCount();
		// 	const uint16_t delta = (uint16_t)(count - encoder_test_zero);
		// 	const int32_t signed_delta = (delta < 32768U) ? (int32_t)delta : (int32_t)delta - 65536;
		// 	const int32_t relative = encoder_direction * signed_delta;
		// 	int32_t mechanical_count = relative % counts_per_rev;

		// 	if (mechanical_count < 0)
		// 		mechanical_count += counts_per_rev;

		// 	const int32_t electrical_count = (mechanical_count * pole_pairs_test) % counts_per_rev;
		// 	const float degrees_per_count = 360.0f / (float)counts_per_rev;

		// 	data[0] = (float)count;
		// 	data[1] = (float)relative;
		// 	data[2] = (float)mechanical_count * degrees_per_count;
		// 	data[3] = (float)electrical_count * degrees_per_count;
		// 	VOFA(data, 4);
		// }
		/*
		if (tick % 2000 == 0 && tick != 0)
		{
			PWM_SetCompareAll(pwm_test_compare[tick / 2000 - 1]);
			if (tick / 2000 >= 5)
				tick = 0;
		}
		*/

		tick++;
		Delay_ms(1); //延时1ms
	}
}
