/*
 * 模式力矩计算的组织层，不直接发送电机帧。
 * 每周期先验证输入和配置，再准备挡位/反馈参数，最后仅调用当前模式的计算核心。
 * 强力/柔和 -> mode_gait；小步 -> mode_small；微调 -> mode_adjust；偏弱 -> mode_weak；
 * 演示 -> mode_demo。AI 只选择强力或柔和，不额外产生第三套力矩公式。
 * 每周期调用前将 motorL/R_torque 清零；锻炼和空模式当前不叠加力矩计算。
 * 旧锻炼模式依赖 KD，但正常模式现在要求 MIT 的其余四项为零，因此其原阻尼未下发。
 * 输出 torque_nm 为未经过最终执行器限幅的 N·m 意图；torque_limit_nm 综合配置物理上限。
 * slew_nm_per_cycle 为每个 10 ms 周期允许的力矩变化量，不是 N·m/s。
 * 模式/AI 实际子模式切换或输入无效时复位上下文，避免旧相位残留。
 */
#include "mode_control.h"
#include "Control/mode_legacy_internal.h"
#include "Control/mode_demo.h"
#include "Control/mode_sine_test.h"
#include "Control/mode_velocity_test.h"
#include <stddef.h>
#include <string.h>

#define MODE_MIN_PERIOD_S 0.1F
#define MODE_MAX_PERIOD_S 5.0F
#define MODE_MAX_INCREMENT 4.0F
#define MODE_DEADBAND_NM 0.4F
static mode_legacy_state_t s_state;
static control_mode_t s_active = MODE_EMPTY;
static bool s_started;

/**
 * @brief 判断业务模式枚举是否受支持。
 * @details 输入 mode；
 * 返回是否为 0..8 或 EMPTY=20。
 * 只检查编号，不判断模式所需的反馈是否齐全。
 * @param mode 待检查的业务模式枚举。
 * @return 编号受支持返回 true，否则 false。
 */
static bool mode_known(control_mode_t mode)
{
    return ((mode >= MODE_STRONG) && (mode <= MODE_MANUAL_MIT)) || (mode == MODE_EMPTY);
}

/**
 * @brief 校验模式配置的数值范围与有限性。
 * @details 拒绝空指针、非法模式/挡位、非正力矩上限、周期超出 0.1..5 s、左右增益超出 0..4。
 * 该检查不意味着硬件已使能或检测链已接入。
 * @param config 待校验的模式配置，允许传空指针以返回 false。
 * @return 配置合法返回 true，不代表电机已就绪。
 */
bool ModeControl_ConfigValid(const mode_control_config_t *config)
{
    if (config == NULL)
    {
        return false;
    }
    return mode_known(config->mode) && (config->gear >= 1U) && (config->gear <= 8U) &&
           isfinite(config->maximum_torque_nm) && (config->maximum_torque_nm >= 0.0F) &&
           isfinite(config->step_period_s) && (config->step_period_s >= MODE_MIN_PERIOD_S) &&
           (config->step_period_s <= MODE_MAX_PERIOD_S) && isfinite(config->left_increment) &&
           (config->left_increment >= 0.0F) && (config->left_increment <= MODE_MAX_INCREMENT) &&
           isfinite(config->right_increment) && (config->right_increment >= 0.0F) &&
           (config->right_increment <= MODE_MAX_INCREMENT);
}

/**
 * @brief 复位模式计算上下文及演示状态。
 * @details 清除活动相位与 started 标记；
 * 不负责清除独立穿戴脱离锁存，也不直接提交停止帧。
 */
void ModeControl_Reset(void)
{
    ModeLegacyReset(&s_state);
    ModeDemoReset();
    ModeSineTest_Reset();
    ModeVelocityTest_Reset();
    s_active = MODE_EMPTY;
    s_started = false;
}

/* Validate mode-specific IMU input before starting or continuing control. */
bool ModeControl_SensorInputValid(const mode_control_config_t *config, const mode_control_input_t *input,
                                  uint32_t now)
{
    control_mode_t mode;
    if ((config == NULL) || (input == NULL))
    {
        return false;
    }
    mode = config->mode;
    if (input->standing_can_check && ((mode != MODE_STRONG) || (config->maximum_torque_nm != 0.0F) ||
                                     config->wear_detection_enabled || (input->posture != STAND_POSTURE)))
    {
        return false;
    }
    if (!input->standing_can_check && (mode != MODE_DEMO) && (mode != MODE_SINE_TEST) &&
        (mode != MODE_EXERCISE) && (mode != MODE_VELOCITY_TEST) && (mode != MODE_GAIT_ASSIST) &&
        (mode != MODE_MANUAL_MIT) && (mode != MODE_EMPTY))
    {
        if (!input->imu_valid || ((uint32_t)(now - input->imu_ms) > MODE_CONTROL_IMU_MAX_AGE_MS) ||
            (input->posture > CYCLING_POSTURE) || (input->posture < STAND_POSTURE) ||
            !isfinite(input->roll_deg) || !isfinite(input->pitch_deg) || !isfinite(input->yaw_deg) ||
            !isfinite(input->world_gyro_x_rad_s) || !isfinite(input->world_gyro_z_average_rad_s) ||
            !isfinite(input->world_y_velocity_abs))
        {
            return false;
        }
    }
    return (mode != MODE_AI) || (input->ai_mode == MODE_STRONG) || (input->ai_mode == MODE_SOFT);
}

/* Validate the two motor samples and mode-specific sensor input. */
bool ModeControl_InputValid(const mode_control_config_t *config, const mode_control_input_t *input, uint32_t now)
{
    uint8_t side;
    if ((input == NULL) || !input->motor_valid || !ModeControl_SensorInputValid(config, input, now))
    {
        return false;
    }
    for (side = 0U; side < MODE_CONTROL_SIDE_COUNT; side++)
    {
        if (((uint32_t)(now - input->received_ms[side]) > MODE_CONTROL_MAX_AGE_MS) ||
            ((config->mode != MODE_VELOCITY_TEST) && !isfinite(input->position_deg[side])) ||
            !isfinite(input->velocity_rpm[side]))
        {
            return false;
        }
    }
    if (config->mode == MODE_VELOCITY_TEST)
    {
        return ModeVelocityTest_WithinLimits(input);
    }
    return (config->mode != MODE_SINE_TEST) || ModeSineTest_WithinLimits(input);
}

/**
 * @brief 将本周期配置和输入复制到唯一算法上下文并计算公共参数。
 * @details 调用者已验证输入；
 * 写模式、挡位、物理上限、左右增益、位置/速度与姿态；
 * 先清 TL/TR 再调用 ModeLegacyPrepare，避免未执行的分支沿用上周期力矩。
 * @param config 已验证的挡位、幅值和左右增益配置。
 * @param input 已验证的位置 deg、速度 rpm、IMU 特征和探测活动标记。
 */
static void prepare_input(const mode_control_config_t *config, const mode_control_input_t *input)
{
    s_state.mode = (uint8_t)s_active;
    s_state.powerlevel_number = config->gear;
    s_state.MAX_tourque = config->maximum_torque_nm;
    s_state.requested_step_period = config->step_period_s;
    s_state.left_increment_k = config->left_increment;
    s_state.right_increment_k = config->right_increment;
    s_state.TX_ang_L = input->position_deg[0];
    s_state.TX_ang_R = input->position_deg[1];
    s_state.TX_speed_L = input->velocity_rpm[0];
    s_state.TX_speed_R = input->velocity_rpm[1];
    s_state.world_gyro_x = input->world_gyro_x_rad_s;
    s_state.imu_world_vel_z_radps_ave = input->world_gyro_z_average_rad_s;
    s_state.imu_world_y_vel_abs = input->world_y_velocity_abs;
    s_state.output_max_index_start = (uint8_t)input->posture;
    s_state.strong_output_max_index_start = (uint8_t)input->posture;
    s_state.speed_mode_swap_flag = input->probe_active;
    s_state.motorL_torque = 0.0F;
    s_state.motorR_torque = 0.0F;
    ModeLegacyPrepare(&s_state);
}

/**
 * @brief 只执行当前活动模式的一次计算。
 * @details 强/柔共用步态核心，偏弱共用侧别核心，演示返回两侧力矩；
 * AI 在外层已映射。
 * 锻炼/空模式不增加力矩，保留 prepare_input 清零结果；
 * 不发电机命令。
 * @param config 当前配置，演示分支读取挡位。
 * @param input 当前输入快照，演示分支读取位置及速度数组。
 */
static void run_active(const mode_control_config_t *config, const mode_control_input_t *input)
{
    float torque[MODE_CONTROL_SIDE_COUNT] = {0.0F, 0.0F};
    switch (s_active)
    {
    case MODE_STRONG:
    case MODE_SOFT:
        ModeGaitStep(&s_state);
        break;
    case MODE_ADJUST:
        ModeAdjustStep(&s_state);
        break;
    case MODE_SMALL:
        ModeSmallStep(&s_state);
        break;
    case MODE_LEFTWEAK:
    case MODE_RIGHTWEAK:
            ModeWeakStep(&s_state, s_active);
        break;
    case MODE_DEMO:
        ModeDemoStep(config->gear, input->position_deg, input->velocity_rpm, torque);
        s_state.motorL_torque = torque[0];
        s_state.motorR_torque = torque[1];
        break;
    default:
        /* Exercise formerly used KD. Normal modes now expose torque only. */
        break;
    }
}

/* 强/柔按上一完整步态的速度差均值分段插值变化量；其他模式用固定变化量。 */
/**
 * @brief 根据模式和上一步速度差生成力矩变化量约束。
 * @details 返回 N·m/10 ms 周期：强/柔按 abs(walk_speedRL_ave) 在 0..60..100 rpm 分段插值；
 * 锻炼为 10，其他为 0.6。
 * 仅返回参数，不修改力矩。
 * @return 本周期允许的力矩变化量，N·m/周期。
 */
static float rate_limit_per_cycle(void)
{
    float speed = fabsf(s_state.walk_speedRL_ave);
    if ((s_active != MODE_STRONG) && (s_active != MODE_SOFT))
    {
        return (s_active == MODE_EXERCISE) ? 10.0F : 0.6F;
    }
    if (speed < 60.0F)
    {
        return (s_state.motor_torque_rate_max - 0.05F) * speed / 60.0F + 0.05F;
    }
    if (speed < 100.0F)
    {
        return (s_state.motor_torque_rate_last_max - s_state.motor_torque_rate_max) * (speed - 60.0F) /
                   40.0F +
               s_state.motor_torque_rate_max;
    }
    return s_state.motor_torque_rate_last_max;
}

/**
 * @brief 在有效输入下生成一次模式力矩意图与约束。
 * @details 先清输出，校验失败复位并返回 false；
 * AI 仅允许强/柔子模式，实际模式变化时复位。
 * 输出 raw torque、物理上限与每周期 slew 参数，调用方须再经穿戴仲裁及执行器。
 * @param config 本周期模式、挡位及算法参数。
 * @param input 本周期只读传感器快照，时间戳为主控单调 ms。
 * @param now_ms 当前主控单调时间，ms。
 * @param output 写回原始两侧力矩、约束及有效位；非空时先整体清零。
 * @return 输出力矩有效返回 true；失败时不得发送此前保留的输出。
 */
bool ModeControl_Step(const mode_control_config_t *config, const mode_control_input_t *input, uint32_t now_ms,
                      mode_control_output_t *output)
{
    control_mode_t effective;
    if (output == NULL)
    {
        return false;
    }
    memset(output, 0, sizeof(*output));
    if (!ModeControl_ConfigValid(config) || !ModeControl_InputValid(config, input, now_ms))
    {
        ModeControl_Reset();
        return false;
    }
    effective = (config->mode == MODE_AI) ? input->ai_mode : config->mode;
    /* AI input validity is checked before selecting the effective mode. */
    if (!s_started || (effective != s_active))
    {
        ModeControl_Reset();
        s_active = effective;
        s_started = true;
    }
    if (effective == MODE_SINE_TEST)
    {
        return ModeSineTest_Step(input, config->maximum_torque_nm, now_ms, output);
    }
    if (effective == MODE_VELOCITY_TEST)
    {
        return ModeVelocityTest_Step(config, input, now_ms, output);
    }
    if ((effective == MODE_GAIT_ASSIST) || (effective == MODE_MANUAL_MIT))
    {
        return false; /* The task supplies the synchronized model result. */
    }
    prepare_input(config, input);
    run_active(config, input);
    s_state.last_TX_speed_L = s_state.speed_abs_mean_L;
    s_state.last_TX_speed_R = s_state.speed_abs_mean_R;
    /* 导出原始力矩意图及执行约束；这里尚未执行 slew、死区或右电机反号。 */
    output->torque_nm[0] = s_state.motorL_torque;
    output->torque_nm[1] = s_state.motorR_torque;
    output->filtered_velocity_rpm[0] = s_state.speed_abs_mean_L;
    output->filtered_velocity_rpm[1] = s_state.speed_abs_mean_R;
    output->gait_envelope = s_state.walk_torque_time_k;
    output->torque_limit_nm = fminf(config->maximum_torque_nm, fmaxf(0.0F, s_state.motor_torque_max));
    if (effective == MODE_DEMO)
    {
        output->torque_limit_nm = config->maximum_torque_nm;
    }
    output->slew_nm_per_cycle = rate_limit_per_cycle();
    output->produced_ms = now_ms;
    output->effective_mode = effective;
    output->valid = isfinite(output->torque_nm[0]) && isfinite(output->torque_nm[1]);
    return output->valid;
}

uint32_t ModeControl_GetStepNumber(void)
{
    return s_state.step_number;
}
