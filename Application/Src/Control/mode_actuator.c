/*
 * 模式与穿戴意图的唯一 MIT 构造出口。
 * 正常周期选择 mode->torque_nm；仅穿戴探测 override_mode 时选择 wear->torque_nm。
 * 力矩处理顺序：幅值钳位 -> 相邻周期变化量钳位 -> 再次幅值钳位 -> 0.4 N·m 死区。
 * 第二次幅值钳位确保物理上限调低时立即生效，不因渐变过程继续超限。
 * 保存的是死区处理前的力矩，避免小变化量始终无法累计越过死区。
 * 普通模式的力矩按 S2 校准坐标转换，穿戴探测沿用探测前馈与速度的符号关系。
 * 正常 MIT 为 (torque, 0, 0, 0, 0)；穿戴探测为 (torque, 0, velocity, 0, kd)。
 * 本处只限制前馈力矩；探测 KD 所产生的闭环总力矩还须由电机端限流/限矩保证。
 * 无效、过期、穿戴抑制或构帧失败时返回 false，调用方执行停止，不继续使用旧帧。
 */
#include "mode_actuator.h"
#include "local_mode_config.h"
#include "mode_register_port.h"
#include "canfd_tx_task.h"
#include <math.h>
#include <stddef.h>
#include <string.h>

#define ACTUATOR_DEADBAND_NM 0.4F
#define ACTUATOR_PROBE_MAX_RAD_S 0.5F
#define ACTUATOR_PROBE_MAX_KD 4.0F
static float s_last_torque[MODE_CONTROL_SIDE_COUNT];
static control_mode_t s_last_mode = MODE_EMPTY;
static bool s_last_probe;

/**
 * @brief 清除执行器保存的前周期力矩和输出类型。
 * @details 复位为零力矩、空模式、非探测，使下一次合法输出从新的变化量基准开始；
 * 不会自动发送零帧。
 */
void ModeActuator_Reset(void)
{
    memset(s_last_torque, 0, sizeof(s_last_torque));
    s_last_mode = MODE_EMPTY;
    s_last_probe = false;
}

/* 所有模式及探测统一执行：先硬限幅，再限制每周期变化量，最后重新确保硬上限。 */
/**
 * @brief 将请求力矩转换为受幅值和每周期变化量约束的值。
 * @details 输入 torque/limit/previous/rate 单位均为 N·m（rate 是每周期变化量）。
 * 先限 +/-limit，再限 previous +/-rate，再限 +/-limit；
 * 返回值不含死区，也不修改历史。
 * @param torque 当前算法请求力矩，N·m。
 * @param limit 非负的本周期硬幅值上限，N·m。
 * @param previous 上周期死区处理前的受限力矩，N·m。
 * @param rate 允许的单周期变化量，N·m/周期，不是每秒速率。
 * @return 经过硬幅值及变化量限制、尚未过死区的力矩，N·m。
 */
static float limit_torque(float torque, float limit, float previous, float rate)
{
    float bounded = fminf(limit, fmaxf(-limit, torque));
    bounded = fminf(previous + rate, fmaxf(previous - rate, bounded));
    /* Reapply hard limit when the configured limit decreases. */
    bounded = fminf(limit, fmaxf(-limit, bounded));
    return bounded;
}

/**
 * @brief 校验穿戴覆盖命令是否允许进入执行器。
 * @details 非覆盖模式直接返回 true；
 * 覆盖时必须为 PROBING，双侧力矩/速度/KD 有限，速度绝对值<=0.5 rad/s，0<=KD<=4。
 * 只校验，不修改 wear。
 * @param wear 穿戴检测输出，只读；覆盖时检查速度/KD/力矩及状态。
 * @return 无覆盖或覆盖参数合法时返回 true。
 */
static bool probe_valid(const wear_output_t *wear)
{
    uint8_t side;
    if (!wear->override_mode)
    {
        return true;
    }
    if (wear->state != WEAR_PROBING)
    {
        return false;
    }
    for (side = 0U; side < MODE_CONTROL_SIDE_COUNT; side++)
    {
        if (!isfinite(wear->torque_nm[side]) || !isfinite(wear->velocity_rad_s[side]) ||
            !isfinite(wear->kd[side]) || (wear->kd[side] < 0.0F) ||
            (wear->kd[side] > ACTUATOR_PROBE_MAX_KD) ||
            (fabsf(wear->velocity_rad_s[side]) > ACTUATOR_PROBE_MAX_RAD_S))
        {
            return false;
        }
    }
    return true;
}

/**
 * @brief 将模式/探测意图变成一对合法 MIT 帧。
 * @details 检查数据、期限与探测范围后选择覆盖源，处理幅值、slew、死区和左右方向。
 * 正常四项为零，探测允许速度/KD；
 * 成功后保存死区前历史。
 * 返回 false 时调用方必须执行停止，不能复用旧帧。
 * @param mode 只读模式力矩意图、物理上限、变化量参数与生成时间。
 * @param wear 只读穿戴覆盖或抑制意图。
 * @param now_ms 当前单调时间，ms，用于拒绝过期计算结果。
 * @param frames 写回左右 MIT 帧；只有返回 true 时整对帧才可提交。
 * @return 整对帧构造成功返回 true；失败时输出数组不保证完整。
 */
bool ModeActuator_BuildRegisters(const mode_control_output_t *mode, const wear_output_t *wear, uint32_t now_ms,
                                 mode_command_registers_t commands[MODE_CONTROL_SIDE_COUNT])
{
    uint8_t side;
    float next[MODE_CONTROL_SIDE_COUNT];
    if ((mode == NULL) || (wear == NULL) || (commands == NULL) || !mode->valid || wear->inhibit ||
        ((uint32_t)(now_ms - mode->produced_ms) > MODE_CONTROL_MAX_AGE_MS))
    {
        ModeActuator_Reset();
        return false;
    }
    if ((mode->effective_mode == MODE_VELOCITY_TEST) || (mode->effective_mode == MODE_GAIT_ASSIST))
    {
        ModeActuator_Reset();
        const bool paired = mode->effective_mode == MODE_GAIT_ASSIST;
        if (wear->override_mode || !isfinite(mode->torque_limit_nm) || (mode->torque_limit_nm < 0.0F) ||
            (paired && (mode->torque_nm[0] != -mode->torque_nm[1])))
        {
            return false;
        }
        for (side = 0U; side < MODE_CONTROL_SIDE_COUNT; ++side)
        {
            const float torque = mode->torque_nm[side];
            if (!isfinite(torque) || (fabsf(torque) > mode->torque_limit_nm) ||
                ((!paired) && (torque > 0.0F)))
            {
                return false;
            }
            const float direction = (side == 0U) ? S2_LOCAL_LEFT_JOINT_DIRECTION : S2_LOCAL_RIGHT_JOINT_DIRECTION;
            const float native = paired && (torque != 0.0F) ?
                                 direction * torque : torque;
            commands[side] = (mode_command_registers_t){native, 0.0F, 0.0F, 0.0F, 0.0F};
        }
        return true;
    }
    if (mode->effective_mode == MODE_SINE_TEST)
    {
        ModeActuator_Reset();
        if (wear->override_mode || !(mode->mit_kp > 0.0F) || !isfinite(mode->mit_kp) ||
            !isfinite(mode->mit_kd) || (mode->mit_kd < 0.0F))
        {
            return false;
        }
        for (side = 0U; side < MODE_CONTROL_SIDE_COUNT; side++)
        {
            if (!isfinite(mode->mit_position_rad[side]) || !isfinite(mode->mit_velocity_rad_s[side]))
            {
                return false;
            }
            commands[side] = (mode_command_registers_t){0.0F, mode->mit_position_rad[side],
                mode->mit_velocity_rad_s[side], mode->mit_kp, mode->mit_kd};
        }
        return true;
    }
    if (!isfinite(mode->torque_limit_nm) || (mode->torque_limit_nm < 0.0F) ||
        !isfinite(mode->slew_nm_per_cycle) || (mode->slew_nm_per_cycle <= 0.0F) ||
        !isfinite(mode->torque_nm[0]) || !isfinite(mode->torque_nm[1]) || !probe_valid(wear))
    {
        ModeActuator_Reset();
        return false;
    }
    if ((s_last_mode != mode->effective_mode) || (s_last_probe != wear->override_mode))
    {
        ModeActuator_Reset();
    }
    for (side = 0U; side < MODE_CONTROL_SIDE_COUNT; side++)
    {
        float requested = wear->override_mode ? wear->torque_nm[side] : mode->torque_nm[side];
        float kd = wear->override_mode ? wear->kd[side] : 0.0F;
        float transmitted;
        next[side] =
            limit_torque(requested, mode->torque_limit_nm, s_last_torque[side], mode->slew_nm_per_cycle);
        /* 死区只作用于发送值；next 仍保留连续累计结果供下一周期变化量限制使用。 */
        transmitted = (fabsf(next[side]) <= ACTUATOR_DEADBAND_NM) ? 0.0F : next[side];
        const float direction = (side == 0U) ? S2_LOCAL_LEFT_JOINT_DIRECTION : S2_LOCAL_RIGHT_JOINT_DIRECTION;
        /* The probe feed-forward is expressed in the opposite direction to the probe's velocity. */
        const float torque = wear->override_mode ? -transmitted : transmitted;
        const float native_torque = (torque == 0.0F) ? 0.0F : direction * torque;
        const float native_speed = wear->override_mode ? direction * wear->velocity_rad_s[side] : 0.0F;
        commands[side] = (mode_command_registers_t){native_torque, 0.0F, native_speed, 0.0F, kd};
    }
    memcpy(s_last_torque, next, sizeof(next));
    s_last_mode = mode->effective_mode;
    s_last_probe = wear->override_mode;
    return true;
}

bool ModeActuator_Build(const mode_control_output_t *mode, const wear_output_t *wear, uint32_t now_ms,
                        bsp_canfd_frame_t frames[MODE_CONTROL_SIDE_COUNT])
{
    mode_command_registers_t commands[MODE_CONTROL_SIDE_COUNT];
    if ((frames == NULL) || !ModeActuator_BuildRegisters(mode, wear, now_ms, commands))
    {
        ModeActuator_Reset();
        return false;
    }
    for (uint8_t side = 0U; side < MODE_CONTROL_SIDE_COUNT; side++)
    {
        const uint8_t node = (side == 0U) ? CANFD_TX_MOTOR_NODE_LEFT : CANFD_TX_MOTOR_NODE_RIGHT;
        const mode_command_registers_t *command = &commands[side];
        if (!CANFD_MasterBuildMIT(node, command->torque_nm, command->position_rad,
                                  command->velocity_rad_s, command->kp, command->kd, &frames[side]))
        {
            ModeActuator_Reset();
            return false;
        }
    }
    return true;
}
