/*
 * 模式上下文复位，不进行实际力矩计算。
 * 清空旧相位、滤波历史、计时器及力矩输出，再恢复旧算法的必要初值和滤波系数。
 * 固定的默认倍率/系数随后与当周期输入共同参与各模式的 torque 公式。
 * 最后将 walk_torque_time_k 置零，表示尚无有效步态助力包络；不是向电机发送零力矩。
 * 本结构只有业务计算任务持有的一个静态实例，模式切换时重置，不保存多个模式的旧相位。
 */
#include "Control/mode_legacy_internal.h"
#include <string.h>
/**
 * @brief 恢复迁移上下文的初始运行状态。
 * @details 先清零全部历史和输出，再恢复权重及默认倍率；
 * 最后将包络系数置零。
 * 这里只初始化 RAM，不重新校准电机零位或向电机发送命令。
 * @param[out] state 待初始化的上下文；无需预先填充输入，函数将覆盖全部字段。
 * @note 直接更新：Motion_detection_threshold、Weaken_downward_pressure_k。
 * @note 直接更新：Weaken_downward_pressure_kk、Weaken_downward_pressure_kx。
 * @note 直接更新：ang_RL_k、ang_abs_mean_k_fast。
 * @note 直接更新：ang_abs_mean_k_slow、ang_abs_mean_kk。
 * @note 直接更新：climb_down_time_s、climb_stairs_k。
 * @note 直接更新：climb_target_k、climb_target_k_desired。
 * @note 直接更新：climb_up_time_s、imu_world_vel_z_k。
 * @note 直接更新：imu_world_z_k_min、last_imu_world_vel_z_k。
 * @note 直接更新：little_step_end_T、little_step_half_T。
 * @note 直接更新：little_step_status、little_step_trigger_status。
 * @note 直接更新：motor_torque_rate_max、strong_k。
 * @note 直接更新：walk_angRL_max_delta、walk_angRL_min_delta。
 * @note 直接更新：walk_speedRL_threshold、walk_torque_ang_vel_L_k。
 * @note 直接更新：walk_torque_ang_vel_R_k、walk_torque_correct_k。
 * @note 直接更新：walk_torque_k、walk_torque_time_k。
 * @note 直接更新：walk_torque_time_k1、walk_torque_time_t1。
 * @note 直接更新：walk_torque_time_t1_dt、walk_torque_time_t1_normal。
 * @note 直接更新：walk_torque_time_t2、walk_torque_time_t2_normal。
 * @note 直接更新：walk_torque_vel_abs_k、walk_torque_y_vel_abs_k。
 */
void ModeLegacyReset(mode_legacy_state_t *state)
{
    memset(state, 0, sizeof(*state));
    state->Motion_detection_threshold = 0.4F;
    state->Weaken_downward_pressure_k = 1.0F;
    state->Weaken_downward_pressure_kk = 1.0F;
    state->Weaken_downward_pressure_kx = 1.0F;
    state->ang_RL_k = 1.0F;
    state->ang_abs_mean_k_fast = 1.0F;
    state->ang_abs_mean_k_slow = 1.0F;
    state->ang_abs_mean_kk = 1.0F;
    state->climb_down_time_s = 0.3F;
    state->climb_stairs_k = 1.0F;
    state->climb_target_k = 1.5F;
    state->climb_target_k_desired = 1.0F;
    state->climb_up_time_s = 0.5F;
    state->imu_world_vel_z_k = 1.0F;
    state->imu_world_z_k_min = 0.2F;
    state->last_imu_world_vel_z_k = 1.0F;
    state->little_step_end_T = 0.8F;
    state->little_step_half_T = 0.6F;
    {
        static const float values[LITTLESTEP_FILTERWINDOW_LENGTH] = {-0.01F, -0.05F, -0.05F, -0.07F, -0.1F};
        memcpy(state->little_step_jointvel_diff_filterwindow, values, sizeof(values));
    }
    {
        static const float values[LITTLESTEP_FILTERWINDOW_LENGTH] = {-0.01F, -0.06F, -0.11F, -0.18F, -0.28F};
        memcpy(state->little_step_jointvel_filterwindow, values, sizeof(values));
    }
    state->little_step_status = LITTLESTEP_RESET;
    state->little_step_trigger_status = LITTLESTEP_RESET;
    state->motor_torque_rate_max = 0.5F;
    state->strong_k = 1.0F;
    state->walk_angRL_max_delta = 25.0F;
    state->walk_angRL_min_delta = 25.0F;
    state->walk_speedRL_threshold = -5.0F;
    state->walk_torque_ang_vel_L_k = 1.0F;
    state->walk_torque_ang_vel_R_k = 1.0F;
    state->walk_torque_correct_k = 1.0F;
    state->walk_torque_k = 0.3F;
    state->walk_torque_time_k = 1.0F;
    state->walk_torque_time_k1 = 1.0F;
    state->walk_torque_time_t1 = 0.25F;
    state->walk_torque_time_t1_dt = 0.3F;
    state->walk_torque_time_t1_normal = 0.5F;
    state->walk_torque_time_t2 = 2.0F;
    state->walk_torque_time_t2_normal = 2.0F;
    state->walk_torque_vel_abs_k = 1.0F;
    state->walk_torque_y_vel_abs_k = 1.0F;
    state->walk_torque_time_k = 0.0F;
}
