/* phase_N 仅为旧深层代码的拆分编号，不是执行次序或真实状态机阶段。 */
/*
 * 强力/柔和模式：步态驱动的力矩计算。
 * 输入单位：关节角度 deg，速度 rpm，时间 s；motorL/R_torque 为算法坐标下的 N·m。
 * 计算链：左右角差/速度差触发切相 -> 锁存本步摆角和时长 -> 时间包络及摆角修正
 *         -> 主侧力矩 -> 另一侧配合 -> 转向/爬楼倍率 -> 速度附加力矩。
 * 主侧基础公式：T = Kgear * Atrigger * Kposition * Ktime * Kzero * Kangle。
 *   Kgear = walk_torque_k，挡位对应的角度转力矩增益；
 *   Atrigger = 右主相位的 -walk_angRL_min，或左主相位的 walk_angRL_max；
 *   Kposition = walk_torque_correct_k，当前角差相对于对侧锁存摆角的修正；
 *   Ktime = walk_torque_time_k，先升后降的时间包络；
 *   Kzero = walk_torque_damping_k，角差持续落在零区时的衰减；
 *   Kangle = ang_abs_mean_k，由触发摆角及左右相对摆角计算，非旧角差均值。
 * 柔和模式额外乘 down_t_k：离开触发极值不足 5 deg 时为 0.2，至 10 deg 渐增为 1。
 * 其余 ang_vel/time_k1/vel_abs 占位系数在当前实现中为 1。
 * 默认另一侧力矩 = -主侧力矩；强力还将主侧乘 strong_k（当前默认 1）。
 * 最后先乘转向、爬楼倍率，再加 clamp(本侧 rpm / 20, -0.4, 0.4) N·m。
 * 本文件不执行最终幅值/变化量/死区/电机方向处理，这些由 mode_actuator.c 完成。
 * Weaken_downward_pressure_* 和 world_y 对应的部分旧系数未实际乘入最终力矩。
 */
/* Extracted from X1 task_motor.c; equations preserved, state isolated. */
#include "Control/mode_legacy_internal.h"

/**
 * @brief 清零旧姿态相关速度阈值目标。
 * @details 调用前已判定姿态类别；
 * 仅更新旧 threshold_k 链，实际切相阈值另由关节角度决定。
 * @param[in,out] state 业务任务独占的模式上下文；输入快照已准备，时间单位 s，力矩单位 N·m。
 * @note 直接更新：walk_speedRL_threshold_k。
 */
static void ModeGaitStep_phase_1(mode_legacy_state_t *state)
{
    state->walk_speedRL_threshold_k = 0;
}

/**
 * @brief 将旧速度阈值按每周期 0.05 向负方向平滑。
 * @details 从 last_walk_speedRL_threshold_k 减去 WALK_SPEEDRL_COFFICIENT，低于 -5 时钳位；
 * 不直接生成力矩。
 * @param[in,out] state 业务任务独占的模式上下文；输入快照已准备，时间单位 s，力矩单位 N·m。
 * @note 直接更新：walk_speedRL_threshold_k。
 */
static void ModeGaitStep_phase_2(mode_legacy_state_t *state)
{
    state->walk_speedRL_threshold_k = state->last_walk_speedRL_threshold_k - WALK_SPEEDRL_COFFICIENT;
    if (state->walk_speedRL_threshold_k < (-5))
    {
        state->walk_speedRL_threshold_k = -5;
    }
}

/**
 * @brief 强力模式右关节非负时，将实际切相速度阈值置零。
 * @details 由调用者保证当前选择右关节作为阈值计算依据，角度单位 deg、阈值单位 rpm。
 * @param[in,out] state 业务任务独占的模式上下文；输入快照已准备，时间单位 s，力矩单位 N·m。
 * @note 直接更新：walk_speedRL_threshold。
 */
static void ModeGaitStep_phase_3(mode_legacy_state_t *state)
{
    state->walk_speedRL_threshold = 0;
}

/**
 * @brief 按右关节负角度计算强力模式切相速度阈值。
 * @details -40 < angle < 0 时为 -0.125*abs(angle)，其他进入本分支的角度设为 -5 rpm；
 * 非负角度由调用者处理。
 * @param[in,out] state 业务任务独占的模式上下文；输入快照已准备，时间单位 s，力矩单位 N·m。
 * @note 直接更新：walk_speedRL_threshold。
 */
static void ModeGaitStep_phase_4(mode_legacy_state_t *state)
{
    if ((state->lingzu_angRcorrect > (-40)) && (state->lingzu_angRcorrect < 0))
    {
        state->walk_speedRL_threshold = ((-0.125F) * fabsf(state->lingzu_angRcorrect)) + 0.0F;
    }
    else
    {
        state->walk_speedRL_threshold = -5.0F;
    }
}

/**
 * @brief 强力模式左关节非负时，将实际切相速度阈值置零。
 * @details 作用与右侧对应分支相同；
 * 本函数只写阈值，不改变步态相位或力矩。
 * @param[in,out] state 业务任务独占的模式上下文；输入快照已准备，时间单位 s，力矩单位 N·m。
 * @note 直接更新：walk_speedRL_threshold。
 */
static void ModeGaitStep_phase_5(mode_legacy_state_t *state)
{
    state->walk_speedRL_threshold = 0;
}

/**
 * @brief 按左关节负角度计算强力模式切相速度阈值。
 * @details -40 < angle < 0 时为 -0.125*abs(angle)，其余进入本分支的角度设为 -5 rpm。
 * @param[in,out] state 业务任务独占的模式上下文；输入快照已准备，时间单位 s，力矩单位 N·m。
 * @note 直接更新：walk_speedRL_threshold。
 */
static void ModeGaitStep_phase_6(mode_legacy_state_t *state)
{
    if ((state->lingzu_angLcorrect > (-40)) && (state->lingzu_angLcorrect < 0))
    {
        state->walk_speedRL_threshold = ((-0.125F) * fabsf(state->lingzu_angLcorrect)) + 0.0F;
    }
    else
    {
        state->walk_speedRL_threshold = -5.0F;
    }
}

/**
 * @brief 将旧速度阈值平滑量限制到下界 -5。
 * @details 调用方已判断平滑结果越界；
 * 这是旧 threshold_k 链，并非最终实际切相阈值。
 * @param[in,out] state 业务任务独占的模式上下文；输入快照已准备，时间单位 s，力矩单位 N·m。
 * @note 直接更新：walk_speedRL_threshold_k。
 */
static void ModeGaitStep_phase_7(mode_legacy_state_t *state)
{
    state->walk_speedRL_threshold_k = -5;
}

/**
 * @brief 将旧速度阈值向零方向平滑，最高不超过零。
 * @details 计算 last_threshold + 0.05，再钳位到 0；
 * 只修改旧阈值中间量。
 * @param[in,out] state 业务任务独占的模式上下文；输入快照已准备，时间单位 s，力矩单位 N·m。
 * @note 直接更新：walk_speedRL_threshold_k。
 */
static void ModeGaitStep_phase_8(mode_legacy_state_t *state)
{
    state->walk_speedRL_threshold_k = state->last_walk_speedRL_threshold_k + WALK_SPEEDRL_COFFICIENT;
    if (state->walk_speedRL_threshold_k >= 0)
    {
        state->walk_speedRL_threshold_k = 0;
    }
}

/**
 * @brief 柔和模式右关节非负时，将实际切相速度阈值置零。
 * @details 由调用者选择当前右关节分支；
 * 与强力的差别主要在负角度区间的斜率和下界。
 * @param[in,out] state 业务任务独占的模式上下文；输入快照已准备，时间单位 s，力矩单位 N·m。
 * @note 直接更新：walk_speedRL_threshold。
 */
static void ModeGaitStep_phase_9(mode_legacy_state_t *state)
{
    state->walk_speedRL_threshold = 0;
}

/**
 * @brief 按右关节负角度计算柔和模式实际切相阈值。
 * @details -40 < angle < 0 时为 -0.05*abs(angle)，其余进入本分支的角度设为 -2 rpm。
 * @param[in,out] state 业务任务独占的模式上下文；输入快照已准备，时间单位 s，力矩单位 N·m。
 * @note 直接更新：walk_speedRL_threshold。
 */
static void ModeGaitStep_phase_10(mode_legacy_state_t *state)
{
    if ((state->lingzu_angRcorrect > (-40.0F)) && (state->lingzu_angRcorrect < 0))
    {
        state->walk_speedRL_threshold = (-0.05F) * fabsf(state->lingzu_angRcorrect);
    }
    else
    {
        state->walk_speedRL_threshold = -2.0F;
    }
}

/**
 * @brief 柔和模式左关节非负时，将实际切相速度阈值置零。
 * @details 只写实际速度阈值，不修改正常模式的增益、包络或输出力矩。
 * @param[in,out] state 业务任务独占的模式上下文；输入快照已准备，时间单位 s，力矩单位 N·m。
 * @note 直接更新：walk_speedRL_threshold。
 */
static void ModeGaitStep_phase_11(mode_legacy_state_t *state)
{
    state->walk_speedRL_threshold = 0;
}

/**
 * @brief 按左关节负角度计算柔和模式实际切相阈值。
 * @details -40 < angle < 0 时为 -0.05*abs(angle)，其余进入本分支的角度设为 -2 rpm。
 * @param[in,out] state 业务任务独占的模式上下文；输入快照已准备，时间单位 s，力矩单位 N·m。
 * @note 直接更新：walk_speedRL_threshold。
 */
static void ModeGaitStep_phase_12(mode_legacy_state_t *state)
{
    if ((state->lingzu_angLcorrect > (-40.0F)) && (state->lingzu_angLcorrect < 0))
    {
        state->walk_speedRL_threshold = (-0.05F) * fabsf(state->lingzu_angLcorrect);
    }
    else
    {
        state->walk_speedRL_threshold = -2.0F;
    }
}

/**
 * @brief 限制负角差触发值相对上次向正方向跳变的幅度。
 * @details 调用前已发现新值比上次大超过 40 deg；
 * 将本步锁存值改为 last_min + 40 deg。
 * @param[in,out] state 业务任务独占的模式上下文；输入快照已准备，时间单位 s，力矩单位 N·m。
 * @note 直接更新：walk_angRL_min。
 */
static void ModeGaitStep_phase_13(mode_legacy_state_t *state)
{
    state->walk_angRL_min = state->walk_angRL_min_last + 40.0F;
}

/**
 * @brief 由右侧触发角度计算包络上升时间的基准。
 * @details 调用前 abs(right_angle) < 45 deg；
 * 基准为 0.6 - 0.3*abs(angle)/45 s，随后再乘 abs(angle)/80。
 * @param[in,out] state 业务任务独占的模式上下文；输入快照已准备，时间单位 s，力矩单位 N·m。
 * @note 直接更新：walk_torque_time_t1_dt。
 */
static void ModeGaitStep_phase_14(mode_legacy_state_t *state)
{
    state->walk_torque_time_t1_dt = (((0.3F - 0.6F) / 45.0F) * fabsf(state->lingzu_angRcorrect)) + 0.6F;
}

/**
 * @brief 计算旧世界 Y 运动特征对应的倍率。
 * @details 特征小于 4 时 K=0.4+0.6*feature/4；
 * 该旧系数目前未乘入最终力矩。
 * @param[in,out] state 业务任务独占的模式上下文；输入快照已准备，时间单位 s，力矩单位 N·m。
 * @note 直接更新：walk_torque_y_vel_abs_k。
 */
static void ModeGaitStep_phase_15(mode_legacy_state_t *state)
{
    state->walk_torque_y_vel_abs_k = (((1.0F - 0.4F) / 4.0F) * state->imu_world_y_vel_abs) + 0.4F;
}

/**
 * @brief 将旧世界 Y 运动特征倍率设为 1。
 * @details 用于旧特征饱和分支；
 * 该字段目前没有最终力矩消费者。
 * @param[in,out] state 业务任务独占的模式上下文；输入快照已准备，时间单位 s，力矩单位 N·m。
 * @note 直接更新：walk_torque_y_vel_abs_k。
 */
static void ModeGaitStep_phase_16(mode_legacy_state_t *state)
{
    state->walk_torque_y_vel_abs_k = 1.0F;
}

/**
 * @brief 将步态切相计数钳位到旧饱和值。
 * @details 调用前计数已增加并达到 4294967290，直接写入该值以保留旧边界行为；
 * 不是时间计数。
 * @param[in,out] state 业务任务独占的模式上下文；输入快照已准备，时间单位 s，力矩单位 N·m。
 * @note 直接更新：step_number。
 */
static void ModeGaitStep_phase_17(mode_legacy_state_t *state)
{
    state->step_number = 4294967290;
}

/**
 * @brief 较大历史正摆角下，采用 20 deg 的正向跳变上限。
 * @details 调用方已经判断 abs(last_max) > 45 deg；
 * 用于限制本步触发幅值变化。
 * @param[in,out] state 业务任务独占的模式上下文；输入快照已准备，时间单位 s，力矩单位 N·m。
 * @note 直接更新：walk_angRL_max_delta。
 */
static void ModeGaitStep_phase_18(mode_legacy_state_t *state)
{
    state->walk_angRL_max_delta = 20.0F;
}

/**
 * @brief 较小历史正摆角下，按角度计算正向跳变上限。
 * @details delta = 40 - 20*abs(last_max)/45 deg；
 * 在历史摆角增大时将允许变化从 40 降至 20 deg。
 * @param[in,out] state 业务任务独占的模式上下文；输入快照已准备，时间单位 s，力矩单位 N·m。
 * @note 直接更新：walk_angRL_max_delta。
 */
static void ModeGaitStep_phase_19(mode_legacy_state_t *state)
{
    state->walk_angRL_max_delta = (((20.0F - 40.0F) / 45.0F) * fabsf(state->walk_angRL_max_last)) + 40.0F;
}

/**
 * @brief 钳位本步正角差触发值的增加幅度。
 * @details 调用前新 max 比 last_max 增加超过 delta；
 * 写为 last_max + delta，随后由调用者锁存历史。
 * @param[in,out] state 业务任务独占的模式上下文；输入快照已准备，时间单位 s，力矩单位 N·m。
 * @note 直接更新：walk_angRL_max。
 */
static void ModeGaitStep_phase_20(mode_legacy_state_t *state)
{
    state->walk_angRL_max = state->walk_angRL_max_last + state->walk_angRL_max_delta;
}

/**
 * @brief 限制本步正角差触发值向负方向跳变。
 * @details 若 new_max - last_max < -40 deg，改为 last_max - 40 deg；
 * 否则保持原值。
 * @param[in,out] state 业务任务独占的模式上下文；输入快照已准备，时间单位 s，力矩单位 N·m。
 * @note 直接更新：walk_angRL_max。
 */
static void ModeGaitStep_phase_21(mode_legacy_state_t *state)
{
    if ((state->walk_angRL_max - state->walk_angRL_max_last) < (-40.0F))
    {
        state->walk_angRL_max = state->walk_angRL_max_last - 40.0F;
    }
}

/**
 * @brief 由左侧触发角度生成本步候选包络时刻。
 * @details 先取上升基准 0.3 s，abs(angle)<45 时改为 0.6-0.3*abs(angle)/45；
 * t1=基准*abs(angle)/80，t2=2*abs(angle)/80。
 * @param[in,out] state 业务任务独占的模式上下文；输入快照已准备，时间单位 s，力矩单位 N·m。
 * @note 直接更新：walk_torque_time_t1_dt、walk_torque_time_t1_normal。
 * @note 直接更新：walk_torque_time_t2_normal。
 */
static void ModeGaitStep_phase_22(mode_legacy_state_t *state)
{
    state->walk_torque_time_t1_dt = 0.3F;
    if (fabsf(state->lingzu_angLcorrect) < 45.0F)
    {
        state->walk_torque_time_t1_dt = (((0.3F - 0.6F) / 45.0F) * fabsf(state->lingzu_angLcorrect)) + 0.6F;
    }
    state->walk_torque_time_t1_normal =
        (state->walk_torque_time_t1_dt / 80.0F) * fabsf(state->lingzu_angLcorrect);
    state->walk_torque_time_t2_normal = (2.0F / 80.0F) * fabsf(state->lingzu_angLcorrect);
}

/**
 * @brief 按旧世界 Y 运动特征更新倍率并处理饱和。
 * @details feature<4 时 K=0.4+0.6*feature/4，否则 K=1；
 * 该倍率目前未实际乘入力矩。
 * @param[in,out] state 业务任务独占的模式上下文；输入快照已准备，时间单位 s，力矩单位 N·m。
 * @note 直接更新：walk_torque_y_vel_abs_k。
 */
static void ModeGaitStep_phase_23(mode_legacy_state_t *state)
{
    if (state->imu_world_y_vel_abs < 4.0F)
    {
        state->walk_torque_y_vel_abs_k = (((1.0F - 0.4F) / 4.0F) * state->imu_world_y_vel_abs) + 0.4F;
    }
    else
    {
        state->walk_torque_y_vel_abs_k = 1.0F;
    }
}

/**
 * @brief 将旧世界 Y 运动特征倍率恢复为 1。
 * @details 用于不需要该特征修正的姿态分支；
 * 当前仅保留旧计算链。
 * @param[in,out] state 业务任务独占的模式上下文；输入快照已准备，时间单位 s，力矩单位 N·m。
 * @note 直接更新：walk_torque_y_vel_abs_k。
 */
static void ModeGaitStep_phase_24(mode_legacy_state_t *state)
{
    state->walk_torque_y_vel_abs_k = 1.0F;
}

/**
 * @brief 让持续零角差时的力矩衰减系数线性下降。
 * @details 仅在零区计时 0.1 < t <= 0.3 s 时调用；
 * Kzero=1.5-5*t，从 1 降至 0。
 * @param[in,out] state 业务任务独占的模式上下文；输入快照已准备，时间单位 s，力矩单位 N·m。
 * @note 直接更新：walk_torque_damping_k。
 */
static void ModeGaitStep_phase_25(mode_legacy_state_t *state)
{
    state->walk_torque_damping_k = ((-5) * state->walk_ang_time) + 1.5F;
}

/**
 * @brief 将持续零角差后的力矩衰减系数清零。
 * @details 调用方已判断零区计时超过 0.3 s；
 * 最终主侧乘积因此被抑制，速度附加项另算。
 * @param[in,out] state 业务任务独占的模式上下文；输入快照已准备，时间单位 s，力矩单位 N·m。
 * @note 直接更新：walk_torque_damping_k。
 */
static void ModeGaitStep_phase_26(mode_legacy_state_t *state)
{
    state->walk_torque_damping_k = 0;
}

/**
 * @brief 计算右侧触发摆角在 45..80 deg 区间的混合权重。
 * @details weight=(80-abs(right_trigger_angle))/35，用于在递增和递减摆角系数之间插值。
 * @param[in,out] state 业务任务独占的模式上下文；输入快照已准备，时间单位 s，力矩单位 N·m。
 * @note 直接更新：ang_abs_mean_kk。
 */
static void ModeGaitStep_phase_27(mode_legacy_state_t *state)
{
    state->ang_abs_mean_kk =
        (((0.0F - 1.0F) / (80.0F - 45.0F)) * (fabsf(state->walk_angR_min) - 45.0F)) + 1.0F;
}

/**
 * @brief 将右侧大摆角区间的混合权重置零。
 * @details 调用前 abs(right_trigger_angle)>=80 deg，后续只保留递增分量；
 * 本函数不直接写力矩。
 * @param[in,out] state 业务任务独占的模式上下文；输入快照已准备，时间单位 s，力矩单位 N·m。
 * @note 直接更新：ang_abs_mean_kk。
 */
static void ModeGaitStep_phase_28(mode_legacy_state_t *state)
{
    state->ang_abs_mean_kk = 0;
}

/**
 * @brief 右主相位按当前角差计算正弦位置修正系数。
 * @details 调用者保证 -max < angle_diff < 0；
 * Kposition=0.7*sin(0.5*PI*angle_diff/(-max))+0.3。
 * @param[in,out] state 业务任务独占的模式上下文；输入快照已准备，时间单位 s，力矩单位 N·m。
 * @note 直接更新：walk_torque_correct_k。
 */
static void ModeGaitStep_phase_29(mode_legacy_state_t *state)
{
    state->walk_torque_correct_k =
        (0.7F * sinf(((0.5F * PI) * state->lingzu_angRL) / (-state->walk_angRL_max))) + 0.3F;
}

/**
 * @brief 右主相位在其余角差区间取位置修正下限 0.3。
 * @details 不在正弦插值区且未达到完整修正条件时调用；
 * 该值乘入主侧基础力矩。
 * @param[in,out] state 业务任务独占的模式上下文；输入快照已准备，时间单位 s，力矩单位 N·m。
 * @note 直接更新：walk_torque_correct_k。
 */
static void ModeGaitStep_phase_30(mode_legacy_state_t *state)
{
    state->walk_torque_correct_k = 0.3F;
}

/* 柔和模式右主相位：在强力基础乘积上额外乘下压渐入 down_t_k。 */
/**
 * @brief 计算柔和模式右主相位的渐入力矩。
 * @details d=当前角差-min；
 * d<5 时 down=0.2，5<=d<10 时 down=0.16*d-0.6，其余为 1；
 * 再乘完整右侧基础力矩。
 * @param[in,out] state 业务任务独占的模式上下文；输入快照已准备，时间单位 s，力矩单位 N·m。
 * @note 直接更新：walk_angRL_min_distance、down_t_k。
 * @note 直接更新：motorR_torque。
 */
static void ModeGaitStep_phase_31(mode_legacy_state_t *state)
{
    state->walk_angRL_min_distance = state->lingzu_angRL - state->walk_angRL_min;
    if (state->walk_angRL_min_distance < 5.0F)
    {
        state->down_t_k = 0.2F;
    }
    else if ((state->walk_angRL_min_distance >= 5.0F) && (state->walk_angRL_min_distance < 10.0F))
    {
        state->down_t_k = (0.16F * state->walk_angRL_min_distance) - 0.6F;
    }
    else
    {
        state->down_t_k = 1.0F;
    }
    state->motorR_torque =
        ((((((((state->walk_torque_ang_vel_R_k * state->walk_torque_time_k1) * state->walk_torque_vel_abs_k) *
              state->down_t_k) *
             state->walk_torque_k) *
            (-state->walk_angRL_min)) *
           state->walk_torque_correct_k) *
          state->walk_torque_time_k) *
         state->walk_torque_damping_k) *
        state->ang_abs_mean_k;
}

/**
 * @brief 将旧右侧下压力角度分量设为零。
 * @details 右角度大于零时调用；
 * 属于旧削弱链，最终未实际用于力矩。
 * @param[in,out] state 业务任务独占的模式上下文；输入快照已准备，时间单位 s，力矩单位 N·m。
 * @note 直接更新：Weaken_downward_pressure_kk。
 */
static void ModeGaitStep_phase_32(mode_legacy_state_t *state)
{
    state->Weaken_downward_pressure_kk = 0;
}

/**
 * @brief 按右关节负角度计算旧下压力角度分量。
 * @details Kangle_legacy=-right_angle/120；
 * 调用者负责区间分派，最终旧削弱结果未用于力矩。
 * @param[in,out] state 业务任务独占的模式上下文；输入快照已准备，时间单位 s，力矩单位 N·m。
 * @note 直接更新：Weaken_downward_pressure_kk。
 */
static void ModeGaitStep_phase_33(mode_legacy_state_t *state)
{
    state->Weaken_downward_pressure_kk = (-state->lingzu_angRcorrect) / 120.0F;
}

/**
 * @brief 将旧下压力速度混合权重设为 1。
 * @details 旧相对速度绝对均值达到 50 rpm 时调用；
 * 只影响无最终消费者的旧削弱链。
 * @param[in,out] state 业务任务独占的模式上下文；输入快照已准备，时间单位 s，力矩单位 N·m。
 * @note 直接更新：Weaken_downward_pressure_kx。
 */
static void ModeGaitStep_phase_34(mode_legacy_state_t *state)
{
    state->Weaken_downward_pressure_kx = 1.0F;
}

/**
 * @brief 按速度平方计算旧下压力混合权重。
 * @details Kspeed_legacy=speed_abs_mean^2/50^2；
 * 调用前速度均值不足 50 rpm。
 * @param[in,out] state 业务任务独占的模式上下文；输入快照已准备，时间单位 s，力矩单位 N·m。
 * @note 直接更新：Weaken_downward_pressure_kx。
 */
static void ModeGaitStep_phase_35(mode_legacy_state_t *state)
{
    state->Weaken_downward_pressure_kx = (state->speed_abs_mean * state->speed_abs_mean) / (50.0F * 50.0F);
}

/**
 * @brief 计算左侧触发摆角的递增幅度分量。
 * @details 调用前 abs(left_trigger_angle)<80 deg；
 * Kslow=abs(angle)/80，随后与递减分量混合。
 * @param[in,out] state 业务任务独占的模式上下文；输入快照已准备，时间单位 s，力矩单位 N·m。
 * @note 直接更新：ang_abs_mean_k_slow。
 */
static void ModeGaitStep_phase_36(mode_legacy_state_t *state)
{
    state->ang_abs_mean_k_slow = (1.0F / 80.0F) * fabsf(state->walk_angL_min);
}

/**
 * @brief 将左侧触发摆角的递增幅度分量钳位为 1。
 * @details 调用前触发摆角绝对值不小于 80 deg；
 * 不直接生成力矩。
 * @param[in,out] state 业务任务独占的模式上下文；输入快照已准备，时间单位 s，力矩单位 N·m。
 * @note 直接更新：ang_abs_mean_k_slow。
 */
static void ModeGaitStep_phase_37(mode_legacy_state_t *state)
{
    state->ang_abs_mean_k_slow = 1.0F;
}

/**
 * @brief 将左侧大摆角下的递减幅度分量清零。
 * @details 调用前 abs(left_trigger_angle)>80 deg；
 * 避免递减分量继续减至负值。
 * @param[in,out] state 业务任务独占的模式上下文；输入快照已准备，时间单位 s，力矩单位 N·m。
 * @note 直接更新：ang_abs_mean_k_fast。
 */
static void ModeGaitStep_phase_38(mode_legacy_state_t *state)
{
    state->ang_abs_mean_k_fast = 0;
}

/**
 * @brief 计算左侧触发摆角的递减幅度分量。
 * @details Kfast=1-abs(left_trigger_angle)/80；
 * 与 Kslow 按摆角区间权重混合。
 * @param[in,out] state 业务任务独占的模式上下文；输入快照已准备，时间单位 s，力矩单位 N·m。
 * @note 直接更新：ang_abs_mean_k_fast。
 */
static void ModeGaitStep_phase_39(mode_legacy_state_t *state)
{
    state->ang_abs_mean_k_fast = ((-(1.0F / 80.0F)) * fabsf(state->walk_angL_min)) + 1.0F;
}

/**
 * @brief 将左侧小摆角的混合权重设为 1。
 * @details 调用前 abs(left_trigger_angle)<45 deg，后续主要选择递减幅度分量。
 * @param[in,out] state 业务任务独占的模式上下文；输入快照已准备，时间单位 s，力矩单位 N·m。
 * @note 直接更新：ang_abs_mean_kk。
 */
static void ModeGaitStep_phase_40(mode_legacy_state_t *state)
{
    state->ang_abs_mean_kk = 1.0F;
}

/**
 * @brief 计算左侧中大摆角的幅度混合权重。
 * @details 45<=abs(angle)<80 时 weight=(80-abs(angle))/35，其余本分支置零。
 * @param[in,out] state 业务任务独占的模式上下文；输入快照已准备，时间单位 s，力矩单位 N·m。
 * @note 直接更新：ang_abs_mean_kk。
 */
static void ModeGaitStep_phase_41(mode_legacy_state_t *state)
{
    if ((fabsf(state->walk_angL_min) >= 45.0F) && (fabsf(state->walk_angL_min) < 80.0F))
    {
        state->ang_abs_mean_kk =
            (((0.0F - 1.0F) / (80.0F - 45.0F)) * (fabsf(state->walk_angL_min) - 45.0F)) + 1.0F;
    }
    else
    {
        state->ang_abs_mean_kk = 0;
    }
}

/**
 * @brief 相对摆角幅度达到 45 deg 后，将额外幅度系数设为 1。
 * @details 不再因较小的本步正角差幅度衰减；
 * 最终仍受其他乘法系数与限幅约束。
 * @param[in,out] state 业务任务独占的模式上下文；输入快照已准备，时间单位 s，力矩单位 N·m。
 * @note 直接更新：ang_RL_k。
 */
static void ModeGaitStep_phase_42(mode_legacy_state_t *state)
{
    state->ang_RL_k = 1.0F;
}

/**
 * @brief 按较小正角差幅度计算额外衰减系数。
 * @details Krelative=abs(walk_angRL_max)/45；
 * 调用前该幅度不大于 45 deg。
 * @param[in,out] state 业务任务独占的模式上下文；输入快照已准备，时间单位 s，力矩单位 N·m。
 * @note 直接更新：ang_RL_k。
 */
static void ModeGaitStep_phase_43(mode_legacy_state_t *state)
{
    state->ang_RL_k = (1.0F / 45.0F) * fabsf(state->walk_angRL_max);
}

/**
 * @brief 左主相位达到完整位置修正区间后取 Kposition=1。
 * @details 当前角差不小于对侧负角差锁存值的相反数；
 * 调用者已经完成区间判断。
 * @param[in,out] state 业务任务独占的模式上下文；输入快照已准备，时间单位 s，力矩单位 N·m。
 * @note 直接更新：walk_torque_correct_k。
 */
static void ModeGaitStep_phase_44(mode_legacy_state_t *state)
{
    state->walk_torque_correct_k = 1.0F;
}

/**
 * @brief 左主相位计算位置修正系数或使用 0.3 下限。
 * @details 0<angle_diff<-min 时 K=0.7*sin(0.5*PI*angle_diff/(-min))+0.3；
 * 其余本分支取 0.3。
 * @param[in,out] state 业务任务独占的模式上下文；输入快照已准备，时间单位 s，力矩单位 N·m。
 * @note 直接更新：walk_torque_correct_k。
 */
static void ModeGaitStep_phase_45(mode_legacy_state_t *state)
{
    if ((state->lingzu_angRL > 0) && (state->lingzu_angRL < (-state->walk_angRL_min)))
    {
        state->walk_torque_correct_k =
            (0.7F * sinf(((0.5F * PI) * state->lingzu_angRL) / (-state->walk_angRL_min))) + 0.3F;
    }
    else
    {
        state->walk_torque_correct_k = 0.3F;
    }
}

/* 强力模式左主相位：以本步正角差幅值为基准计算主侧力矩。 */
/**
 * @brief 计算强力模式左主相位的基础力矩。
 * @details TL=time_k1*Kgear*max*Kposition*Ktime*Kzero*Kangle，单位 N·m；
 * 另一侧映射及全局倍率尚未处理。
 * @param[in,out] state 业务任务独占的模式上下文；输入快照已准备，时间单位 s，力矩单位 N·m。
 * @note 直接更新：motorL_torque。
 */
static void ModeGaitStep_phase_46(mode_legacy_state_t *state)
{
    state->motorL_torque = (((((state->walk_torque_time_k1 * state->walk_torque_k) * state->walk_angRL_max) *
                              state->walk_torque_correct_k) *
                             state->walk_torque_time_k) *
                            state->walk_torque_damping_k) *
                           state->ang_abs_mean_k;
}

/**
 * @brief 计算柔和左主相位中间区间的渐入系数。
 * @details 调用前 -10<d<=-5 deg；
 * down=-0.16*d-0.6，从 0.2 增至接近 1。
 * @param[in,out] state 业务任务独占的模式上下文；输入快照已准备，时间单位 s，力矩单位 N·m。
 * @note 直接更新：down_t_k。
 */
static void ModeGaitStep_phase_48(mode_legacy_state_t *state)
{
    state->down_t_k = ((-0.16F) * state->walk_angRL_min_distance) - 0.6F;
}

/**
 * @brief 将柔和左主相位的渐入系数置为 1。
 * @details 离开锁存极值已经达到完整助力区间，后续不再因渐入项降低力矩。
 * @param[in,out] state 业务任务独占的模式上下文；输入快照已准备，时间单位 s，力矩单位 N·m。
 * @note 直接更新：down_t_k。
 */
static void ModeGaitStep_phase_49(mode_legacy_state_t *state)
{
    state->down_t_k = 1.0F;
}

/* 柔和模式左主相位：负方向角差距离映射成 0.2..1 渐入系数。 */
/**
 * @brief 计算柔和模式左主相位的渐入力矩。
 * @details 仅 MODE_SOFT 生效；
 * d=angle_diff-max，d>-5 取 0.2，-10<d<=-5 线性渐增，其余取 1；
 * 额外乘 down 后写 TL。
 * @param[in,out] state 业务任务独占的模式上下文；输入快照已准备，时间单位 s，力矩单位 N·m。
 * @note 直接更新：walk_angRL_min_distance、down_t_k。
 * @note 直接更新：motorL_torque。
 * @note 子函数还会继续更新对应的力矩/滤波/阶段状态；本函数不直接发送 CAN 帧。
 */
static void ModeGaitStep_phase_47(mode_legacy_state_t *state)
{
    if (state->mode == MODE_SOFT)
    {
        state->walk_angRL_min_distance = state->lingzu_angRL - state->walk_angRL_max;
        if (state->walk_angRL_min_distance > (-5.0F))
        {
            state->down_t_k = 0.2F;
        }
        else if ((state->walk_angRL_min_distance <= (-5.0F)) && (state->walk_angRL_min_distance > (-10.0F)))
        {
            ModeGaitStep_phase_48(state);
        }
        else
        {
            ModeGaitStep_phase_49(state);
        }
        state->motorL_torque = ((((((((state->walk_torque_ang_vel_L_k * state->walk_torque_time_k1) *
                                      state->walk_torque_vel_abs_k) *
                                     state->down_t_k) *
                                    state->walk_torque_k) *
                                   state->walk_angRL_max) *
                                  state->walk_torque_correct_k) *
                                 state->walk_torque_time_k) *
                                state->walk_torque_damping_k) *
                               state->ang_abs_mean_k;
    }
}

/**
 * @brief 强力左主相位建立右侧配合力矩并放大左主侧。
 * @details 先 TR=-TL，再 TL=strong_k*TL；
 * 因此 strong_k 不是同时放大两侧，当前默认 1。
 * @param[in,out] state 业务任务独占的模式上下文；输入快照已准备，时间单位 s，力矩单位 N·m。
 * @note 直接更新：motorR_torque、motorL_torque。
 */
static void ModeGaitStep_phase_50(mode_legacy_state_t *state)
{
    state->motorR_torque = -state->motorL_torque;
    state->motorL_torque = state->strong_k * state->motorL_torque;
}

/**
 * @brief 柔和左主相位建立右侧配合力矩。
 * @details TR=-TL；
 * 此处是算法方向，右电机最终反号在执行器完成。
 * @param[in,out] state 业务任务独占的模式上下文；输入快照已准备，时间单位 s，力矩单位 N·m。
 * @note 直接更新：motorR_torque。
 */
static void ModeGaitStep_phase_51(mode_legacy_state_t *state)
{
    state->motorR_torque = -state->motorL_torque;
}

/**
 * @brief 左关节大负角度区将旧下压力角度分量设为 1。
 * @details 调用前 left_angle<-120 deg；
 * 旧削弱结果最终被覆盖，当前不影响最终力矩。
 * @param[in,out] state 业务任务独占的模式上下文；输入快照已准备，时间单位 s，力矩单位 N·m。
 * @note 直接更新：Weaken_downward_pressure_kk。
 */
static void ModeGaitStep_phase_52(mode_legacy_state_t *state)
{
    state->Weaken_downward_pressure_kk = 1.0F;
}

/**
 * @brief 按左关节角度计算旧下压力角度分量。
 * @details left_angle>0 取 0，否则取 -left_angle/120；
 * 属于当前未生效的旧削弱链。
 * @param[in,out] state 业务任务独占的模式上下文；输入快照已准备，时间单位 s，力矩单位 N·m。
 * @note 直接更新：Weaken_downward_pressure_kk。
 */
static void ModeGaitStep_phase_53(mode_legacy_state_t *state)
{
    if (state->lingzu_angLcorrect > 0)
    {
        state->Weaken_downward_pressure_kk = 0;
    }
    else
    {
        state->Weaken_downward_pressure_kk = (-state->lingzu_angLcorrect) / 120.0F;
    }
}

/**
 * @brief 将旧下压力角度分量与速度分量混合。
 * @details 速度均值达到 50 rpm 时权重取 1，否则为 speed^2/50^2；
 * K=(1-w)*Kangle+w，最终旧结果仍被覆盖。
 * @param[in,out] state 业务任务独占的模式上下文；输入快照已准备，时间单位 s，力矩单位 N·m。
 * @note 直接更新：Weaken_downward_pressure_kx、Weaken_downward_pressure_k。
 */
static void ModeGaitStep_phase_54(mode_legacy_state_t *state)
{
    if (state->speed_abs_mean >= 50.0F)
    {
        state->Weaken_downward_pressure_kx = 1.0F;
    }
    else
    {
        state->Weaken_downward_pressure_kx =
            (state->speed_abs_mean * state->speed_abs_mean) / (50.0F * 50.0F);
    }
    state->Weaken_downward_pressure_k =
        ((1.0F - state->Weaken_downward_pressure_kx) * state->Weaken_downward_pressure_kk) +
        (state->Weaken_downward_pressure_kx * 1.0F);
}

/**
 * @brief 旧下压力分支不适用时将其综合系数设为 1。
 * @details 保留旧姿态分支赋值；
 * 该综合系数没有乘入当前输出。
 * @param[in,out] state 业务任务独占的模式上下文；输入快照已准备，时间单位 s，力矩单位 N·m。
 * @note 直接更新：Weaken_downward_pressure_k。
 */
static void ModeGaitStep_phase_55(mode_legacy_state_t *state)
{
    state->Weaken_downward_pressure_k = 1.0F;
}

/**
 * @brief 实际爬楼倍率接近目标时，钳位到目标值。
 * @details 由调用者判定跟随过程的边界条件，避免实际倍率跨过目标；
 * 跨周期保留修正值。
 * @param[in,out] state 业务任务独占的模式上下文；输入快照已准备，时间单位 s，力矩单位 N·m。
 * @note 直接更新：climb_stairs_k。
 */
static void ModeGaitStep_phase_56(mode_legacy_state_t *state)
{
    state->climb_stairs_k = state->climb_target_k;
}

/**
 * @brief 世界 Z 角速度负向区间的转向衰减线性映射。
 * @details -2.5<=wz<=-0.5 rad/s 时，将目标系数从下限映射到 1；
 * 调用后主函数还限制每周期变化。
 * @param[in,out] state 业务任务独占的模式上下文；输入快照已准备，时间单位 s，力矩单位 N·m。
 * @note 直接更新：imu_world_vel_z_k。
 */
static void ModeGaitStep_phase_57(mode_legacy_state_t *state)
{
    state->imu_world_vel_z_k =
        (((-0.5F) * (state->imu_world_z_k_min - 1.0F)) * state->imu_world_vel_z_radps_ave) +
        (1.25F - (0.25F * state->imu_world_z_k_min));
}

/**
 * @brief 世界 Z 角速度超出插值区间时取最小助力倍率。
 * @details 设为 imu_world_z_k_min（当前 0.2），随后仍经过每周期 0.03 的系数变化限制。
 * @param[in,out] state 业务任务独占的模式上下文；输入快照已准备，时间单位 s，力矩单位 N·m。
 * @note 直接更新：imu_world_vel_z_k。
 */
static void ModeGaitStep_phase_58(mode_legacy_state_t *state)
{
    state->imu_world_vel_z_k = state->imu_world_z_k_min;
}

/**
 * @brief 推进强力/柔和步态，并计算左右原始力矩意图。
 * @details 输入已由 Prepare 填充；
 * 本函数处理阈值、切相、包络、摆角系数与左右关系，再乘转向/爬楼倍率并加速度附加力矩。
 * phase_N 是拆分编号，不代表依序执行的状态机；
 * 最终限幅与方向另行处理。
 * @param[in,out] state 业务任务独占的模式上下文；输入快照已准备，时间单位 s，力矩单位 N·m。
 * @note 直接更新：walk_angRL_threshold、walk_speedRL_threshold_k。
 * @note 直接更新：last_walk_speedRL_threshold_k、walk_torque_time_t1_normal。
 * @note 直接更新：walk_torque_time_t2_normal、walk_state_time。
 * @note 直接更新：step_number、walk_angRL_min_delta。
 * @note 直接更新：walk_angRL_min、walk_angRL_min_last。
 * @note 直接更新：walk_angR_min、walk_torque_time。
 * @note 直接更新：walk_torque_time_t1_dt、walk_torque_y_vel_abs_k。
 * @note 直接更新：walk_torque_time_t1、walk_torque_time_t2。
 * @note 直接更新：walk_speedRL_ave、walk_speedRL_sum。
 * @note 直接更新：walk_speedRL_num、walk_torque_damping。
 * @note 直接更新：walk_torque_damping_k、walk_state。
 * @note 直接更新：walk_angRL_max_delta、walk_angRL_max。
 * @note 直接更新：walk_angRL_max_last、walk_angL_min。
 * @note 直接更新：walk_ang_time、walk_torque_time_k。
 * @note 直接更新：walk_torque_time_k1、walk_torque_ang_vel_R_k。
 * @note 直接更新：walk_torque_ang_vel_L_k、extra_motorR_torque。
 * @note 直接更新：extra_motorL_torque、walk_torque_vel_abs_k。
 * @note 直接更新：ang_abs_mean_k_slow、ang_abs_mean_k_fast。
 * @note 直接更新：ang_abs_mean_kk、ang_abs_mean_k。
 * @note 直接更新：ang_RL_k、walk_torque_correct_k。
 * @note 直接更新：motorR_torque、motorL_torque。
 * @note 直接更新：Weaken_downward_pressure_kk、Weaken_downward_pressure_k。
 * @note 直接更新：Poses_Number、climb_target_k_desired。
 * @note 直接更新：desired、current。
 * @note 直接更新：smooth_time、alpha。
 * @note 直接更新：climb_target_k、climb_stairs_k。
 * @note 直接更新：imu_world_z_k_min、imu_world_vel_z_k。
 * @note 直接更新：last_imu_world_vel_z_k。
 * @note 子函数还会继续更新对应的力矩/滤波/阶段状态；本函数不直接发送 CAN 帧。
 */
void ModeGaitStep(mode_legacy_state_t *state)
{
    switch (state->mode)
    {
    case MODE_STRONG:
        state->walk_angRL_threshold = 0;
        if ((state->output_max_index_start == SLOW_UPSTAIRS_POSTURE) ||
            (state->output_max_index_start == TAKE_POSTURE))
        {
            state->walk_speedRL_threshold_k = 0;
        }
        else
        {
            state->walk_speedRL_threshold_k = -5;
        }
        if ((state->walk_speedRL_threshold_k - state->last_walk_speedRL_threshold_k) >
            WALK_SPEEDRL_COFFICIENT)
        {
            state->walk_speedRL_threshold_k = state->last_walk_speedRL_threshold_k + WALK_SPEEDRL_COFFICIENT;
            if (state->walk_speedRL_threshold_k > 0)
            {
                ModeGaitStep_phase_1(state);
            }
        }
        else if ((state->walk_speedRL_threshold_k - state->last_walk_speedRL_threshold_k) <
                 (-WALK_SPEEDRL_COFFICIENT))
        {
            ModeGaitStep_phase_2(state);
        }
        state->last_walk_speedRL_threshold_k = state->walk_speedRL_threshold_k;
        if (state->lingzu_angRcorrect <= state->lingzu_angLcorrect)
        {
            if (state->lingzu_angRcorrect >= 0)
            {
                ModeGaitStep_phase_3(state);
            }
            else
            {
                ModeGaitStep_phase_4(state);
            }
        }
        else
        {
            if (state->lingzu_angLcorrect >= 0)
            {
                ModeGaitStep_phase_5(state);
            }
            else
            {
                ModeGaitStep_phase_6(state);
            }
        }
        break;

    case MODE_SOFT:
        state->walk_angRL_threshold = 0;
        if ((state->output_max_index_start == SLOW_UPSTAIRS_POSTURE) ||
            (state->output_max_index_start == TAKE_POSTURE))
        {
            state->walk_speedRL_threshold_k = 0;
        }
        else
        {
            state->walk_speedRL_threshold_k = -2;
        }
        if ((state->walk_speedRL_threshold_k - state->last_walk_speedRL_threshold_k) <
            (-WALK_SPEEDRL_COFFICIENT))
        {
            state->walk_speedRL_threshold_k = state->last_walk_speedRL_threshold_k - WALK_SPEEDRL_COFFICIENT;
            if (state->walk_speedRL_threshold_k <= (-5))
            {
                ModeGaitStep_phase_7(state);
            }
        }
        else if ((state->walk_speedRL_threshold_k - state->last_walk_speedRL_threshold_k) >
                 WALK_SPEEDRL_COFFICIENT)
        {
            ModeGaitStep_phase_8(state);
        }
        state->last_walk_speedRL_threshold_k = state->walk_speedRL_threshold_k;
        if (state->lingzu_angRcorrect <= state->lingzu_angLcorrect)
        {
            if (state->lingzu_angRcorrect >= 0)
            {
                ModeGaitStep_phase_9(state);
            }
            else
            {
                ModeGaitStep_phase_10(state);
            }
        }
        else
        {
            if (state->lingzu_angLcorrect >= 0)
            {
                ModeGaitStep_phase_11(state);
            }
            else
            {
                ModeGaitStep_phase_12(state);
            }
        }
        break;

    default:
        break;
    }

    state->walk_torque_time_t1_normal = 0.5F;
    state->walk_torque_time_t2_normal = 2.0F;
    ;
    state->walk_state_time += CONTROL_DT;
    if (((((state->lingzu_angRL < (-state->walk_angRL_threshold)) &&
           (state->lingzu_speedRL > state->walk_speedRL_threshold)) &&
          (state->speed_mode_swap_flag == false)) &&
         (state->walk_state == 0)) &&
        (state->walk_state_time > 0.3F))
    {
        state->step_number += 1;
        if (state->step_number >= 4294967290)
        {
            state->step_number = 4294967290;
        }
        state->walk_angRL_min_delta = 25.0F;
        if (fabsf(state->walk_angRL_min_last) > 45.0F)
        {
            state->walk_angRL_min_delta = 20.0F;
        }
        else
        {
            state->walk_angRL_min_delta =
                (((20.0F - 40.0F) / 45.0F) * fabsf(state->walk_angRL_min_last)) + 40.0F;
        }
        state->walk_angRL_min = state->lingzu_angRL;
        if ((state->walk_angRL_min - state->walk_angRL_min_last) < (-state->walk_angRL_min_delta))
        {
            state->walk_angRL_min = state->walk_angRL_min_last - state->walk_angRL_min_delta;
        }
        else if ((state->walk_angRL_min - state->walk_angRL_min_last) > 40.0F)
        {
            ModeGaitStep_phase_13(state);
        }
        state->walk_angRL_min_last = state->walk_angRL_min;
        state->walk_angR_min = state->lingzu_angRcorrect;
        state->walk_torque_time = 0;
        if (fabsf(state->lingzu_angRcorrect) < 80.0F)
        {
            state->walk_torque_time_t1_dt = 0.3F;
            if (fabsf(state->lingzu_angRcorrect) < 45.0F)
            {
                ModeGaitStep_phase_14(state);
            }
            state->walk_torque_time_t1_normal =
                (state->walk_torque_time_t1_dt / 80.0F) * fabsf(state->lingzu_angRcorrect);
            state->walk_torque_time_t2_normal = (2.0F / 80.0F) * fabsf(state->lingzu_angRcorrect);
        }
        if (((state->output_max_index_start == TAKE_POSTURE) ||
             (state->output_max_index_start == STAND_POSTURE)) ||
            (state->output_max_index_start == DOWNSTAIRS_POSTURE))
        {
            if (state->imu_world_y_vel_abs < 4.0F)
            {
                ModeGaitStep_phase_15(state);
            }
            else
            {
                ModeGaitStep_phase_16(state);
            }
        }
        else
        {
            state->walk_torque_y_vel_abs_k = 1.0F;
        }
        state->walk_torque_time_t1 = state->walk_torque_time_t1_normal;
        state->walk_torque_time_t2 = state->walk_torque_time_t2_normal;
        state->walk_speedRL_ave =
            (state->walk_speedRL_num > 0.0F) ? (state->walk_speedRL_sum / state->walk_speedRL_num) : (0.0F);
        state->walk_speedRL_sum = 0;
        state->walk_speedRL_num = 0;
        state->walk_torque_damping = 0;
        state->walk_torque_damping_k = 1;
        state->walk_state = 1;
        state->walk_state_time = 0;
    }
    else if (((((state->lingzu_angRL > state->walk_angRL_threshold) &&
                (state->lingzu_speedRL < (-state->walk_speedRL_threshold))) &&
               (state->speed_mode_swap_flag == false)) &&
              (state->walk_state == 1)) &&
             (state->walk_state_time > 0.3F))
    {
        state->step_number += 1;
        if (state->step_number >= 4294967290)
        {
            ModeGaitStep_phase_17(state);
        }
        state->walk_angRL_max_delta = 25.0F;
        if (fabsf(state->walk_angRL_max_last) > 45.0F)
        {
            ModeGaitStep_phase_18(state);
        }
        else
        {
            ModeGaitStep_phase_19(state);
        }
        state->walk_angRL_max = state->lingzu_angRL;
        if ((state->walk_angRL_max - state->walk_angRL_max_last) > state->walk_angRL_max_delta)
        {
            ModeGaitStep_phase_20(state);
        }
        else
        {
            ModeGaitStep_phase_21(state);
        }
        state->walk_angRL_max_last = state->walk_angRL_max;
        state->walk_angL_min = state->lingzu_angLcorrect;
        state->walk_torque_time = 0;
        if (fabsf(state->lingzu_angLcorrect) < 80.0F)
        {
            ModeGaitStep_phase_22(state);
        }
        if (((state->output_max_index_start == TAKE_POSTURE) ||
             (state->output_max_index_start == STAND_POSTURE)) ||
            (state->output_max_index_start == DOWNSTAIRS_POSTURE))
        {
            ModeGaitStep_phase_23(state);
        }
        else
        {
            ModeGaitStep_phase_24(state);
        }
        state->walk_torque_time_t1 = state->walk_torque_time_t1_normal;
        state->walk_torque_time_t2 = state->walk_torque_time_t2_normal;
        state->walk_speedRL_ave =
            (state->walk_speedRL_num > 0.0F) ? (state->walk_speedRL_sum / state->walk_speedRL_num) : (0.0F);
        state->walk_speedRL_sum = 0;
        state->walk_speedRL_num = 0;
        state->walk_torque_damping = 0;
        state->walk_torque_damping_k = 1;
        state->walk_state = 0;
        state->walk_state_time = 0;
    }
    /* 切相时计时归零；此处构造先上升、后下降、结束归零的时间包络。 */
    state->walk_torque_time += CONTROL_DT;
    if (fabsf(state->lingzu_angRL) <= state->walk_angRL_threshold)
    {
        state->walk_ang_time += CONTROL_DT;
        if (state->walk_ang_time <= 0.1F)
        {
            state->walk_torque_damping_k = 1;
        }
        else if ((state->walk_ang_time > 0.1F) && (state->walk_ang_time <= 0.3F))
        {
            ModeGaitStep_phase_25(state);
        }
        else
        {
            ModeGaitStep_phase_26(state);
        }
    }
    else
    {
        state->walk_ang_time = 0;
        state->walk_torque_damping_k = 1;
    }
    if (state->walk_torque_time <= state->walk_torque_time_t1)
    {
        state->walk_torque_time_k =
            state->walk_torque_time /
            ((state->walk_torque_time_t1 > 0.001F) ? (state->walk_torque_time_t1) : (0.001F));
    }
    else if ((state->walk_torque_time > state->walk_torque_time_t1) &&
             (state->walk_torque_time <= state->walk_torque_time_t2))
    {
        state->walk_torque_time_k = (state->walk_torque_time - state->walk_torque_time_t2) /
                                    (state->walk_torque_time_t1 - state->walk_torque_time_t2);
    }
    else
    {
        state->walk_torque_time_k = 0.0F;
    }
    /* 下列占位修正系数当前固定为 1；速度附加力矩另算，限于每侧 +/-0.4 N·m。 */
    state->walk_torque_time_k1 = 1.0F;
    state->walk_torque_ang_vel_R_k = 1.0F;
    state->walk_torque_ang_vel_L_k = 1.0F;
    state->extra_motorR_torque = state->lingzu_speedR / 20.0F;
    state->extra_motorL_torque = state->lingzu_speedL / 20.0F;
    if (state->extra_motorR_torque > 0.4F)
    {
        state->extra_motorR_torque = 0.4F;
    }
    else if (state->extra_motorR_torque < (-0.4F))
    {
        state->extra_motorR_torque = -0.4F;
    }
    if (state->extra_motorL_torque > 0.4F)
    {
        state->extra_motorL_torque = 0.4F;
    }
    else if (state->extra_motorL_torque < (-0.4F))
    {
        state->extra_motorL_torque = -0.4F;
    }
    state->walk_torque_vel_abs_k = 1.0F;
    if (state->walk_state == 1)
    {
        if (fabsf(state->walk_angR_min) < 80.0F)
        {
            state->ang_abs_mean_k_slow = (1.0F / 80.0F) * fabsf(state->walk_angR_min);
        }
        else
        {
            state->ang_abs_mean_k_slow = 1.0F;
        }
        if (fabsf(state->walk_angR_min) > 80.0F)
        {
            state->ang_abs_mean_k_fast = 0;
        }
        else
        {
            state->ang_abs_mean_k_fast = ((-(1.0F / 80.0F)) * fabsf(state->walk_angR_min)) + 1.0F;
        }
        if (fabsf(state->walk_angR_min) < 45.0F)
        {
            state->ang_abs_mean_kk = 1.0F;
        }
        else if ((fabsf(state->walk_angR_min) >= 45.0F) && (fabsf(state->walk_angR_min) < 80.0F))
        {
            ModeGaitStep_phase_27(state);
        }
        else
        {
            ModeGaitStep_phase_28(state);
        }
        state->ang_abs_mean_k = ((1.0F - state->ang_abs_mean_kk) * state->ang_abs_mean_k_slow) +
                                (state->ang_abs_mean_kk * state->ang_abs_mean_k_fast);
        if (fabsf(state->walk_angRL_min) > 45.0F)
        {
            state->ang_RL_k = 1.0F;
        }
        else
        {
            state->ang_RL_k = (1.0F / 45.0F) * fabsf(state->walk_angRL_min);
        }
        state->ang_abs_mean_k = state->ang_abs_mean_k * state->ang_RL_k;
        if (state->lingzu_angRL <= (-state->walk_angRL_max))
        {
            state->walk_torque_correct_k = 1.0F;
        }
        else if ((state->lingzu_angRL < 0) && (state->lingzu_angRL > (-state->walk_angRL_max)))
        {
            ModeGaitStep_phase_29(state);
        }
        else
        {
            ModeGaitStep_phase_30(state);
        }
        state->walk_speedRL_sum += state->lingzu_speedRL;
        state->walk_speedRL_num += 1.0F;
        if (state->mode == MODE_STRONG)
        {
            state->motorR_torque =
                (((((state->walk_torque_time_k1 * state->walk_torque_k) * (-state->walk_angRL_min)) *
                   state->walk_torque_correct_k) *
                  state->walk_torque_time_k) *
                 state->walk_torque_damping_k) *
                state->ang_abs_mean_k;
        }
        else if (state->mode == MODE_SOFT)
        {
            ModeGaitStep_phase_31(state);
        }
        if (state->mode == MODE_STRONG)
        {
            state->motorL_torque = -state->motorR_torque;
            state->motorR_torque = state->strong_k * state->motorR_torque;
        }
        else
        {
            state->motorL_torque = -state->motorR_torque;
        }
        if (state->lingzu_angRcorrect < (-120.0F))
        {
            state->Weaken_downward_pressure_kk = 1.0F;
        }
        else if (state->lingzu_angRcorrect > 0)
        {
            ModeGaitStep_phase_32(state);
        }
        else
        {
            ModeGaitStep_phase_33(state);
        }
        if ((((state->strong_output_max_index_start == STAND_POSTURE) ||
              (state->strong_output_max_index_start == TAKE_POSTURE)) ||
             (state->strong_output_max_index_start == WALK_POSTURE)) ||
            (state->strong_output_max_index_start == DOWNSTAIRS_POSTURE))
        {
            if (state->speed_abs_mean >= 50.0F)
            {
                ModeGaitStep_phase_34(state);
            }
            else
            {
                ModeGaitStep_phase_35(state);
            }
            state->Weaken_downward_pressure_k =
                ((1.0F - state->Weaken_downward_pressure_kx) * state->Weaken_downward_pressure_kk) +
                (state->Weaken_downward_pressure_kx * 1.0F);
        }
        else
        {
            state->Weaken_downward_pressure_k = 1.0F;
        }
        state->Weaken_downward_pressure_k = 1.0F;
    }
    else if (state->walk_state == 0)
    {
        if (fabsf(state->walk_angL_min) < 80.0F)
        {
            ModeGaitStep_phase_36(state);
        }
        else
        {
            ModeGaitStep_phase_37(state);
        }
        if (fabsf(state->walk_angL_min) > 80.0F)
        {
            ModeGaitStep_phase_38(state);
        }
        else
        {
            ModeGaitStep_phase_39(state);
        }
        if (fabsf(state->walk_angL_min) < 45.0F)
        {
            ModeGaitStep_phase_40(state);
        }
        else
        {
            ModeGaitStep_phase_41(state);
        }
        state->ang_abs_mean_k = ((1.0F - state->ang_abs_mean_kk) * state->ang_abs_mean_k_slow) +
                                (state->ang_abs_mean_kk * state->ang_abs_mean_k_fast);
        if (fabsf(state->walk_angRL_max) > 45.0F)
        {
            ModeGaitStep_phase_42(state);
        }
        else
        {
            ModeGaitStep_phase_43(state);
        }
        state->ang_abs_mean_k = state->ang_abs_mean_k * state->ang_RL_k;
        if (state->lingzu_angRL >= (-state->walk_angRL_min))
        {
            ModeGaitStep_phase_44(state);
        }
        else
        {
            ModeGaitStep_phase_45(state);
        }
        state->walk_speedRL_sum += state->lingzu_speedRL;
        state->walk_speedRL_num += 1.0F;
        if (state->mode == MODE_STRONG)
        {
            ModeGaitStep_phase_46(state);
        }
        else
        {
            ModeGaitStep_phase_47(state);
        }
        if (state->mode == MODE_STRONG)
        {
            ModeGaitStep_phase_50(state);
        }
        else
        {
            ModeGaitStep_phase_51(state);
        }
        if (state->lingzu_angLcorrect < (-120.0F))
        {
            ModeGaitStep_phase_52(state);
        }
        else
        {
            ModeGaitStep_phase_53(state);
        }
        if ((((state->strong_output_max_index_start == STAND_POSTURE) ||
              (state->strong_output_max_index_start == TAKE_POSTURE)) ||
             (state->strong_output_max_index_start == WALK_POSTURE)) ||
            (state->strong_output_max_index_start == DOWNSTAIRS_POSTURE))
        {
            ModeGaitStep_phase_54(state);
        }
        else
        {
            ModeGaitStep_phase_55(state);
        }
        state->Weaken_downward_pressure_k = 1.0F;
    };
    ;
    ;
    if ((state->strong_output_max_index_start == UPSTAIRS_POSTURE) ||
        (state->strong_output_max_index_start == SLOW_UPSTAIRS_POSTURE))
    {
        state->Poses_Number += 1;
        if (state->Poses_Number >= 30)
        {
            state->Poses_Number = 30;
            state->climb_target_k_desired = 1.5F;
        }
    }
    else
    {
        state->Poses_Number = 0;
        state->climb_target_k_desired = 1.0F;
    }
    state->desired = state->climb_target_k_desired;
    state->current = state->climb_target_k;
    if (fabsf(state->desired - state->current) > 0.001F)
    {
        ;
        if (state->desired > state->current)
        {
            state->smooth_time = state->climb_up_time_s;
        }
        else
        {
            state->smooth_time = state->climb_down_time_s;
        }
        state->alpha = (state->smooth_time > 0.001F) ? (CONTROL_DT / state->smooth_time) : (1.0F);
        if (state->alpha > 1.0F)
        {
            state->alpha = 1.0F;
        }
        state->climb_target_k += (state->desired - state->current) * state->alpha;
    }
    else
    {
        state->climb_target_k = state->climb_target_k_desired;
    }
    if (state->climb_stairs_k < state->climb_target_k)
    {
        state->climb_stairs_k += (state->climb_target_k - state->climb_stairs_k) * 0.02F;
        if (state->climb_stairs_k > state->climb_target_k)
        {
            state->climb_stairs_k = state->climb_target_k;
        }
    }
    else if (state->climb_stairs_k > state->climb_target_k)
    {
        state->climb_stairs_k += (state->climb_target_k - state->climb_stairs_k) * 0.02F;
        if (state->climb_stairs_k < state->climb_target_k)
        {
            ModeGaitStep_phase_56(state);
        }
    }
    state->imu_world_z_k_min = 0.2F;
    if ((state->imu_world_vel_z_radps_ave > (-0.5F)) && (state->imu_world_vel_z_radps_ave < 0.5F))
    {
        state->imu_world_vel_z_k = 1.0F;
    }
    else if ((state->imu_world_vel_z_radps_ave >= 0.5F) && (state->imu_world_vel_z_radps_ave <= 2.5F))
    {
        state->imu_world_vel_z_k =
            ((0.5F * (state->imu_world_z_k_min - 1.0F)) * state->imu_world_vel_z_radps_ave) +
            (1.25F - (0.25F * state->imu_world_z_k_min));
    }
    else if ((state->imu_world_vel_z_radps_ave <= (-0.5F)) && (state->imu_world_vel_z_radps_ave >= (-2.5F)))
    {
        ModeGaitStep_phase_57(state);
    }
    else
    {
        ModeGaitStep_phase_58(state);
    }
    if ((state->imu_world_vel_z_k - state->last_imu_world_vel_z_k) > 0.03F)
    {
        state->imu_world_vel_z_k = state->last_imu_world_vel_z_k + 0.03F;
    }
    else if ((state->imu_world_vel_z_k - state->last_imu_world_vel_z_k) < (-0.03F))
    {
        state->imu_world_vel_z_k = state->last_imu_world_vel_z_k - 0.03F;
    }
    state->last_imu_world_vel_z_k = state->imu_world_vel_z_k;
    /* 先应用转向衰减与爬楼倍率；随后相加速度力矩，所以附加项不乘这两个倍率。 */
    state->motorL_torque = (state->motorL_torque * state->imu_world_vel_z_k) * state->climb_stairs_k;
    state->motorR_torque = (state->motorR_torque * state->imu_world_vel_z_k) * state->climb_stairs_k;
    if ((state->mode == MODE_SOFT) || (state->mode == MODE_STRONG))
    {
        state->motorL_torque += state->extra_motorL_torque;
        state->motorR_torque += state->extra_motorR_torque;
    }
}
