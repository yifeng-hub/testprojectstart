/* phase_N 仅为旧深层代码的拆分编号，不是执行次序或真实状态机阶段。 */
/*
 * 模式公共输入整理与力矩参数准备，不在此生成完整力矩波形。
 * 设 g 为 1..8 挡、M 为配置的最大力矩：强力幅值上限 = 4 + (g-1)*(M-4)/7，单位 N·m。
 * 柔和在同挡强力上限基础上减 2 N·m；小步/微调/偏弱的原幅值参数为 g N·m。
 * walk_torque_k 为强/柔角差转力矩增益，1..8 挡依次为 0.2/0.3/0.5/0.6/0.7/0.8/0.9/0.9。
 * motor_torque_rate_max/last_max 给出强/柔中高速段的每周期变化量参数，并非直接力矩。
 * 左右 50 点绝对速度均值提供给穿戴检测；角差、速度差供模式判断。
 * 旧锻炼 KD、旧演示负载索引及部分旧诊断字段仍被赋值，但不等于当前输出使用这些值。
 * 这里只算候选参数；mode_control.c 再取物理上限，mode_actuator.c 执行实际幅值限制。
 */
/* Extracted from X1 task_motor.c; equations preserved, state isolated. */
#include "Control/mode_legacy_internal.h"

/**
 * @brief 设置柔和模式第 1 挡的幅值及变化量参数。
 * @details 调用前已计算同挡强力上限；
 * 上限减 2 N·m，中/高速变化量参数设为 0.5/1.0 N·m 每周期。
 * 最终物理上限由外层综合。
 * @param[in,out] state 业务任务独占的模式上下文；输入快照已准备，时间单位 s，力矩单位 N·m。
 * @note 直接更新：motor_torque_max、motor_torque_rate_max。
 * @note 直接更新：motor_torque_rate_last_max。
 */
static void ModeLegacyPrepare_phase_1(mode_legacy_state_t *state)
{
    state->motor_torque_max = state->motor_torque_max - 2;
    state->motor_torque_rate_max = 0.5F;
    state->motor_torque_rate_last_max = 1.0F;
}

/**
 * @brief 设置第 1 挡非强力/柔和分支参数。
 * @details 锻炼分支记录旧 KD=0.25、阈值=0.3（当前不下发）；
 * 演示记录旧索引 0（新模块不使用）；
 * 其余分支幅值设为 1 N·m。
 * @param[in,out] state 业务任务独占的模式上下文；输入快照已准备，时间单位 s，力矩单位 N·m。
 * @note 直接更新：duanlian_k、Motion_detection_threshold。
 * @note 直接更新：current_load_gear、motor_torque_max。
 */
static void ModeLegacyPrepare_phase_2(mode_legacy_state_t *state)
{
    if (state->mode == MODE_EXERCISE)
    {
        state->duanlian_k = 0.25F;
        state->Motion_detection_threshold = 0.3F;
    }
    else if (state->mode == MODE_DEMO)
    {
        state->current_load_gear = 0;
    }
    else
    {
        state->motor_torque_max = 1;
    }
}

/**
 * @brief 设置柔和模式第 2 挡的幅值及变化量参数。
 * @details 调用前已计算同挡强力上限；
 * 上限减 2 N·m，中/高速变化量参数设为 0.6/1.2 N·m 每周期。
 * 最终物理上限由外层综合。
 * @param[in,out] state 业务任务独占的模式上下文；输入快照已准备，时间单位 s，力矩单位 N·m。
 * @note 直接更新：motor_torque_max、motor_torque_rate_max。
 * @note 直接更新：motor_torque_rate_last_max。
 */
static void ModeLegacyPrepare_phase_3(mode_legacy_state_t *state)
{
    state->motor_torque_max = state->motor_torque_max - 2;
    state->motor_torque_rate_max = 0.6F;
    state->motor_torque_rate_last_max = 1.2F;
}

/**
 * @brief 设置第 2 挡非强力/柔和分支参数。
 * @details 锻炼分支记录旧 KD=0.5、阈值=0.4（当前不下发）；
 * 演示记录旧索引 1（新模块不使用）；
 * 其余分支幅值设为 2 N·m。
 * @param[in,out] state 业务任务独占的模式上下文；输入快照已准备，时间单位 s，力矩单位 N·m。
 * @note 直接更新：duanlian_k、Motion_detection_threshold。
 * @note 直接更新：current_load_gear、motor_torque_max。
 */
static void ModeLegacyPrepare_phase_4(mode_legacy_state_t *state)
{
    if (state->mode == MODE_EXERCISE)
    {
        state->duanlian_k = 0.5F;
        state->Motion_detection_threshold = 0.4F;
    }
    else if (state->mode == MODE_DEMO)
    {
        state->current_load_gear = 1;
    }
    else
    {
        state->motor_torque_max = 2;
    }
}

/**
 * @brief 设置柔和模式第 3 挡的幅值及变化量参数。
 * @details 调用前已计算同挡强力上限；
 * 上限减 2 N·m，中/高速变化量参数设为 0.7/1.3 N·m 每周期。
 * 最终物理上限由外层综合。
 * @param[in,out] state 业务任务独占的模式上下文；输入快照已准备，时间单位 s，力矩单位 N·m。
 * @note 直接更新：motor_torque_max、motor_torque_rate_max。
 * @note 直接更新：motor_torque_rate_last_max。
 */
static void ModeLegacyPrepare_phase_5(mode_legacy_state_t *state)
{
    state->motor_torque_max = state->motor_torque_max - 2;
    state->motor_torque_rate_max = 0.7F;
    state->motor_torque_rate_last_max = 1.3F;
}

/**
 * @brief 设置第 3 挡非强力/柔和分支参数。
 * @details 锻炼分支记录旧 KD=0.75、阈值=0.5（当前不下发）；
 * 演示记录旧索引 2（新模块不使用）；
 * 其余分支幅值设为 3 N·m。
 * @param[in,out] state 业务任务独占的模式上下文；输入快照已准备，时间单位 s，力矩单位 N·m。
 * @note 直接更新：duanlian_k、Motion_detection_threshold。
 * @note 直接更新：current_load_gear、motor_torque_max。
 */
static void ModeLegacyPrepare_phase_6(mode_legacy_state_t *state)
{
    if (state->mode == MODE_EXERCISE)
    {
        state->duanlian_k = 0.75F;
        state->Motion_detection_threshold = 0.5F;
    }
    else if (state->mode == MODE_DEMO)
    {
        state->current_load_gear = 2;
    }
    else
    {
        state->motor_torque_max = 3;
    }
}

/**
 * @brief 设置柔和模式第 4 挡的幅值及变化量参数。
 * @details 调用前已计算同挡强力上限；
 * 上限减 2 N·m，中/高速变化量参数设为 0.7/1.4 N·m 每周期。
 * 最终物理上限由外层综合。
 * @param[in,out] state 业务任务独占的模式上下文；输入快照已准备，时间单位 s，力矩单位 N·m。
 * @note 直接更新：motor_torque_max、motor_torque_rate_max。
 * @note 直接更新：motor_torque_rate_last_max。
 */
static void ModeLegacyPrepare_phase_7(mode_legacy_state_t *state)
{
    state->motor_torque_max = state->motor_torque_max - 2;
    state->motor_torque_rate_max = 0.7F;
    state->motor_torque_rate_last_max = 1.4F;
}

/**
 * @brief 设置第 4 挡非强力/柔和分支参数。
 * @details 锻炼分支记录旧 KD=1、阈值=0.6（当前不下发）；
 * 演示记录旧索引 3（新模块不使用）；
 * 其余分支幅值设为 4 N·m。
 * @param[in,out] state 业务任务独占的模式上下文；输入快照已准备，时间单位 s，力矩单位 N·m。
 * @note 直接更新：duanlian_k、Motion_detection_threshold。
 * @note 直接更新：current_load_gear、motor_torque_max。
 */
static void ModeLegacyPrepare_phase_8(mode_legacy_state_t *state)
{
    if (state->mode == MODE_EXERCISE)
    {
        state->duanlian_k = 1.0F;
        state->Motion_detection_threshold = 0.6F;
    }
    else if (state->mode == MODE_DEMO)
    {
        state->current_load_gear = 3;
    }
    else
    {
        state->motor_torque_max = 4;
    }
}

/**
 * @brief 设置柔和模式第 5 挡的幅值及变化量参数。
 * @details 调用前已计算同挡强力上限；
 * 上限减 2 N·m，中/高速变化量参数设为 0.8/1.5 N·m 每周期。
 * 最终物理上限由外层综合。
 * @param[in,out] state 业务任务独占的模式上下文；输入快照已准备，时间单位 s，力矩单位 N·m。
 * @note 直接更新：motor_torque_max、motor_torque_rate_max。
 * @note 直接更新：motor_torque_rate_last_max。
 */
static void ModeLegacyPrepare_phase_9(mode_legacy_state_t *state)
{
    state->motor_torque_max = state->motor_torque_max - 2;
    state->motor_torque_rate_max = 0.8F;
    state->motor_torque_rate_last_max = 1.5F;
}

/**
 * @brief 设置第 5 挡非强力/柔和分支参数。
 * @details 锻炼分支记录旧 KD=1.25、阈值=0.7（当前不下发）；
 * 演示记录旧索引 4（新模块不使用）；
 * 其余分支幅值设为 5 N·m。
 * @param[in,out] state 业务任务独占的模式上下文；输入快照已准备，时间单位 s，力矩单位 N·m。
 * @note 直接更新：duanlian_k、Motion_detection_threshold。
 * @note 直接更新：current_load_gear、motor_torque_max。
 */
static void ModeLegacyPrepare_phase_10(mode_legacy_state_t *state)
{
    if (state->mode == MODE_EXERCISE)
    {
        state->duanlian_k = 1.25F;
        state->Motion_detection_threshold = 0.7F;
    }
    else if (state->mode == MODE_DEMO)
    {
        state->current_load_gear = 4;
    }
    else
    {
        state->motor_torque_max = 5;
    }
}

/**
 * @brief 设置柔和模式第 6 挡的幅值及变化量参数。
 * @details 调用前已计算同挡强力上限；
 * 上限减 2 N·m，中/高速变化量参数设为 0.8/1.5 N·m 每周期。
 * 最终物理上限由外层综合。
 * @param[in,out] state 业务任务独占的模式上下文；输入快照已准备，时间单位 s，力矩单位 N·m。
 * @note 直接更新：motor_torque_max、motor_torque_rate_max。
 * @note 直接更新：motor_torque_rate_last_max。
 */
static void ModeLegacyPrepare_phase_11(mode_legacy_state_t *state)
{
    state->motor_torque_max = state->motor_torque_max - 2;
    state->motor_torque_rate_max = 0.8F;
    state->motor_torque_rate_last_max = 1.5F;
}

/**
 * @brief 设置第 6 挡非强力/柔和分支参数。
 * @details 锻炼分支记录旧 KD=1.5、阈值=0.8（当前不下发）；
 * 演示记录旧索引 5（新模块不使用）；
 * 其余分支幅值设为 6 N·m。
 * @param[in,out] state 业务任务独占的模式上下文；输入快照已准备，时间单位 s，力矩单位 N·m。
 * @note 直接更新：duanlian_k、Motion_detection_threshold。
 * @note 直接更新：current_load_gear、motor_torque_max。
 */
static void ModeLegacyPrepare_phase_12(mode_legacy_state_t *state)
{
    if (state->mode == MODE_EXERCISE)
    {
        state->duanlian_k = 1.5F;
        state->Motion_detection_threshold = 0.8F;
    }
    else if (state->mode == MODE_DEMO)
    {
        state->current_load_gear = 5;
    }
    else
    {
        state->motor_torque_max = 6;
    }
}

/**
 * @brief 设置柔和模式第 7 挡的幅值及变化量参数。
 * @details 调用前已计算同挡强力上限；
 * 上限减 2 N·m，中/高速变化量参数设为 0.9/1.6 N·m 每周期。
 * 最终物理上限由外层综合。
 * @param[in,out] state 业务任务独占的模式上下文；输入快照已准备，时间单位 s，力矩单位 N·m。
 * @note 直接更新：motor_torque_max、motor_torque_rate_max。
 * @note 直接更新：motor_torque_rate_last_max。
 */
static void ModeLegacyPrepare_phase_13(mode_legacy_state_t *state)
{
    state->motor_torque_max = state->motor_torque_max - 2;
    state->motor_torque_rate_max = 0.9F;
    state->motor_torque_rate_last_max = 1.6F;
}

/**
 * @brief 设置第 7 挡非强力/柔和分支参数。
 * @details 锻炼分支记录旧 KD=1.75、阈值=0.9（当前不下发）；
 * 演示记录旧索引 6（新模块不使用）；
 * 其余分支幅值设为 7 N·m。
 * @param[in,out] state 业务任务独占的模式上下文；输入快照已准备，时间单位 s，力矩单位 N·m。
 * @note 直接更新：duanlian_k、Motion_detection_threshold。
 * @note 直接更新：current_load_gear、motor_torque_max。
 */
static void ModeLegacyPrepare_phase_14(mode_legacy_state_t *state)
{
    if (state->mode == MODE_EXERCISE)
    {
        state->duanlian_k = 1.75F;
        state->Motion_detection_threshold = 0.9F;
    }
    else if (state->mode == MODE_DEMO)
    {
        state->current_load_gear = 6;
    }
    else
    {
        state->motor_torque_max = 7;
    }
}

/**
 * @brief 设置柔和模式第 8 挡的幅值及变化量参数。
 * @details 调用前已计算同挡强力上限；
 * 上限减 2 N·m，中/高速变化量参数设为 1.0/1.7 N·m 每周期。
 * 最终物理上限由外层综合。
 * @param[in,out] state 业务任务独占的模式上下文；输入快照已准备，时间单位 s，力矩单位 N·m。
 * @note 直接更新：motor_torque_max、motor_torque_rate_max。
 * @note 直接更新：motor_torque_rate_last_max。
 */
static void ModeLegacyPrepare_phase_15(mode_legacy_state_t *state)
{
    state->motor_torque_max = state->motor_torque_max - 2;
    state->motor_torque_rate_max = 1.0F;
    state->motor_torque_rate_last_max = 1.7F;
}

/**
 * @brief 设置第 8 挡非强力/柔和分支参数。
 * @details 锻炼分支记录旧 KD=2、阈值=1.0（当前不下发）；
 * 演示记录旧索引 7（新模块不使用）；
 * 其余分支幅值设为 8 N·m。
 * @param[in,out] state 业务任务独占的模式上下文；输入快照已准备，时间单位 s，力矩单位 N·m。
 * @note 直接更新：duanlian_k、Motion_detection_threshold。
 * @note 直接更新：current_load_gear、motor_torque_max。
 */
static void ModeLegacyPrepare_phase_16(mode_legacy_state_t *state)
{
    if (state->mode == MODE_EXERCISE)
    {
        state->duanlian_k = 2.0F;
        state->Motion_detection_threshold = 1.0F;
    }
    else if (state->mode == MODE_DEMO)
    {
        state->current_load_gear = 7;
    }
    else
    {
        state->motor_torque_max = 8;
    }
}

/**
 * @brief 准备当前挡位参数、算法坐标和速度均值。
 * @details 按模式/挡位给出幅值、角差增益和变化量参数，更新左右 50 点窗口。
 * 小步/偏弱所需五点滤波在各模式内更新；
 * 本函数不直接计算完整助力波形。
 * @param[in,out] state 业务任务独占的模式上下文；输入快照已准备，时间单位 s，力矩单位 N·m。
 * @note 直接更新：motor_torque_max、walk_torque_k。
 * @note 直接更新：motor_torque_rate_max、motor_torque_rate_last_max。
 * @note 直接更新：torque_run_threshold、speed_abs_sum_L。
 * @note 直接更新：i、lingzu_speedL_beffer。
 * @note 直接更新：speed_abs_mean_L、speed_abs_sum_R。
 * @note 直接更新：lingzu_speedR_beffer、speed_abs_mean_R。
 * @note 直接更新：lingzu_angRcorrect、lingzu_angLcorrect。
 * @note 直接更新：lingzu_angRL、lingzu_speedRL。
 * @note 直接更新：lingzu_speedR、lingzu_speedL。
 * @note 直接更新：Acceleration_TX_speed_R、Acceleration_TX_speed_L。
 * @note 直接更新：MAX_Acceleration_TX_speed_R、MAX_Acceleration_TX_speed_L。
 * @note 直接更新：ang_abs_sum、lingzu_angRL_beffer。
 * @note 直接更新：ang_abs_mean、speed_abs_sum。
 * @note 直接更新：lingzu_speedRL_beffer、speed_abs_mean。
 * @note 直接更新：ang_abs_mean_k_slow、ang_abs_mean_k_fast。
 * @note 直接更新：ang_abs_mean_kk、ang_RL_k。
 * @note 子函数还会继续更新对应的力矩/滤波/阶段状态；本函数不直接发送 CAN 帧。
 */
void ModeLegacyPrepare(mode_legacy_state_t *state)
{
    switch (state->powerlevel_number)
    {
    case ONE_FILES:
        state->motor_torque_max = (((ONE_FILES - 1) * (state->MAX_tourque - MIN_TOURQUE)) / 7) + MIN_TOURQUE;
        state->walk_torque_k = 0.2F;
        if (state->mode == MODE_STRONG)
        {
            state->motor_torque_rate_max = 0.5F;
            state->motor_torque_rate_last_max = 1.1F;
        }
        else if (state->mode == MODE_SOFT)
        {
            ModeLegacyPrepare_phase_1(state);
        }
        else
        {
            ModeLegacyPrepare_phase_2(state);
        }
        break;

    case TWO_FILES:
        state->motor_torque_max = (((TWO_FILES - 1) * (state->MAX_tourque - MIN_TOURQUE)) / 7) + MIN_TOURQUE;
        state->walk_torque_k = 0.3F;
        if (state->mode == MODE_STRONG)
        {
            state->motor_torque_rate_max = 0.6F;
            state->motor_torque_rate_last_max = 1.2F;
        }
        else if (state->mode == MODE_SOFT)
        {
            ModeLegacyPrepare_phase_3(state);
        }
        else
        {
            ModeLegacyPrepare_phase_4(state);
        }
        break;

    case THREE_FILES:
        state->motor_torque_max =
            (((THREE_FILES - 1) * (state->MAX_tourque - MIN_TOURQUE)) / 7) + MIN_TOURQUE;
        state->walk_torque_k = 0.5F;
        if (state->mode == MODE_STRONG)
        {
            state->motor_torque_rate_max = 0.6F;
            state->motor_torque_rate_last_max = 1.3F;
        }
        else if (state->mode == MODE_SOFT)
        {
            ModeLegacyPrepare_phase_5(state);
        }
        else
        {
            ModeLegacyPrepare_phase_6(state);
        }
        break;

    case FOUR_FILES:
        state->motor_torque_max = (((FOUR_FILES - 1) * (state->MAX_tourque - MIN_TOURQUE)) / 7) + MIN_TOURQUE;
        state->walk_torque_k = 0.6F;
        if (state->mode == MODE_STRONG)
        {
            state->motor_torque_rate_max = 0.7F;
            state->motor_torque_rate_last_max = 1.4F;
        }
        else if (state->mode == MODE_SOFT)
        {
            ModeLegacyPrepare_phase_7(state);
        }
        else
        {
            ModeLegacyPrepare_phase_8(state);
        }
        break;

    case FIVE_FILES:
        state->motor_torque_max = (((FIVE_FILES - 1) * (state->MAX_tourque - MIN_TOURQUE)) / 7) + MIN_TOURQUE;
        state->walk_torque_k = 0.7F;
        if (state->mode == MODE_STRONG)
        {
            state->motor_torque_rate_max = 0.8F;
            state->motor_torque_rate_last_max = 1.5F;
        }
        else if (state->mode == MODE_SOFT)
        {
            ModeLegacyPrepare_phase_9(state);
        }
        else
        {
            ModeLegacyPrepare_phase_10(state);
        }
        break;

    case SIX_FILES:
        state->motor_torque_max = (((SIX_FILES - 1) * (state->MAX_tourque - MIN_TOURQUE)) / 7) + MIN_TOURQUE;
        state->walk_torque_k = 0.8F;
        if (state->mode == MODE_STRONG)
        {
            state->motor_torque_rate_max = 0.9F;
            state->motor_torque_rate_last_max = 1.6F;
        }
        else if (state->mode == MODE_SOFT)
        {
            ModeLegacyPrepare_phase_11(state);
        }
        else
        {
            ModeLegacyPrepare_phase_12(state);
        }
        break;

    case SEVEN_FILES:
        state->motor_torque_max =
            (((SEVEN_FILES - 1) * (state->MAX_tourque - MIN_TOURQUE)) / 7) + MIN_TOURQUE;
        state->walk_torque_k = 0.9F;
        state->torque_run_threshold = 1.5F;
        if (state->mode == MODE_STRONG)
        {
            state->motor_torque_rate_max = 1.0F;
            state->motor_torque_rate_last_max = 1.6F;
        }
        else if (state->mode == MODE_SOFT)
        {
            ModeLegacyPrepare_phase_13(state);
        }
        else
        {
            ModeLegacyPrepare_phase_14(state);
        }
        break;

    case EIGHT_FILES:
        state->motor_torque_max =
            (((EIGHT_FILES - 1) * (state->MAX_tourque - MIN_TOURQUE)) / 7) + MIN_TOURQUE;
        state->walk_torque_k = 0.9F;
        state->torque_run_threshold = 1.5F;
        if (state->mode == MODE_STRONG)
        {
            state->motor_torque_rate_max = 1.1F;
            state->motor_torque_rate_last_max = 1.7F;
        }
        else if (state->mode == MODE_SOFT)
        {
            ModeLegacyPrepare_phase_15(state);
        }
        else
        {
            ModeLegacyPrepare_phase_16(state);
        }
        break;

    default:
        break;
    }

    state->speed_abs_sum_L -= fabsf(state->lingzu_speedL_beffer[0]);
    for (state->i = 0; state->i < (SPRRD_NUMBER - 1); state->i++)
    {
        state->lingzu_speedL_beffer[state->i] = state->lingzu_speedL_beffer[state->i + 1];
    }

    state->lingzu_speedL_beffer[SPRRD_NUMBER - 1] = state->TX_speed_L;
    state->speed_abs_sum_L += fabsf(state->TX_speed_L);
    state->speed_abs_mean_L = state->speed_abs_sum_L / SPRRD_NUMBER;
    state->speed_abs_sum_R -= fabsf(state->lingzu_speedR_beffer[0]);
    for (state->i = 0; state->i < (SPRRD_NUMBER - 1); state->i++)
    {
        state->lingzu_speedR_beffer[state->i] = state->lingzu_speedR_beffer[state->i + 1];
    }

    state->lingzu_speedR_beffer[SPRRD_NUMBER - 1] = state->TX_speed_R;
    state->speed_abs_sum_R += fabsf(state->TX_speed_R);
    state->speed_abs_mean_R = state->speed_abs_sum_R / SPRRD_NUMBER;
    state->lingzu_angRcorrect = state->TX_ang_R;
    state->lingzu_angLcorrect = state->TX_ang_L;
    state->lingzu_angRL = state->lingzu_angRcorrect - state->lingzu_angLcorrect;
    state->lingzu_speedRL = state->TX_speed_R - state->TX_speed_L;
    state->lingzu_speedR = state->TX_speed_R;
    state->lingzu_speedL = state->TX_speed_L;
    state->Acceleration_TX_speed_R = state->last_TX_speed_R - state->speed_abs_mean_R;
    state->Acceleration_TX_speed_L = state->last_TX_speed_L - state->speed_abs_mean_L;
    if (fabsf(state->Acceleration_TX_speed_R) > state->MAX_Acceleration_TX_speed_R)
    {
        state->MAX_Acceleration_TX_speed_R = state->Acceleration_TX_speed_R;
    }
    if (fabsf(state->Acceleration_TX_speed_L) > state->MAX_Acceleration_TX_speed_L)
    {
        state->MAX_Acceleration_TX_speed_L = state->Acceleration_TX_speed_L;
    }
    if ((state->lingzu_speedRL <= 1) && (state->lingzu_speedRL >= (-1)))
    {
        state->lingzu_speedRL = 0;
    }
    state->ang_abs_sum -= fabsf(state->lingzu_angRL_beffer[0]);
    for (state->i = 0; state->i < (SPRRD_NUMBER - 1); state->i++)
    {
        state->lingzu_angRL_beffer[state->i] = state->lingzu_angRL_beffer[state->i + 1];
    }

    state->lingzu_angRL_beffer[SPRRD_NUMBER - 1] = state->lingzu_angRL;
    state->ang_abs_sum += fabsf(state->lingzu_angRL);
    state->ang_abs_mean = state->ang_abs_sum / SPRRD_NUMBER;
    state->speed_abs_sum -= fabsf(state->lingzu_speedRL_beffer[0]);
    for (state->i = 0; state->i < (SPRRD_NUMBER - 1); state->i++)
    {
        state->lingzu_speedRL_beffer[state->i] = state->lingzu_speedRL_beffer[state->i + 1];
    }

    state->lingzu_speedRL_beffer[SPRRD_NUMBER - 1] = state->lingzu_speedRL;
    state->speed_abs_sum += fabsf(state->lingzu_speedRL);
    state->speed_abs_mean = state->speed_abs_sum / SPRRD_NUMBER;
    state->ang_abs_mean_k_slow = 1.0F;
    state->ang_abs_mean_k_fast = 1.0F;
    state->ang_abs_mean_kk = 1.0F;
    state->ang_RL_k = 1.0F;
}
