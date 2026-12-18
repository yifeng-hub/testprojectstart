/* phase_N 仅为旧深层代码的拆分编号，不是执行次序或真实状态机阶段。 */
/*
 * 微调模式：在小步正弦力矩上增加左右独立增益。
 * 触发、约 1 s 进入等待、重复触发抑制、结束及对侧提前结束规则与小步相同。
 * 设 T = requested_step_period，H = 0.9*T，t 为相位计时：
 *   左侧触发：TL = -motor_torque_max * sin(PI*t/H) * left_increment_k；TR = -0.3*TL。
 *   右侧触发：TR = -motor_torque_max * sin(PI*t/H) * right_increment_k；TL = -0.3*TR。
 * 因此这里微调的是左右力矩幅值，而不是位置零位；两个增益都为 1 时与小步核心相同。
 * t >= H 时清零；t >= T 时复位。增益乘法后的力矩仍需经过 mode_actuator.c 最终限幅。
 * motorL/R_torque 单位 N·m，为方向适配前的算法意图；本文件不直接发送 MIT。
 */
/* Extracted from X1 task_motor.c; equations preserved, state isolated. */
#include "Control/mode_legacy_internal.h"

/*
 * little_step_* 是旧小步算法家族的历史命名，微调复用同一脉冲/相位模型，并非误入小步模式。
 * 1. little_step_start_timer：模式进入后的累计时间，约 1 s 前不执行该模式滤波与助力。
 * 2. little_step_timer（RESET）：仅在 abs(左右速度差)<20 rpm 时累加，否则清零。
 *    它表示连续低相对速度等待时间，不是无条件运行的重复触发冷却时间；0.3 s 门槛
 *    与 little_step_trigger_status 共同决定是否允许同侧再次触发。
 * 3. 接受 LEFT/RIGHT 触发时 timer 清零；之后每周期加 0.01 s，用作 sin(PI*t/H) 中的 t。
 *    t>=H=0.9*T 时输出归零，t>=T 时回到 RESET；满足对侧动作条件也可提前清零复位。
 * 4. little_step_end_T=T 和 little_step_half_T=0.9*T 都是时长参数，并不是两个计时器。
 *    half_T 是历史名称，实际是 90% 的有效助力时长，并不等于周期的一半。
 *    例如 T=1.2 s，则有效正弦段 H=1.08 s，随后约 0.12 s 算法力矩意图为零。
 *    最终发送值还经过执行器的变化量限制，不能把算法清零直接理解为机械力矩瞬间为零。
 * 微调只在主侧正弦力矩上增加 left/right_increment_k；所有 timer 均按 s 保存。
 */

/**
 * @brief 累计等待阶段的连续低相对速度时间。
 * @details 仅 LITTLESTEP_RESET 且 abs(右速-左速)<20 rpm 时调用；
 * timer += 0.01 s，用于后续同侧重复触发判断，不是当前正弦波时间；
 * 左右速度差较小不等于双侧都静止。
 * @param[in,out] state 业务任务独占的模式上下文；输入快照已准备，时间单位 s，力矩单位 N·m。
 * @note 直接更新：little_step_timer。
 */
static void ModeAdjustStep_phase_1(mode_legacy_state_t *state)
{
    state->little_step_timer += 0.01F;
}

/**
 * @brief 相对速度较大时清零等待计时。
 * @details 仅等待触发阶段调用；
 * timer=0 后，短时间内同侧再次触发仍受 trigger_status 限制。
 * @param[in,out] state 业务任务独占的模式上下文；输入快照已准备，时间单位 s，力矩单位 N·m。
 * @note 直接更新：little_step_timer。
 */
static void ModeAdjustStep_phase_2(mode_legacy_state_t *state)
{
    state->little_step_timer = 0;
}

/**
 * @brief 接受右侧候选触发并处理同侧重复触发限制。
 * @details 调用前右候选动作条件已满足；
 * timer<0.3 s 时仅允许与上次不同侧，timer>=0.3 s 时允许再次右触发。
 * 接受后锁存右侧并清 timer。
 * @param[in,out] state 业务任务独占的模式上下文；输入快照已准备，时间单位 s，力矩单位 N·m。
 * @note 直接更新：little_step_status、little_step_trigger_status。
 * @note 直接更新：little_step_timer。
 */
static void ModeAdjustStep_phase_3(mode_legacy_state_t *state)
{
    if (state->little_step_timer < 0.3F)
    {
        if (state->little_step_trigger_status != LITTLESTEP_RIGHT)
        {
            state->little_step_status = LITTLESTEP_RIGHT;
            state->little_step_trigger_status = LITTLESTEP_RIGHT;
            state->little_step_timer = 0;
        }
    }
    else
    {
        state->little_step_status = LITTLESTEP_RIGHT;
        state->little_step_trigger_status = LITTLESTEP_RIGHT;
        state->little_step_timer = 0;
    }
}

/**
 * @brief 锁存左侧触发，开始新的左侧助力相位。
 * @details 将 status 与 trigger_status 都置左侧，timer 清零；
 * 当周期等待分支仍输出零，下一周期才开始累计正弦段时间。
 * @param[in,out] state 业务任务独占的模式上下文；输入快照已准备，时间单位 s，力矩单位 N·m。
 * @note 直接更新：little_step_status、little_step_trigger_status。
 * @note 直接更新：little_step_timer。
 */
static void ModeAdjustStep_phase_5(mode_legacy_state_t *state)
{
    state->little_step_status = LITTLESTEP_LEFT;
    state->little_step_trigger_status = LITTLESTEP_LEFT;
    state->little_step_timer = 0;
}

/**
 * @brief 在没有右候选触发时尝试左侧动作。
 * @details 检查左加权速度>0.3、左速度差指标>-0.1、右加权速度<0；
 * 再按等待 timer 与上次触发侧决定是否接受左触发。
 * @param[in,out] state 业务任务独占的模式上下文；输入快照已准备，时间单位 s，力矩单位 N·m。
 * @note 直接更新：little_step_status、little_step_trigger_status。
 * @note 直接更新：little_step_timer。
 * @note 子函数还会继续更新对应的力矩/滤波/阶段状态；本函数不直接发送 CAN 帧。
 */
static void ModeAdjustStep_phase_4(mode_legacy_state_t *state)
{
    if (((state->little_step_jointvel_left_convolution > 0.3F) &&
         (state->little_step_jointvel_left_diff_convolution > (-0.1F))) &&
        (state->little_step_jointvel_right_convolution < (-0.0F)))
    {
        if (state->little_step_timer < 0.3F)
        {
            if (state->little_step_trigger_status != LITTLESTEP_LEFT)
            {
                ModeAdjustStep_phase_5(state);
            }
        }
        else
        {
            state->little_step_status = LITTLESTEP_LEFT;
            state->little_step_trigger_status = LITTLESTEP_LEFT;
            state->little_step_timer = 0;
        }
    }
}

/**
 * @brief 推进右侧主助力相位，计算力矩并检查结束。
 * @details timer 此时表示距触发后的相位时间，先加 0.01 s；
 * H=0.9*T，TR=-A*sin(PI*timer/H)，TL=-0.3*TR。
 * timer>=H 清零，>=T 复位；
 * >0.4 s 后对侧动作和 IMU 条件可提前清零复位。
 *  微调模式 A=挡位幅值*right_increment_k，小步模式 A 只取挡位幅值。
 * @param[in,out] state 业务任务独占的模式上下文；输入快照已准备，时间单位 s，力矩单位 N·m。
 * @note 直接更新：little_step_timer、motorR_torque。
 * @note 直接更新：motorL_torque、little_step_status。
 */
static void ModeAdjustStep_phase_6(mode_legacy_state_t *state)
{
    state->little_step_timer += 0.01F;
    /* 右侧主力矩先乘右侧独立增益，配合侧再取其 -0.3 倍。 */
    state->motorR_torque =
        ((-state->motor_torque_max) * sinf((PI / state->little_step_half_T) * state->little_step_timer)) *
        state->right_increment_k;
    state->motorL_torque = (-0.3F) * state->motorR_torque;
    if (state->little_step_timer >= state->little_step_half_T)
    {
        state->motorR_torque = 0;
        state->motorL_torque = 0;
    }
    if (state->little_step_timer >= state->little_step_end_T)
    {
        state->motorR_torque = 0;
        state->motorL_torque = 0;
        state->little_step_timer = 0;
        state->little_step_status = LITTLESTEP_RESET;
    }
    if (((((state->little_step_timer > 0.4F) && (state->little_step_jointvel_left_convolution > 0.3F)) &&
          (state->little_step_jointvel_left_diff_convolution > (-0.1F))) &&
         (state->little_step_jointvel_right_convolution < (-0.0F))) &&
        (state->world_gyro_x > 0.125F))
    {
        state->motorR_torque = 0;
        state->motorL_torque = 0;
        state->little_step_timer = 0;
        state->little_step_status = LITTLESTEP_RESET;
    }
}

/**
 * @brief 在左侧相位推进左主力矩及结束条件。
 * @details 仅 status==LEFT 生效；
 * timer 加 0.01 s，TL=-A*sin(PI*timer/H)，TR=-0.3*TL；
 * 有效段、完整周期及对侧动作提前结束与右侧对称。
 *  微调模式 A=挡位幅值*left_increment_k，小步模式 A 只取挡位幅值。
 * @param[in,out] state 业务任务独占的模式上下文；输入快照已准备，时间单位 s，力矩单位 N·m。
 * @note 直接更新：little_step_timer、motorL_torque。
 * @note 直接更新：motorR_torque、little_step_status。
 */
static void ModeAdjustStep_phase_7(mode_legacy_state_t *state)
{
    if (state->little_step_status == LITTLESTEP_LEFT)
    {
        state->little_step_timer += 0.01F;
        /* 左侧主力矩先乘左侧独立增益；最终上限仍由执行器约束。 */
        state->motorL_torque =
            ((-state->motor_torque_max) * sinf((PI / state->little_step_half_T) * state->little_step_timer)) *
            state->left_increment_k;
        state->motorR_torque = (-0.3F) * state->motorL_torque;
        if (state->little_step_timer >= state->little_step_half_T)
        {
            state->motorR_torque = 0;
            state->motorL_torque = 0;
        }
        if (state->little_step_timer >= state->little_step_end_T)
        {
            state->motorR_torque = 0;
            state->motorL_torque = 0;
            state->little_step_timer = 0;
            state->little_step_status = LITTLESTEP_RESET;
        }
        if (((((state->little_step_timer > 0.4F) && (state->little_step_jointvel_right_convolution > 0.3F)) &&
              (state->little_step_jointvel_right_diff_convolution > (-0.1F))) &&
             (state->little_step_jointvel_left_convolution < (-0.0F))) &&
            (state->world_gyro_x > 0.125F))
        {
            state->motorR_torque = 0;
            state->motorL_torque = 0;
            state->little_step_timer = 0;
            state->little_step_status = LITTLESTEP_RESET;
        }
    }
}

/**
 * @brief 推进一次微调模式计算，计时固定按 10 ms 累计。
 * @details 先累计 start_timer 等待约 1 s，再更新双侧滤波，T=配置周期、H=0.9*T。
 * RESET 分支的 timer 是低相对速度等待时间；
 * 接受触发清零后，它改为正弦段计时。
 * 右主侧额外乘 right_increment_k，左主侧乘 left_increment_k；
 * 最终限幅另由执行器处理。
 * @param[in,out] state 业务任务独占的模式上下文；输入快照已准备，时间单位 s，力矩单位 N·m。
 * @note 直接更新：little_step_start_timer、i。
 * @note 直接更新：little_step_jointvel_right_buffer、little_step_jointvel_left_buffer。
 * @note 直接更新：little_step_jointvel_right_diff_buffer、little_step_jointvel_left_diff_buffer。
 * @note 直接更新：jointvel_right_convolution、jointvel_left_convolution。
 * @note 直接更新：jointvel_right_diff_convolution、jointvel_left_diff_convolution。
 * @note 直接更新：little_step_jointvel_right_convolution、little_step_jointvel_left_convolution。
 * @note 直接更新：little_step_jointvel_right_diff_convolution、little_step_jointvel_left_diff_convolution。
 * @note 直接更新：little_step_end_T、little_step_half_T。
 * @note 直接更新：motorR_torque、motorL_torque。
 * @note 子函数还会继续更新对应的力矩/滤波/阶段状态；本函数不直接发送 CAN 帧。
 */
void ModeAdjustStep(mode_legacy_state_t *state)
{
    state->little_step_start_timer += 0.01F;
    if (state->little_step_start_timer >= 1.0F)
    {
        state->little_step_start_timer = 1.1F;
        for (state->i = 0; state->i < (LITTLESTEP_FILTERWINDOW_LENGTH - 1); state->i++)
        {
            state->little_step_jointvel_right_buffer[state->i] =
                state->little_step_jointvel_right_buffer[state->i + 1];
            state->little_step_jointvel_left_buffer[state->i] =
                state->little_step_jointvel_left_buffer[state->i + 1];
            state->little_step_jointvel_right_diff_buffer[state->i] =
                state->little_step_jointvel_right_diff_buffer[state->i + 1];
            state->little_step_jointvel_left_diff_buffer[state->i] =
                state->little_step_jointvel_left_diff_buffer[state->i + 1];
        }

        state->little_step_jointvel_right_buffer[LITTLESTEP_FILTERWINDOW_LENGTH - 1] =
            state->lingzu_speedR * rpm2radps;
        state->little_step_jointvel_left_buffer[LITTLESTEP_FILTERWINDOW_LENGTH - 1] =
            state->lingzu_speedL * rpm2radps;
        state->little_step_jointvel_right_diff_buffer[LITTLESTEP_FILTERWINDOW_LENGTH - 1] =
            state->little_step_jointvel_right_buffer[LITTLESTEP_FILTERWINDOW_LENGTH - 1] -
            state->little_step_jointvel_right_buffer[LITTLESTEP_FILTERWINDOW_LENGTH - 2];
        state->little_step_jointvel_left_diff_buffer[LITTLESTEP_FILTERWINDOW_LENGTH - 1] =
            state->little_step_jointvel_left_buffer[LITTLESTEP_FILTERWINDOW_LENGTH - 1] -
            state->little_step_jointvel_left_buffer[LITTLESTEP_FILTERWINDOW_LENGTH - 2];
        state->jointvel_right_convolution = 0;
        state->jointvel_left_convolution = 0;
        state->jointvel_right_diff_convolution = 0;
        state->jointvel_left_diff_convolution = 0;
        for (state->i = 0; state->i < LITTLESTEP_FILTERWINDOW_LENGTH; state->i++)
        {
            state->jointvel_right_convolution += state->little_step_jointvel_right_buffer[state->i] *
                                                 state->little_step_jointvel_filterwindow[state->i];
            state->jointvel_left_convolution += state->little_step_jointvel_left_buffer[state->i] *
                                                state->little_step_jointvel_filterwindow[state->i];
            state->jointvel_right_diff_convolution +=
                state->little_step_jointvel_right_diff_buffer[state->i] *
                state->little_step_jointvel_diff_filterwindow[state->i];
            state->jointvel_left_diff_convolution += state->little_step_jointvel_left_diff_buffer[state->i] *
                                                     state->little_step_jointvel_diff_filterwindow[state->i];
        }

        state->little_step_jointvel_right_convolution = state->jointvel_right_convolution;
        state->little_step_jointvel_left_convolution = state->jointvel_left_convolution;
        state->little_step_jointvel_right_diff_convolution = state->jointvel_right_diff_convolution * 10.0F;
        state->little_step_jointvel_left_diff_convolution = state->jointvel_left_diff_convolution * 10.0F;
        state->little_step_end_T = state->requested_step_period;
        state->little_step_half_T = 0.9F * state->little_step_end_T;
        if (state->little_step_status == LITTLESTEP_RESET)
        {
            if (fabsf(state->lingzu_speedRL) < 20.0F)
            {
                ModeAdjustStep_phase_1(state);
            }
            else
            {
                ModeAdjustStep_phase_2(state);
            }
            if (((state->little_step_jointvel_right_convolution > 0.3F) &&
                 (state->little_step_jointvel_right_diff_convolution > (-0.1F))) &&
                (state->little_step_jointvel_left_convolution < (-0.0F)))
            {
                ModeAdjustStep_phase_3(state);
            }
            else
            {
                ModeAdjustStep_phase_4(state);
            }
            state->motorR_torque = 0;
            state->motorL_torque = 0;
        }
        else if (state->little_step_status == LITTLESTEP_RIGHT)
        {
            ModeAdjustStep_phase_6(state);
        }
        else
        {
            ModeAdjustStep_phase_7(state);
        }
    }
    else
    {
        state->motorR_torque = 0;
        state->motorL_torque = 0;
    }
}
