/*
 * 左右偏弱共用核心：由对侧动作触发本侧正弦助力。
 * 左偏弱：右侧触发，阈值 0.25，左侧输出主力矩；右偏弱反向映射，阈值保留 0.5。
 * 先对速度及逐样本速度差做 5 点加权滤波，满足触发条件后等待触发侧原始速度 > 0。
 * 设 T = requested_step_period：先延迟约 0.2*T，再将助力段计时 t 从零开始。
 * H = 0.85*T；主助力侧 Tmain = -motor_torque_max * sin(PI*t/H)。
 * 配合侧 Tother = -0.25*Tmain；t >= H 时两侧清零，t >= T 时复位。
 * 助力 t > 0.4 s 后再次满足触发条件，也可复位；该周期已算出的力矩留到下周期清除。
 * 初次动作检测至结束还包括等待正向运动和延迟，不能将 T 当作完整总时长。
 * 输出为算法坐标的 N·m，统一限幅和左右电机方向转换在 mode_actuator.c。
 */
/* Shared X1 asymmetric-assistance core; thresholds retain the original calibration. */
#include "Control/mode_legacy_internal.h"
#include <stddef.h>

#define WEAK_WARMUP_S 1.0F
#define WEAK_WARMUP_COMPLETE_S 1.1F
#define WEAK_ACTIVE_FRACTION 0.85F
#define WEAK_DELAY_FRACTION 0.2F
#define WEAK_RETRIGGER_S 0.4F
#define WEAK_DERIVATIVE_THRESHOLD 0.2F
#define WEAK_OPPOSITE_THRESHOLD 0.1F
#define WEAK_COUNTER_TORQUE_RATIO (-0.25F)
#define WEAK_DIFF_SCALE 10.0F
#define WEAK_WAIT_FORWARD 0U
#define WEAK_DELAY 1U
#define WEAK_ASSIST 2U

typedef struct
{
    uint8_t trigger_step;
    float trigger_threshold;
    bool assist_left;
} weak_parameters_t;

typedef struct
{
    float velocity;
    float derivative;
    float opposite_velocity;
    float raw_velocity;
} weak_trigger_t;

static const weak_parameters_t s_left_weak = {LITTLESTEP_RIGHT, 0.25F, true};
static const weak_parameters_t s_right_weak = {LITTLESTEP_LEFT, 0.5F, false};

/**
 * @brief 将两侧偏弱算法力矩意图同时清零。
 * @details 输入输出为调用者持有的 state；
 * 不改变 timer、相位、滤波历史或触发标记，也不直接发送电机停止命令。
 * @param[in,out] state 业务任务独占的模式上下文；输入快照已准备，时间单位 s，力矩单位 N·m。
 * @note 直接更新：motorL_torque、motorR_torque。
 */
static void clear_torque(mode_legacy_state_t *state)
{
    state->motorL_torque = 0.0F;
    state->motorR_torque = 0.0F;
}

/**
 * @brief 更新单侧五点速度和逐样本速度差滤波。
 * @details velocity_rpm 转 rad/s 后入窗；
 * 新差值=本次速度-前一速度，未除 dt。
 * 原地移动两个历史数组；
 * 两个输出指针返回各自与固定权重的点积，尚未乘旧比例 10。
 * 所有指针与窗口由内部调用者保证有效。
 * @param velocity_rpm 本侧瞬时反馈速度，rpm。
 * @param velocity_buffer 原地更新的 5 点速度历史，rad/s。
 * @param diff_buffer 原地更新的 5 点逐样本速度差历史，未除以 dt。
 * @param velocity_weights 只读的 5 点速度权重。
 * @param diff_weights 只读的 5 点速度差权重。
 * @param velocity_sum 写回本侧速度加权和，rad/s。
 * @param diff_sum 写回本侧速度差加权和，尚未乘旧比例 10。
 */
static void filter_side(float velocity_rpm, float velocity_buffer[LITTLESTEP_FILTERWINDOW_LENGTH],
                        float diff_buffer[LITTLESTEP_FILTERWINDOW_LENGTH],
                        const float velocity_weights[LITTLESTEP_FILTERWINDOW_LENGTH],
                        const float diff_weights[LITTLESTEP_FILTERWINDOW_LENGTH], float *velocity_sum,
                        float *diff_sum)
{
    uint32_t index;
    for (index = 0U; index < (LITTLESTEP_FILTERWINDOW_LENGTH - 1U); index++)
    {
        velocity_buffer[index] = velocity_buffer[index + 1U];
        diff_buffer[index] = diff_buffer[index + 1U];
    }
    velocity_buffer[LITTLESTEP_FILTERWINDOW_LENGTH - 1U] = velocity_rpm * rpm2radps;
    diff_buffer[LITTLESTEP_FILTERWINDOW_LENGTH - 1U] = velocity_buffer[LITTLESTEP_FILTERWINDOW_LENGTH - 1U] -
                                                       velocity_buffer[LITTLESTEP_FILTERWINDOW_LENGTH - 2U];
    *velocity_sum = 0.0F;
    *diff_sum = 0.0F;
    for (index = 0U; index < LITTLESTEP_FILTERWINDOW_LENGTH; index++)
    {
        *velocity_sum += velocity_buffer[index] * velocity_weights[index];
        *diff_sum += diff_buffer[index] * diff_weights[index];
    }
}

/**
 * @brief 更新双侧滤波历史和偏弱触发特征。
 * @details 读取 state 瞬时 rpm 与权重，分别更新左右五点窗口；
 * 复制加权速度，速度差加权和另乘 10。
 * 该特征不是严格物理加速度，不计算力矩。
 * @param[in,out] state 业务任务独占的模式上下文；输入快照已准备，时间单位 s，力矩单位 N·m。
 * @note 直接更新：little_step_jointvel_right_convolution、little_step_jointvel_left_convolution。
 * @note 直接更新：little_step_jointvel_right_diff_convolution、little_step_jointvel_left_diff_convolution。
 */
static void update_filters(mode_legacy_state_t *state)
{
    filter_side(state->lingzu_speedR, state->little_step_jointvel_right_buffer,
                state->little_step_jointvel_right_diff_buffer, state->little_step_jointvel_filterwindow,
                state->little_step_jointvel_diff_filterwindow, &state->jointvel_right_convolution,
                &state->jointvel_right_diff_convolution);
    filter_side(state->lingzu_speedL, state->little_step_jointvel_left_buffer,
                state->little_step_jointvel_left_diff_buffer, state->little_step_jointvel_filterwindow,
                state->little_step_jointvel_diff_filterwindow, &state->jointvel_left_convolution,
                &state->jointvel_left_diff_convolution);
    state->little_step_jointvel_right_convolution = state->jointvel_right_convolution;
    state->little_step_jointvel_left_convolution = state->jointvel_left_convolution;
    state->little_step_jointvel_right_diff_convolution =
        state->jointvel_right_diff_convolution * WEAK_DIFF_SCALE;
    state->little_step_jointvel_left_diff_convolution =
        state->jointvel_left_diff_convolution * WEAK_DIFF_SCALE;
}

/**
 * @brief 将左右输入映射成共用的触发侧视图。
 * @details assist_left 为真时选右侧触发及左侧对照，否则相反。
 * 返回滤波速度、速度差指标、对侧速度和原始 rpm；
 * 不修改 state，避免左右复制触发公式。
 * @param state 只读模式上下文，包含双侧滤波特征及原始 rpm。
 * @param parameters 侧别配置；assist_left 决定右触发或左触发。
 * @return 按触发侧归一化的特征副本，未修改原上下文。
 */
static weak_trigger_t select_trigger(const mode_legacy_state_t *state, const weak_parameters_t *parameters)
{
    weak_trigger_t trigger;
    if (parameters->assist_left)
    {
        trigger.velocity = state->little_step_jointvel_right_convolution;
        trigger.derivative = state->little_step_jointvel_right_diff_convolution;
        trigger.opposite_velocity = state->little_step_jointvel_left_convolution;
        trigger.raw_velocity = state->lingzu_speedR;
    }
    else
    {
        trigger.velocity = state->little_step_jointvel_left_convolution;
        trigger.derivative = state->little_step_jointvel_left_diff_convolution;
        trigger.opposite_velocity = state->little_step_jointvel_right_convolution;
        trigger.raw_velocity = state->lingzu_speedL;
    }
    return trigger;
}

/**
 * @brief 判断归一化后的触发侧是否满足候选动作条件。
 * @details 读取 trigger 与侧别参数；
 * 速度>侧别阈值、速度差指标>0.2、对侧速度<0.1 才返回 true。
 * 左偏弱阈值为 0.25，右偏弱为 0.5；
 * 不改变相位。
 * @param trigger 归一化的触发侧与对侧特征，只读。
 * @param parameters 包含该模式触发速度阈值的只读配置。
 * @return 三个动作阈值同时满足时返回 true。
 */
static bool triggered(const weak_trigger_t *trigger, const weak_parameters_t *parameters)
{
    return (trigger->velocity > parameters->trigger_threshold) &&
           (trigger->derivative > WEAK_DERIVATIVE_THRESHOLD) &&
           (trigger->opposite_velocity < WEAK_OPPOSITE_THRESHOLD);
}

/* 仅按选中的助力侧分配同一条正弦波，避免左右维护两份公式。 */
/**
 * @brief 按当前偏弱助力段时间计算并分配正弦力矩。
 * @details 调用者已准备 H=0.85*T 且 H>0。
 * 主侧=-A*sin(PI*t/H)，配合侧=-0.25*主侧；
 * t>=H 同时清零。
 * 只计算当前值，不增加 t 或复位相位。
 * @param[in,out] state 业务任务独占的模式上下文；输入快照已准备，时间单位 s，力矩单位 N·m。
 * @note 直接更新：motorL_torque、motorR_torque。
 * @note 子函数还会继续更新对应的力矩/滤波/阶段状态；本函数不直接发送 CAN 帧。
 * @param parameters 选择左侧或右侧主助力；对侧取 -0.25 倍。
 */
static void output_assistance(mode_legacy_state_t *state, const weak_parameters_t *parameters)
{
    float torque =
        -state->motor_torque_max * sinf((PI / state->little_step_half_T) * state->little_step_timer);
    if (parameters->assist_left)
    {
        state->motorL_torque = torque;
        state->motorR_torque = WEAK_COUNTER_TORQUE_RATIO * torque;
    }
    else
    {
        state->motorR_torque = torque;
        state->motorL_torque = WEAK_COUNTER_TORQUE_RATIO * torque;
    }
    if (state->little_step_timer >= state->little_step_half_T)
    {
        clear_torque(state);
    }
}

/**
 * @brief 推进偏弱正弦段，处理完整结束和再次触发。
 * @details t += 0.01 s 后计算力矩；
 * t>=T 则 t=0、status=RESET；
 * 否则 t>0.4 s 且再次触发也将 status 复位，后者本周期保留已计算力矩，下一周期清除。
 * @param[in,out] state 业务任务独占的模式上下文；输入快照已准备，时间单位 s，力矩单位 N·m。
 * @note 直接更新：little_step_timer、little_step_status。
 * @note 子函数还会继续更新对应的力矩/滤波/阶段状态；本函数不直接发送 CAN 帧。
 * @param parameters 主助力侧及再次触发阈值。
 * @param trigger 本周期触发特征，用于检查是否提前复位。
 */
static void advance_assistance(mode_legacy_state_t *state, const weak_parameters_t *parameters,
                               const weak_trigger_t *trigger)
{
    state->little_step_timer += CONTROL_DT;
    output_assistance(state, parameters);
    if (state->little_step_timer >= state->little_step_end_T)
    {
        state->little_step_timer = 0.0F;
        state->little_step_status = LITTLESTEP_RESET;
    }
    if ((state->little_step_timer > WEAK_RETRIGGER_S) && triggered(trigger, parameters))
    {
        state->little_step_status = LITTLESTEP_RESET;
    }
}

/* 等待正向运动 -> 延迟 0.2*T -> 正弦助力；阶段切换后下一周期才开始助力段。 */
/**
 * @brief 推进偏弱等待、延迟及助力三个子阶段。
 * @details 原始触发侧速度>0 时由 WAIT 转 DELAY，同周期开始延迟计时并清力矩；
 * 延迟>0.2*T 后 t 清零并标记 ASSIST，下一周期开始正弦；
 * 已处于 ASSIST 时调用助力推进。
 * @param[in,out] state 业务任务独占的模式上下文；输入快照已准备，时间单位 s，力矩单位 N·m。
 * @note 直接更新：weak_step_flag、little_step_timer。
 * @note 子函数还会继续更新对应的力矩/滤波/阶段状态；本函数不直接发送 CAN 帧。
 * @param parameters 当前偏弱侧别参数。
 * @param trigger 本周期归一化触发视图，包含等待正向运动所需的原始速度。
 */
static void advance_active(mode_legacy_state_t *state, const weak_parameters_t *parameters,
                           const weak_trigger_t *trigger)
{
    if ((state->weak_step_flag == WEAK_WAIT_FORWARD) && (trigger->raw_velocity > 0.0F))
    {
        state->weak_step_flag = WEAK_DELAY;
    }
    if (state->weak_step_flag == WEAK_DELAY)
    {
        state->little_step_timer += CONTROL_DT;
        clear_torque(state);
        if (state->little_step_timer > (WEAK_DELAY_FRACTION * state->little_step_end_T))
        {
            state->little_step_timer = 0.0F;
            state->weak_step_flag = WEAK_ASSIST;
        }
    }
    else if (state->weak_step_flag == WEAK_ASSIST)
    {
        advance_assistance(state, parameters, trigger);
    }
    else
    {
        clear_torque(state);
    }
}

/**
 * @brief 按侧别参数推进一周期共用偏弱状态机。
 * @details 选择触发侧/助力侧及不同阈值，约 1 s 后更新滤波。
 * RESET 用来接受触发，触发后等待正向运动、延迟、再正弦助力；
 * 所有状态由唯一业务任务持有。
 * @param[in,out] state 业务任务独占的模式上下文；输入快照已准备，时间单位 s，力矩单位 N·m。
 * @note 直接更新：little_step_start_timer、little_step_end_T。
 * @note 直接更新：little_step_half_T、little_step_status。
 * @note 直接更新：little_step_timer、weak_step_flag。
 * @note 子函数还会继续更新对应的力矩/滤波/阶段状态；本函数不直接发送 CAN 帧。
 * @param mode 仅接受 MODE_LEFTWEAK 或 MODE_RIGHTWEAK；其他枚举直接返回。
 */
void ModeWeakStep(mode_legacy_state_t *state, control_mode_t mode)
{
    const weak_parameters_t *parameters;
    weak_trigger_t trigger;
    if ((state == NULL) || ((mode != MODE_LEFTWEAK) && (mode != MODE_RIGHTWEAK)))
    {
        return;
    }
    parameters = (mode == MODE_LEFTWEAK) ? &s_left_weak : &s_right_weak;
    state->little_step_start_timer += CONTROL_DT;
    if (state->little_step_start_timer < WEAK_WARMUP_S)
    {
        clear_torque(state);
        return;
    }
    state->little_step_start_timer = WEAK_WARMUP_COMPLETE_S;
    update_filters(state);
    state->little_step_end_T = state->requested_step_period;
    state->little_step_half_T = WEAK_ACTIVE_FRACTION * state->little_step_end_T;
    trigger = select_trigger(state, parameters);
    if (state->little_step_status == LITTLESTEP_RESET)
    {
        if (triggered(&trigger, parameters))
        {
            state->little_step_status = parameters->trigger_step;
        }
        state->little_step_timer = 0.0F;
        state->weak_step_flag = WEAK_WAIT_FORWARD;
        clear_torque(state);
    }
    else if (state->little_step_status == parameters->trigger_step)
    {
        advance_active(state, parameters, &trigger);
    }
}
