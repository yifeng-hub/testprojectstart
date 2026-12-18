/*
 * 独立的主动脱离绑缚探测：可覆盖正常模式力矩，并设置探测速度/KD。
 * 仅在实际强力/柔和、有效双侧速度和力矩反馈下运行；静止且步态包络为零约 0.5 s 后探测。
 * 每侧以前一周期速度目标和滤波速度形成误差：I -= 0.0002*(target - measured)。
 * 低速时 I 清零，否则钳位在 [-0.5, 0.5] N·m；探测前馈力矩 = -0.5 + I，约为 [-1, 0] N·m。
 * 阶段推进产生 0.3/0.5 rad/s 的速度目标，KD=4；这不是正常模式的纯力矩输出。
 * 符合脱离速度窗口并持续到规定时长则锁存脱离；力矩/速度超出退出条件则取消探测。
 * 脱离或反馈无效时输出 inhibit，由调度器停止；取消/切换不会隐式清除已锁存脱离。
 * 返回的是算法方向下的意图，最终限幅、死区、左右方向和 MIT 编码仍由 mode_actuator.c 完成。
 */
#include "wear_detection.h"
#include <math.h>
#include <stddef.h>
#include <string.h>

#define WEAR_DT_S 0.01F
#define WEAR_WINDOW 10U
#define WEAR_STILL_RPM 2.0F
#define WEAR_STILL_S 0.5F
#define WEAR_STAGE_S 0.3F
#define WEAR_KD 4.0F
#define WEAR_BIAS_NM (-0.5F)
#define WEAR_INTEGRAL_LIMIT 0.5F
#define WEAR_INTEGRAL_GAIN 0.0002F
#define WEAR_RPM_TO_RAD_S 0.10471975511965977F
#define WEAR_ESCAPE_RAD_S 4.0F
typedef enum
{
    PROBE_FIRST = 0,
    PROBE_SETTLE = 1,
    PROBE_CONFIRM = 2,
    PROBE_DETACHED = 3
} probe_stage_t;
typedef struct
{
    probe_stage_t stage;
    float elapsed_s;
    float integral_nm;
    float target_rad_s;
    float torque_window[WEAR_WINDOW];
} wear_side_t;
static wear_side_t s_sides[MODE_CONTROL_SIDE_COUNT];
static float s_still_s;
static bool s_probing;
static bool s_detached;

/**
 * @brief 取消当前探测并清双侧阶段与积分。
 * @details 清计时、窗口、目标和 probing 标记；
 * 保留 s_detached，防止切模式或丢数据时隐式解除脱离锁存。
 */
void WearDetection_Cancel(void)
{
    memset(s_sides, 0, sizeof(s_sides));
    s_still_s = 0.0F;
    s_probing = false;
}

/**
 * @brief 明确复位穿戴探测及脱离锁存。
 * @details 先执行 Cancel，再清 s_detached；
 * 应由业务任务所有者在确认停止与重新穿戴后调用，不用于每周期自动恢复。
 */
void WearDetection_Reset(void)
{
    WearDetection_Cancel();
    s_detached = false;
}

/**
 * @brief 读取穿戴探测当前是否活动。
 * @details 返回 s_probing，供正常步态禁止切相；
 * 该标记不是正确穿戴确认，也不等于当前已提交探测帧。
 * @return 探测活动标记；不等于正确穿戴确认。
 */
bool WearDetection_ProbeActive(void)
{
    return s_probing;
}

/**
 * @brief 更新单侧十点实际力矩均值。
 * @details torque 单位 N·m；
 * 原地移动 side->torque_window，加入新样本并返回均值。
 * 复位后的空位为零，初期窗口包含零值；
 * 不进行积分或阶段切换。
 * @param side 原地更新的单侧探测上下文，其力矩窗口归该侧独占。
 * @param torque 当前实际反馈力矩，N·m。
 * @return 含当前样本的十点力矩均值，N·m。
 */
static float filter_torque(wear_side_t *side, float torque)
{
    uint8_t index;
    float sum = torque;
    for (index = 0U; index < (WEAR_WINDOW - 1U); index++)
    {
        side->torque_window[index] = side->torque_window[index + 1U];
        sum += side->torque_window[index];
    }
    side->torque_window[WEAR_WINDOW - 1U] = torque;
    return sum / (float)WEAR_WINDOW;
}

/**
 * @brief 检查滤波速度是否落在当前探测窗口。
 * @details speed 单位 rad/s；
 * first 为真采用严格开区间 (0.2,0.4)，否则为 (0.33,0.6)。
 * 只返回布尔判断，边界值不算满足。
 * @param speed 本侧滤波速度，rad/s。
 * @param first true 为首个速度窗口，false 为最终确认窗口。
 * @return 严格位于当前开区间内返回 true。
 */
static bool in_window(float speed, bool first)
{
    return first ? ((speed > 0.2F) && (speed < 0.4F)) : ((speed > 0.33F) && (speed < 0.6F));
}

/**
 * @brief 累计连续满足速度窗口的时间并推进单侧探测阶段。
 * @details 窗口不满足时计时清零，确认阶段还退回 FIRST；
 * 连续满足超过 0.3 s 后，first 分支进 SETTLE，否则进 DETACHED，并将计时清零。
 * @param side 原地更新的当前单侧阶段及连续满足时间。
 * @param speed 当前滤波速度，rad/s。
 * @param first 当前是否检查第一阶段窗口。
 */
static void advance_window(wear_side_t *side, float speed, bool first)
{
    if (!in_window(speed, first))
    {
        side->elapsed_s = 0.0F;
        if (!first)
        {
            side->stage = PROBE_FIRST;
        }
        return;
    }
    side->elapsed_s += WEAR_DT_S;
    if (side->elapsed_s > WEAR_STAGE_S)
    {
        side->stage = first ? PROBE_SETTLE : PROBE_DETACHED;
        side->elapsed_s = 0.0F;
    }
}

/**
 * @brief 推进单侧探测速度目标和阶段状态。
 * @details FIRST 目标 0.3 rad/s 并检查首窗口；
 * SETTLE 目标 0.5 并等待>0.3 s；
 * CONFIRM 目标 0.5 并检查确认窗口。
 * 原地更新 target、stage、elapsed，不直接写探测力矩。
 * @param side 原地更新的单侧目标、阶段及计时状态。
 * @param speed 当前滤波速度，rad/s，用于窗口判断。
 */
static void advance_side(wear_side_t *side, float speed)
{
    switch (side->stage)
    {
    case PROBE_FIRST:
        side->target_rad_s = 0.3F;
        advance_window(side, speed, true);
        break;
    case PROBE_SETTLE:
        side->target_rad_s = 0.5F;
        side->elapsed_s += WEAR_DT_S;
        if (side->elapsed_s > WEAR_STAGE_S)
        {
            side->stage = PROBE_CONFIRM;
            side->elapsed_s = 0.0F;
        }
        break;
    case PROBE_CONFIRM:
        side->target_rad_s = 0.5F;
        advance_window(side, speed, false);
        break;
    default:
        side->target_rad_s = 0.0F;
        break;
    }
}

/* 探测前馈力矩来自固定偏置加积分修正；速度目标和 KD 由另一个阶段推进函数给出。 */
/**
 * @brief 用上周期速度目标误差修正本侧探测前馈力矩。
 * @details speed 为滤波 rad/s；
 * abs(speed)<0.1 时 I=0，否则 I-=0.0002*(旧 target-speed)，I 限 +/-0.5 N·m。
 * 返回 -0.5+I；
 * 更新积分但不推进目标阶段，调用顺序必须保留。
 * @param side 原地更新 integral_nm；读取其上一周期 target_rad_s。
 * @param speed 当前滤波速度，rad/s。
 * @return 本侧探测前馈力矩，N·m，不含速度/KD 在电机端产生的闭环力矩。
 */
static float integrate_side(wear_side_t *side, float speed)
{
    if (fabsf(speed) < 0.1F)
    {
        side->integral_nm = 0.0F;
    }
    else
    {
        side->integral_nm -= WEAR_INTEGRAL_GAIN * (side->target_rad_s - speed);
        side->integral_nm = fminf(WEAR_INTEGRAL_LIMIT, fmaxf(-WEAR_INTEGRAL_LIMIT, side->integral_nm));
    }
    return WEAR_BIAS_NM + side->integral_nm;
}

/**
 * @brief 验证探测所需的真实速度与力矩反馈。
 * @details 要求 motor_valid 和 torque_valid，双侧电机与独立力矩采样均不老于 30 ms，力矩/速度均为有限数。
 * 只读 input；
 * 不能用电流数值直接替代力矩。
 * @param input 只读实际速度/力矩与独立采样时间戳，调用者保证非空。
 * @param now 当前主控单调时间，ms。
 * @return 双侧输入、独立时间戳和数值均合法时返回 true。
 */
bool WearDetection_FeedbackValid(const mode_control_input_t *input, uint32_t now)
{
    uint8_t side;
    if ((input == NULL) || !input->motor_valid || !input->torque_valid)
    {
        return false;
    }
    for (side = 0U; side < MODE_CONTROL_SIDE_COUNT; side++)
    {
        if (((uint32_t)(now - input->received_ms[side]) > MODE_CONTROL_MAX_AGE_MS) ||
            ((uint32_t)(now - input->torque_received_ms[side]) > MODE_CONTROL_MAX_AGE_MS) ||
            !isfinite(input->torque_nm[side]) || !isfinite(input->velocity_rpm[side]))
        {
            return false;
        }
    }
    return true;
}

/**
 * @brief 判断本周期是否应放弃主动探测。
 * @details 两侧正常模式意图的绝对值均>3 N·m，或任一路实际力矩均值<-2.5/>0.5 N·m、速度绝对值>4 rad/s 时返回 true。
 * 返回只表示退出探测，不等于检出脱离。
 * @param input 只读双侧实际瞬时速度，rpm。
 * @param mode 只读正常模式原始力矩意图，N·m。
 * @param torque 只读的双侧 10 点实际力矩均值，N·m。
 * @return 应退出探测返回 true；不代表脱离已经锁存。
 */
static bool escaped_probe(const mode_control_input_t *input, const mode_control_output_t *mode,
                          const float torque[MODE_CONTROL_SIDE_COUNT])
{
    uint8_t side;
    if ((fabsf(mode->torque_nm[0]) > 3.0F) && (fabsf(mode->torque_nm[1]) > 3.0F))
    {
        return true;
    }
    for (side = 0U; side < MODE_CONTROL_SIDE_COUNT; side++)
    {
        if ((torque[side] < -2.5F) || (torque[side] > 0.5F) ||
            ((fabsf(input->velocity_rpm[side]) * WEAR_RPM_TO_RAD_S) > WEAR_ESCAPE_RAD_S))
        {
            return true;
        }
    }
    return false;
}

/**
 * @brief 累计进入主动探测所需的连续静止时间。
 * @details 双侧瞬时速度绝对值<2 rpm 且正常步态包络恰为零时累计，否则清零。
 * 超过 0.5 s 设置 s_probing 并清计时；
 * 本调用不立即给出探测力矩，下一周期进入 run_probe。
 * @param input 只读双侧瞬时速度，rpm。
 * @param mode 只读正常步态包络，必须恰为零才累计等待。
 */
static void wait_still(const mode_control_input_t *input, const mode_control_output_t *mode)
{
    if ((fabsf(input->velocity_rpm[0]) < WEAR_STILL_RPM) &&
        (fabsf(input->velocity_rpm[1]) < WEAR_STILL_RPM) && (mode->gait_envelope == 0.0F))
    {
        s_still_s += WEAR_DT_S;
    }
    else
    {
        s_still_s = 0.0F;
    }
    if (s_still_s > WEAR_STILL_S)
    {
        s_probing = true;
        s_still_s = 0.0F;
    }
}

/**
 * @brief 生成双侧探测覆盖意图并检查脱离锁存。
 * @details 先将模式的绝对速度均值由 rpm 转 rad/s，使用旧目标计算积分力矩，再推进速度目标。
 * 输出 bias+I、当前目标和 KD=4；
 * 任侧达到 DETACHED 则锁存 s_detached，外层随后清空输出并置 inhibit。
 * @param mode 提供左右绝对速度均值，rpm。
 * @param output 写回探测力矩、目标速度、KD 及 override 状态。
 */
static void run_probe(const mode_control_output_t *mode, wear_output_t *output)
{
    uint8_t side;
    for (side = 0U; side < MODE_CONTROL_SIDE_COUNT; side++)
    {
        float speed = mode->filtered_velocity_rpm[side] * WEAR_RPM_TO_RAD_S;
        output->torque_nm[side] = integrate_side(&s_sides[side], speed);
        advance_side(&s_sides[side], speed);
        output->velocity_rad_s[side] = s_sides[side].target_rad_s;
        output->kd[side] = WEAR_KD;
        if (s_sides[side].stage == PROBE_DETACHED)
        {
            s_detached = true;
        }
    }
    output->override_mode = true;
    output->state = WEAR_PROBING;
}

/**
 * @brief 推进穿戴监督，决定不覆盖、主动覆盖或抑制输出。
 * @details 先处理已锁存脱离，再检查模式/反馈并更新力矩均值。
 * 等待、探测与取消分支各有明确返回；
 * 新脱离同周期清覆盖命令并置 inhibit。
 * 调度器负责最终停止。
 * @param enabled 配置是否允许主动探测，不会因此自动清除脱离锁存。
 * @param input 只读实际电机及力矩反馈。
 * @param mode 只读实际模式、正常力矩意图、滤波速度与步态包络。
 * @param now_ms 当前单调时间，ms。
 * @param output 写回监控、覆盖或抑制结果；非空时先清零。
 */
void WearDetection_Step(bool enabled, const mode_control_input_t *input, const mode_control_output_t *mode,
                        uint32_t now_ms, wear_output_t *output)
{
    float torque[MODE_CONTROL_SIDE_COUNT];
    if (output == NULL)
    {
        return;
    }
    memset(output, 0, sizeof(*output));
    if (s_detached)
    {
        output->state = WEAR_DETACHED;
        output->inhibit = true;
        return;
    }
    if (!enabled || (mode == NULL) || !mode->valid ||
        ((mode->effective_mode != MODE_STRONG) && (mode->effective_mode != MODE_SOFT)))
    {
        WearDetection_Cancel();
        return;
    }
    if ((input == NULL) || !WearDetection_FeedbackValid(input, now_ms))
    {
        WearDetection_Cancel();
        output->state = WEAR_INPUT_INVALID;
        output->inhibit = true;
        return;
    }
    torque[0] = filter_torque(&s_sides[0], input->torque_nm[0]);
    torque[1] = filter_torque(&s_sides[1], input->torque_nm[1]);
    output->state = WEAR_MONITORING;
    if (!s_probing)
    {
        wait_still(input, mode);
        return;
    }
    if (escaped_probe(input, mode, torque))
    {
        WearDetection_Cancel();
        return;
    }
    run_probe(mode, output);
    if (s_detached)
    {
        WearDetection_Cancel();
        memset(output, 0, sizeof(*output));
        output->state = WEAR_DETACHED;
        output->inhibit = true;
    }
}
