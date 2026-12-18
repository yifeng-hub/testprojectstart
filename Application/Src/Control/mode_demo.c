/*
 * 演示模式：主控内部位置误差换算为力矩，输出端仍只发力矩。
 * 左右目标角度 = center +/- amplitude*sin(2*PI*t/period)，左右参考反相。
 * 每侧力矩 T = P*(目标角度 - 实测角度) - D*实测速度，再限制到本模式内部力矩上限。
 * 这里沿用旧 X1 的 deg、rpm 输入和配套经验系数；不是弧度制 MIT 刚度直接换算。
 * 挡位选择内部 P、D、限幅；每周期以 5% 比例靠近目标，减少挡位变化突跳。
 * 默认 center=-30 deg、amplitude=50 deg、period=1 s；参考范围不是机械允许范围。
 * 此处 P/D 是主控计算力矩的参数，并不写入 MIT 的 KP/KD 字段。
 * 计算出的 N·m 后续仍经 mode_actuator.c 的物理限幅、变化量限制和方向转换。
 */
#include "Control/mode_demo.h"
#include <math.h>
#include <stddef.h>

#define DEMO_PERIOD_S 1.0F
#define DEMO_DT_S 0.01F
#define DEMO_PI 3.14159265358979323846F
#define DEMO_CENTER_DEG (-30.0F)
#define DEMO_AMPLITUDE_DEG 50.0F
#define DEMO_SMOOTH 0.05F
#define DEMO_GEAR_COUNT 8U
typedef struct
{
    float kp;
    float kd;
    float limit;
} demo_load_t;
static const demo_load_t s_loads[DEMO_GEAR_COUNT] = {
    {0.05F, 0.07F, 6.0F},  {0.08F, 0.065F, 8.0F},  {0.12F, 0.06F, 10.0F}, {0.15F, 0.055F, 12.0F},
    {0.18F, 0.05F, 14.0F}, {0.22F, 0.045F, 16.0F}, {0.26F, 0.04F, 18.0F}, {0.30F, 0.035F, 20.0F}};
static demo_load_t s_load;
static float s_time_s;

/**
 * @brief 复位演示轨迹和内部 P/D 平滑状态。
 * @details 相位时间清零；
 * 恢复 P=0.05、D=0.06、内部上限 6 N·m。
 * 此操作本身不向电机发送命令。
 */
void ModeDemoReset(void)
{
    s_load.kp = 0.05F;
    s_load.kd = 0.06F;
    s_load.limit = 6.0F;
    s_time_s = 0.0F;
}

/**
 * @brief 将左右反相正弦角度参考换算成两侧力矩。
 * @details 验证指针/挡位后先平滑 P/D/限幅，再推进 0.01 s 相位。
 * T=P*(参考 deg-反馈 deg)-D*反馈 rpm，并做内部幅值限制；
 * 最终物理限制和 MIT 编码另行完成。
 * @param gear 1..8 挡，选择内部 P/D 和力矩限值。
 * @param position_deg 只读双侧位置数组，deg。
 * @param velocity_rpm 只读双侧速度数组，rpm。
 * @param torque_nm 写回双侧演示力矩，N·m；无效参数时直接返回，不写数组。
 */
void ModeDemoStep(uint8_t gear, const float position_deg[2], const float velocity_rpm[2], float torque_nm[2])
{
    const demo_load_t *target;
    float wave;
    uint8_t side;
    if ((gear == 0U) || (gear > DEMO_GEAR_COUNT) || (position_deg == NULL) || (velocity_rpm == NULL) ||
        (torque_nm == NULL))
    {
        return;
    }
    target = &s_loads[gear - 1U];
    s_load.kp += (target->kp - s_load.kp) * DEMO_SMOOTH;
    s_load.kd += (target->kd - s_load.kd) * DEMO_SMOOTH;
    s_load.limit += (target->limit - s_load.limit) * DEMO_SMOOTH;
    s_time_s += DEMO_DT_S;
    if (s_time_s >= DEMO_PERIOD_S)
    {
        s_time_s -= DEMO_PERIOD_S;
    }
    /* 先生成目标角度；位置误差项与速度阻尼项在本地相加得到 torque，不发送目标角度。 */
    wave = DEMO_AMPLITUDE_DEG * sinf(2.0F * DEMO_PI * s_time_s / DEMO_PERIOD_S);
    torque_nm[0] = s_load.kp * (DEMO_CENTER_DEG + wave - position_deg[0]) - s_load.kd * velocity_rpm[0];
    torque_nm[1] = s_load.kp * (DEMO_CENTER_DEG - wave - position_deg[1]) - s_load.kd * velocity_rpm[1];
    for (side = 0U; side < 2U; side++)
    {
        torque_nm[side] = fminf(s_load.limit, fmaxf(-s_load.limit, torque_nm[side]));
    }
}
