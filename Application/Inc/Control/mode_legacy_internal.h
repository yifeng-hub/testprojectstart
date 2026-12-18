/* X1 algorithm state; private to the control modules. Units retain X1 conventions. */
#ifndef MODE_LEGACY_INTERNAL_H
#define MODE_LEGACY_INTERNAL_H
#include <stdint.h>
#include <stdbool.h>
#include <math.h>
#include "mode_control.h"
#define CONTROL_DT 0.01F
#define SPRRD_NUMBER 50U
#define LITTLESTEP_FILTERWINDOW_LENGTH 5U
#define WALK_SPEEDRL_COFFICIENT 0.05F
#define MIN_TOURQUE 4.0F
#define PI 3.14159265358979323846F
#define rpm2radps (2.0F * PI / 60.0F)
#define LITTLESTEP_RESET 0U
#define LITTLESTEP_LEFT 1U
#define LITTLESTEP_RIGHT 2U
#define ONE_FILES 1U
#define TWO_FILES 2U
#define THREE_FILES 3U
#define FOUR_FILES 4U
#define FIVE_FILES 5U
#define SIX_FILES 6U
#define SEVEN_FILES 7U
#define EIGHT_FILES 8U
/*
 * X1 迁移过渡上下文，由 mode_control.c 中唯一的静态实例 s_state 持有。
 * 它不是每个模式各分配一份，也不是穿戴检测的状态结构；模式切换时整体复位。
 *
 * 字段标签：
 * [状态] 跨周期保留的历史、滤波窗口、状态机或计时器。
 * [输入] 每周期从配置/传感器复制的快照，后续可与状态分离。
 * [派生] 本周期计算结果，供后续处理函数或输出使用。
 * [临时] 为拆分旧深层函数而提升到上下文的中间量，不需要跨周期存储。
 * [常参] 当前实现中固定的参数，可移至常量区或独立配置。
 * [遗留] 仅诊断、仅赋值或属于无效计算链，当前不影响最终控制输出。
 *
 * 当前目标布局：132 个字段，sizeof = 1400 B（ARMCLANG 链接映射已确认）。
 * 4 个 50 点窗口占 800 B；6 个 5 点数组占 120 B；标量占 458 B；对齐占 22 B。
 * 920 B 数组并非都必须留在 RAM：两组系数可放只读区，部分旧统计链可删除。
 * 此结构保留了旧变量名与迁移期间的临时量，不应视为最终精简后的状态设计。
 */
typedef struct
{
    float Acceleration_TX_speed_L;             /* [遗留] 左速均值的前后周期差，rpm；未除 dt，不是物理加速度。 */
    float Acceleration_TX_speed_R;             /* [遗留] 右速均值的前后周期差，rpm；当前仅更新旧诊断记录。 */
    float MAX_Acceleration_TX_speed_L;         /* [遗留] 左速度差旧诊断记录，赋值保留符号；不参与控制。 */
    float MAX_Acceleration_TX_speed_R;         /* [遗留] 右速度差旧诊断记录，赋值保留符号；不参与控制。 */
    float MAX_tourque;                         /* [输入] 配置的物理力矩上限，N·m；旧拼写保留。 */
    float Motion_detection_threshold;          /* [遗留] 旧锻炼挡位的运动阈值，当前只赋值，无消费者。 */
    uint32_t Poses_Number;                     /* [状态] 连续上楼姿态的控制周期计数，饱和至 30；不是步数。 */
    float TX_ang_L;                            /* [输入] 左关节位置快照，deg；随后复制至 lingzu_angLcorrect。 */
    float TX_ang_R;                            /* [输入] 右关节位置快照，deg；随后复制至 lingzu_angRcorrect。 */
    float TX_speed_L;                          /* [输入] 左速度快照，rpm；用于均值滤波及左右速度差。 */
    float TX_speed_R;                          /* [输入] 右速度快照，rpm；用于均值滤波及左右速度差。 */
    float Weaken_downward_pressure_k;          /* [遗留] 旧下压力削弱结果，无量纲；最终被置 1，未用于力矩。 */
    float Weaken_downward_pressure_kk;         /* [遗留] 下压力削弱链的角度分量，无量纲。 */
    float Weaken_downward_pressure_kx;         /* [遗留] 下压力削弱链的速度混合权重，无量纲。 */
    float alpha;                               /* [临时] 爬楼目标的一阶平滑权重，dt / smooth_time，最大为 1。 */
    float ang_RL_k;                            /* [临时] 左右相对摆角幅度修正系数，无量纲。 */
    float ang_abs_mean;                        /* [遗留] 50 点左右角度差绝对值均值，deg；当前无消费者。 */
    float ang_abs_mean_k;                      /* [派生] 摆角幅度综合系数；实际由触发角度计算，并非上述均值。 */
    float ang_abs_mean_k_fast;                 /* [临时] 摆角修正的递减分量，约为 1 - |触发角| / 80。 */
    float ang_abs_mean_k_slow;                 /* [临时] 摆角修正的递增分量，约为 |触发角| / 80。 */
    float ang_abs_mean_kk;                     /* [临时] 递增/递减摆角分量的插值权重，无量纲。 */
    float ang_abs_sum;                         /* [遗留] 角度差绝对值窗口累加和，deg；仅支撑未使用的均值。 */
    float climb_down_time_s;                   /* [常参] 爬楼目标下降的平滑时间，s；当前固定 0.3。 */
    float climb_stairs_k;                      /* [状态] 实际施加到左右助力的爬楼倍率，跨周期渐变。 */
    float climb_target_k;                      /* [状态] 平滑后的爬楼目标倍率，供实际倍率逐周期跟随。 */
    float climb_target_k_desired;              /* [状态] 姿态判定目标倍率，常态 1、持续上楼后 1.5。 */
    float climb_up_time_s;                     /* [常参] 爬楼目标上升的平滑时间，s；当前固定 0.5。 */
    float current;                             /* [临时] 本周期爬楼倍率平滑前的值；不是电流。 */
    uint8_t current_load_gear;                 /* [遗留] 旧演示负载索引 0..7；新演示模块直接使用配置挡位。 */
    float desired;                             /* [临时] 本周期待跟随的爬楼目标倍率。 */
    float down_t_k;                            /* [临时] 柔和模式下压渐入系数，由当前角差相对触发角差计算。 */
    float duanlian_k;                          /* [遗留] 旧锻炼 KD 参数；正常模式要求 KD=0，当前未下发。 */
    float extra_motorL_torque;                 /* [临时] 左速度附加力矩，N·m；限于 [-0.4, 0.4]。 */
    float extra_motorR_torque;                 /* [临时] 右速度附加力矩，N·m；限于 [-0.4, 0.4]。 */
    uint32_t i;                                /* [临时] 旧滤波循环下标；可以改为各函数的局部变量。 */
    float imu_world_vel_z_k;                   /* [派生] 世界 Z 角速度对应的转向助力衰减系数，无量纲。 */
    float imu_world_vel_z_radps_ave;           /* [输入] IMU 世界 Z 角速度均值，rad/s；由传感器生产者提供。 */
    float imu_world_y_vel_abs;                 /* [输入] 旧识别链的世界 Y 运动强度特征，非可保证准确的速度。 */
    float imu_world_z_k_min;                   /* [常参] 转向衰减系数下限，当前每周期设为 0.2。 */
    float jointvel_left_convolution;           /* [临时] 左 5 点速度加权和，rad/s，含带符号滤波系数。 */
    float jointvel_left_diff_convolution;      /* [临时] 左速度逐样本差的加权和，尚未乘旧比例 10。 */
    float jointvel_right_convolution;          /* [临时] 右 5 点速度加权和，rad/s，含带符号滤波系数。 */
    float jointvel_right_diff_convolution;     /* [临时] 右速度逐样本差的加权和，尚未乘旧比例 10。 */
    float last_TX_speed_L;                     /* [遗留] 前周期左绝对速度均值，rpm；只供旧速度差诊断。 */
    float last_TX_speed_R;                     /* [遗留] 前周期右绝对速度均值，rpm；只供旧速度差诊断。 */
    float last_imu_world_vel_z_k;              /* [状态] 上周期转向衰减系数；用于限制系数单周期变化。 */
    float last_walk_speedRL_threshold_k;       /* [遗留] 上周期旧速度阈值平滑量；当前实际阈值另由角度计算。 */
    float left_increment_k;                    /* [输入] 微调模式左侧力矩增益，无量纲。 */
    float lingzu_angLcorrect;                  /* [派生] 左关节算法角度，deg；当前直接等于输入，未另做校零。 */
    float lingzu_angRL;                        /* [派生] 右角减左角，deg；步态触发和力矩修正的相对摆角。 */
    float lingzu_angRL_beffer[SPRRD_NUMBER];   /* [遗留] 50 点角差历史，deg，200 B；旧绝对均值无消费者。 */
    float lingzu_angRcorrect;                  /* [派生] 右关节算法角度，deg；当前直接等于输入。 */
    float lingzu_speedL;                       /* [派生] 左瞬时速度，rpm；当前是 TX_speed_L 的副本。 */
    float lingzu_speedL_beffer[SPRRD_NUMBER];  /* [状态] 左 50 点速度历史，rpm，200 B；供绝对均值。 */
    float lingzu_speedR;                       /* [派生] 右瞬时速度，rpm；当前是 TX_speed_R 的副本。 */
    float lingzu_speedRL;                      /* [派生] 右速减左速，rpm；[-1, 1] 死区内置零。 */
    float lingzu_speedRL_beffer[SPRRD_NUMBER]; /* [遗留] 50 点速度差历史，rpm，200 B；仅供旧削弱分支。 */
    float lingzu_speedR_beffer[SPRRD_NUMBER];  /* [状态] 右 50 点速度历史，rpm，200 B；供绝对均值。 */
    float little_step_end_T;                   /* [派生] 当前小步/偏弱周期长度，s；由 requested_step_period 复制。 */
    float little_step_half_T;                  /* [派生] 正弦助力有效时长，s；微调/小步为周期的 0.9，偏弱为 0.85。 */
    float little_step_jointvel_diff_filterwindow[LITTLESTEP_FILTERWINDOW_LENGTH]; /* [常参] 5 点速度差权重，20 B；可放只读区。 */
    float little_step_jointvel_filterwindow[LITTLESTEP_FILTERWINDOW_LENGTH];      /* [常参] 5 点速度权重，20 B；可放只读区。 */
    float little_step_jointvel_left_buffer[LITTLESTEP_FILTERWINDOW_LENGTH];       /* [状态] 左 5 点速度历史，rad/s，20 B。 */
    float little_step_jointvel_left_convolution; /* [派生] 左加权速度，rad/s；用于小步/偏弱触发。 */
    float little_step_jointvel_left_diff_buffer[LITTLESTEP_FILTERWINDOW_LENGTH]; /* [状态] 左逐样本速度差历史，20 B；未除 dt。 */
    float little_step_jointvel_left_diff_convolution;                        /* [派生] 左速度差加权和乘 10；不是严格的 rad/s^2。 */
    float little_step_jointvel_right_buffer[LITTLESTEP_FILTERWINDOW_LENGTH]; /* [状态] 右 5 点速度历史，rad/s，20 B。 */
    float little_step_jointvel_right_convolution;                            /* [派生] 右加权速度，rad/s；用于小步/偏弱触发。 */
    float little_step_jointvel_right_diff_buffer[LITTLESTEP_FILTERWINDOW_LENGTH]; /* [状态] 右逐样本速度差历史，20 B；未除 dt。 */
    float little_step_jointvel_right_diff_convolution; /* [派生] 右速度差加权和乘 10；不是严格的 rad/s^2。 */
    float little_step_start_timer;                     /* [状态] 小步/偏弱模式进入后的等待时间，s；约 1 s 后允许计算。 */
    uint8_t little_step_status;                        /* [状态] 小步相位：0 复位、1 左侧、2 右侧。 */
    float little_step_timer;                           /* [状态] 当前小步相位或偏弱等待/助力阶段计时，s。 */
    uint8_t little_step_trigger_status;                /* [状态] 上一次小步触发侧；用于抑制短时间同侧再次触发。 */
    uint8_t mode;                                      /* [输入] 实际执行模式编号；AI 已在外层映射为强力或柔和。 */
    float motorL_torque;                               /* [派生] 左算法力矩意图，N·m；尚未经过最终限幅和方向适配。 */
    float motorR_torque;                               /* [派生] 右算法力矩意图，N·m；尚未经过最终限幅和方向适配。 */
    float motor_torque_max;                            /* [派生] 当前模式/挡位计算的力矩限值，N·m；输出层再取物理上限。 */
    float motor_torque_rate_last_max;                  /* [派生] 强力/柔和高速段变化量参数，N·m/周期；不是上周期值。 */
    float motor_torque_rate_max;                       /* [派生] 强力/柔和中速段变化量参数，N·m/周期。 */
    uint8_t output_max_index_start;                    /* [输入] 姿态类别快照；与 strong_output_max_index_start 来源相同。 */
    uint8_t powerlevel_number;                         /* [输入] 当前配置挡位，1..8；外部应先综合电量/温度等约束。 */
    float requested_step_period;                       /* [输入] 配置的小步/偏弱周期，s；外层验证范围 0.1..5。 */
    float right_increment_k;                           /* [输入] 微调模式右侧力矩增益，无量纲。 */
    float smooth_time;                                 /* [临时] 本次爬楼目标平滑使用的上升/下降时间，s。 */
    float speed_abs_mean;                              /* [遗留] 50 点左右速度差绝对值均值，rpm；仅供无效削弱链。 */
    float speed_abs_mean_L;                            /* [派生] 左 50 点绝对速度均值，rpm；输出给穿戴探测。 */
    float speed_abs_mean_R;                            /* [派生] 右 50 点绝对速度均值，rpm；输出给穿戴探测。 */
    float speed_abs_sum;                               /* [遗留] 左右速度差绝对值窗口累加和，rpm。 */
    float speed_abs_sum_L;                             /* [状态] 左绝对速度窗口累加和，rpm；支持增量更新均值。 */
    float speed_abs_sum_R;                             /* [状态] 右绝对速度窗口累加和，rpm；支持增量更新均值。 */
    bool speed_mode_swap_flag;                         /* [输入] 穿戴探测是否活动；活动时阻止正常步态切相。 */
    uint32_t step_number;                              /* [状态] 步态左右切相计数，饱和至 4294967290；当前未对外发布。 */
    float strong_k;                                    /* [常参] 强力模式主助力侧倍率，当前复位为 1，无外部更新。 */
    uint8_t strong_output_max_index_start;             /* [输入] 姿态类别副本；用于爬楼倍率和旧削弱分支。 */
    float torque_run_threshold;                        /* [遗留] 旧运动力矩阈值，高挡位设为 1.5；当前只赋值。 */
    float walk_angL_min;                               /* [状态] 左侧步态触发时的左关节角度，deg；供摆角幅度修正。 */
    float walk_angRL_max;                              /* [状态] 正角差侧触发时锁存并限制跳变后的角差，deg。 */
    float walk_angRL_max_delta;                        /* [临时] 正角差锁存值允许增加的幅度，deg。 */
    float walk_angRL_max_last;                         /* [状态] 上一次正角差触发值，deg；用于限制跨步跳变。 */
    float walk_angRL_min;                              /* [状态] 负角差侧触发时锁存并限制跳变后的角差，deg。 */
    float walk_angRL_min_delta;                        /* [临时] 负角差锁存值允许减小的幅度，deg。 */
    float walk_angRL_min_distance;                     /* [临时] 当前角差相对本步锁存极值的距离，deg；柔和模式使用。 */
    float walk_angRL_min_last;                         /* [状态] 上一次负角差触发值，deg；用于限制跨步跳变。 */
    float walk_angRL_threshold;                        /* [派生] 左右切相的角差阈值，deg；当前强力/柔和均设为 0。 */
    float walk_angR_min;                               /* [状态] 右侧步态触发时的右关节角度，deg；供摆角幅度修正。 */
    float walk_ang_time;                               /* [状态] 角差连续处于零阈值区的时长，s；控制力矩衰减。 */
    float walk_speedRL_ave;                            /* [状态] 上一完整步态相位的有符号速度差均值，rpm；选择变化率。 */
    float walk_speedRL_num;                            /* [状态] 当前步态相位的速度差样本数，旧实现以 float 保存。 */
    float walk_speedRL_sum;                            /* [状态] 当前相位的有符号速度差累加和，rpm。 */
    float walk_speedRL_threshold;                      /* [派生] 实际切相速度差阈值，rpm；依模式及当前关节角度计算。 */
    float walk_speedRL_threshold_k;                    /* [遗留] 旧姿态相关速度阈值平滑量；不再决定实际切相阈值。 */
    uint8_t walk_state;                                /* [状态] 交替步态相位：0 以左侧主力矩计算，1 以右侧计算。 */
    float walk_state_time;                             /* [状态] 当前交替步态相位的持续时间，s；防止过快切相。 */
    float walk_torque_ang_vel_L_k;                     /* [常参] 左角速度修正占位系数，当前每周期固定为 1。 */
    float walk_torque_ang_vel_R_k;                     /* [常参] 右角速度修正占位系数，当前每周期固定为 1。 */
    float walk_torque_correct_k;                       /* [派生] 根据当前角差与对侧锁存极值计算的波形修正系数。 */
    float walk_torque_damping;                         /* [遗留] 旧力矩衰减累加量，当前只在切相时清零，无消费者。 */
    float walk_torque_damping_k;                       /* [派生] 角差长时间为零时的力矩衰减系数，约 0.1..0.3 s 渐降。 */
    float walk_torque_k;                               /* [派生] 挡位对应的角差转力矩增益，N·m/deg。 */
    float walk_torque_time;                            /* [状态] 距上次步态触发的时间，s；用于时间包络。 */
    float walk_torque_time_k;                          /* [派生] 本周期三角形时间包络系数；为零时允许穿戴静止判定。 */
    float walk_torque_time_k1;                         /* [常参] 额外时间修正占位系数，当前每周期固定为 1。 */
    float walk_torque_time_t1;                         /* [状态] 本步包络上升结束时刻，s；触发时锁存。 */
    float walk_torque_time_t1_dt;                      /* [临时] 按触发角度计算包络上升时间时使用的基准，s。 */
    float walk_torque_time_t1_normal;                  /* [临时] 本周期候选包络上升时间，s；触发时写入 t1。 */
    float walk_torque_time_t2;                         /* [状态] 本步包络下降结束时刻，s；触发时锁存。 */
    float walk_torque_time_t2_normal;                  /* [临时] 本周期候选包络结束时间，s；触发时写入 t2。 */
    float walk_torque_vel_abs_k;                       /* [常参] 速度幅值修正占位系数，当前每周期固定为 1。 */
    float walk_torque_y_vel_abs_k;                     /* [遗留] 根据世界 Y 运动特征计算的系数，当前未乘入力矩。 */
    uint8_t weak_step_flag;                            /* [状态] 偏弱子阶段：0 等待正向运动、1 延迟、2 正弦助力。 */
    float world_gyro_x;                                /* [输入] IMU 世界 X 角速度，rad/s；小步/微调用于提前结束相位。 */
} mode_legacy_state_t;
void ModeLegacyReset(mode_legacy_state_t *state);
void ModeLegacyPrepare(mode_legacy_state_t *state);
void ModeGaitStep(mode_legacy_state_t *state);
void ModeAdjustStep(mode_legacy_state_t *state);
void ModeSmallStep(mode_legacy_state_t *state);
void ModeWeakStep(mode_legacy_state_t *state, control_mode_t mode);
#endif
