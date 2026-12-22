/*============================================================================
 * File: Application/Inc/canfd_app.h
 * Description: This file implements the CAN FD application-layer logic, status coordination, and task-level control flow.
 * Description (Chinese): 该文件实现 CAN FD 应用层逻辑、状态协调和任务级控制流程。
 * Project: S2 Mainboard
 * Note: This file is part of the project-specific firmware and is documented for readability, maintenance, and traceability.
 * Note (Chinese): 中英文说明用于快速了解本模块的职责和用途。
 * Bilingual documentation: English and Chinese descriptions are provided above.
 *============================================================================*/

#ifndef CANFD_APP_H
#define CANFD_APP_H
#include <stdint.h>
#include <stdbool.h>
#include "canfd_protocol.h"
#include "mode_control.h"
#include "gait_phase_model.h"

/* ISR 与任务分别更新独立计数，调试器可以实时读取。 */
typedef struct
{
    volatile int32_t init_result;
    volatile int32_t last_rx_result;
    volatile int32_t last_tx_result;
    volatile uint32_t rx_count;
    volatile uint32_t tx_count; /* 已提交到 BSP 队列的帧数，不表示对端已经收到。 */
    volatile uint32_t tx_fail_count;
    volatile uint32_t tx_complete_count;
    volatile uint32_t irq_error_count;
    volatile uint32_t requests_rejected;
    volatile uint32_t bus_off_recoveries;
    volatile uint32_t core_clock_hz;
    volatile uint32_t can_clock_hz;
    volatile uint32_t can_error_state;
    volatile uint32_t rx_queue_overflows;
} canfd_app_status_t;

extern volatile canfd_app_status_t g_canfd_app_status;
/* Initialize CAN, queues, synchronization, and protocol services / 初始化 CAN、队列、同步对象及协议服务 */
int32_t CANFD_AppInit(void);
/* Compatibility wrapper that processes pending RX and TX work / 兼容封装，同时处理待处理的接收与发送工作 */
void CANFD_AppProcess(void);

/* RX and TX tasks serialize protocol/OTA state through an internal mutex.
 * Init must run in the RX task after the scheduler starts, before TX starts.
 * All application APIs are task-only; Process is a compatibility wrapper.
 * RX 与 TX 任务通过内部互斥锁串行访问协议/OTA 状态。调度器启动后、TX 启动前必须由 RX 任务完成初始化。
 * 所有应用 API 仅供任务上下文调用；Process 是兼容封装。
 */
/* Drain already queued receive frames without blocking / 非阻塞地处理已排队的接收帧 */
void CANFD_AppProcessRx(void);
/* Block until an ISR-queued frame is available, then parse it in task context.
 * 阻塞等待中断排队的接收帧，然后在任务上下文中解析。
 */
void CANFD_AppWaitReceive(void);
/* Drain queued application requests and advance CAN/OTA transmission state / 处理应用请求队列并推进 CAN/OTA 发送状态 */
void CANFD_AppProcessTx(void);
void CANFD_AppProcessOTATx(void);

/* 返回 true 仅表示请求已进入任务队列；最终 ACK/NACK 由 GetNode 查询。
 * 禁止从 ISR 调用；帧入队时完整复制，无外部数据缓冲生命周期限制。
 * A true return means only that the request was queued; query GetNode for its final ACK/NACK.
 * Task context only; the frame is copied into the queue and need not remain alive afterward.
 */
bool CANFD_AppSubmit(const bsp_canfd_frame_t *frame, bool cyclic, uint16_t period_ms);
/* Queue a request to stop cyclic transmission for one node or all nodes / 将停止指定节点或全部节点周期发送的请求加入队列 */
bool CANFD_AppStopCycle(uint8_t node);
/* Copy the latest node status into the caller-provided output / 将最新节点状态复制到调用者提供的输出对象 */
bool CANFD_AppGetNode(uint8_t node, canfd_master_node_status_t *status);
/* Queue an OTA start request and copy the image descriptor / 将 OTA 启动请求入队并复制镜像描述符 */
bool CANFD_AppOTAStart(uint8_t node, const canfd_master_image_t *image);
/* Queue cancellation of the active OTA session / 将取消当前 OTA 会话的请求加入队列 */
bool CANFD_AppOTACancel(void);
/* Queue a status query for the active OTA session / 将查询当前 OTA 会话状态的请求加入队列 */
bool CANFD_AppOTAQuery(void);
/* Copy current OTA status into the caller-provided output / 将当前 OTA 状态复制到调用者提供的输出对象 */
void CANFD_AppOTAGetStatus(canfd_master_ota_status_t *status);

enum
{
    CANFD_MOTOR_UPDATE_LEFT = (1U << 0U),
    CANFD_MOTOR_UPDATE_RIGHT = (1U << 1U),
    CANFD_MOTOR_UPDATE_BOTH = CANFD_MOTOR_UPDATE_LEFT | CANFD_MOTOR_UPDATE_RIGHT
};

typedef struct
{
    uint8_t started;
    uint8_t current;
    uint8_t rejected;
} canfd_motor_update_result_t;

/* Exclusive use of the Update slot and motor bus for a staged motor update. */
bool CANFD_AppReserveMotorUpdate(void);
/* Starts a maintenance interlock and cancels motion before reserving the slot. */
bool CANFD_AppReservePriorityUpdate(void);
bool CANFD_AppPriorityUpdateReady(void);
canfd_motor_update_result_t CANFD_AppStartReservedMotorUpdate(uint8_t targets,
    const canfd_master_image_t *image, bool allow_partial, bool allow_downgrade);
bool CANFD_AppGetMotorUpdateStatus(uint8_t target, canfd_master_ota_status_t *status);
void CANFD_AppReleaseMotorUpdate(void);

/* Task-only business data publication: mode, gear, IMU values and validity. */
bool CANFD_AppLocalAlgorithmEnabled(void);
bool CANFD_AppPublishRegister(uint16_t address, uint32_t value);
bool CANFD_AppPublishVin(uint32_t vin_mv, uint16_t raw, uint32_t status);
bool CANFD_AppPublishBattery(bool soc_valid, uint8_t percent, bool current_valid, int16_t current_ma);
enum { CANFD_IMU_AXIS_COUNT = 3U };
typedef struct
{
    uint32_t sample_ms;
    int32_t accel_mg[CANFD_IMU_AXIS_COUNT];
    int32_t gyro_mdps[CANFD_IMU_AXIS_COUNT];
    int32_t attitude_mdeg[CANFD_IMU_AXIS_COUNT]; /* Roll, pitch, yaw. */
} canfd_imu_telemetry_t;
/* Publish a synchronized IMU sample. NULL clears its validity. Task context only. */
bool CANFD_AppPublishImuTelemetry(const canfd_imu_telemetry_t *sample);
/* Task-only. Selection starts dual-node MIT preparation. The CAN service
 * checks calibration, feedback and applicable sensors before enabling. */
typedef struct
{
    float gear_ratio[MODE_CONTROL_SIDE_COUNT]; /* Rotor turns per joint turn. */
} canfd_mode_joint_calibration_t;
bool CANFD_AppModeCalibrate(const canfd_mode_joint_calibration_t *calibration);
bool CANFD_AppModeZeroJoints(void);
/* Lock motion and firmware updates before the panel powers off. */
bool CANFD_AppRequestPowerOff(void);
bool CANFD_AppEnterPanelStandby(uint32_t *generation);
/* Request bilateral motor zero; strong mode starts after confirmations and fresh posture. */
bool CANFD_AppModeZeroAndStartStrong(uint8_t gear);
bool CANFD_AppSetGaitObservation(bool enabled);
bool CANFD_AppStartGaitAssist(void);
gait_phase_state_t CANFD_AppReadGait(gait_phase_input_t *input, uint32_t *generation);
void CANFD_AppWriteGait(uint32_t generation, const gait_phase_result_t *result);
bool CANFD_AppModeStartVelocityTest(void);
bool CANFD_AppModeStartManualMit(void);
/* Explicit panel exit: stop immediately, then resume disable-only standby. */
bool CANFD_AppModeLeaveVelocityTest(void);

typedef struct
{
    float velocity_rpm[MODE_CONTROL_SIDE_COUNT];
    uint32_t calibration_generation;
} canfd_posture_motor_feedback_t;

typedef struct
{
    uint32_t sample_ms;
    float roll_deg;
    float pitch_deg;
    float yaw_deg;
    float world_gyro_x_rad_s;
    float world_gyro_z_average_rad_s;
    float world_y_velocity_abs;
    control_posture_t posture;
    control_mode_t ai_mode;
} canfd_mode_posture_t;

/* Read the two calibrated motor velocities around the same IMU timestamp. */
bool CANFD_AppGetPostureFeedback(uint32_t imu_sample_ms, canfd_posture_motor_feedback_t *feedback);
/* NULL invalidates the IMU/recognition input while preserving separately published torque feedback. */
bool CANFD_AppPublishPosture(const canfd_mode_posture_t *posture, uint32_t calibration_generation);
bool CANFD_AppModeConfigure(const mode_control_config_t *config);
typedef enum
{
    CANFD_JOINT_ZERO_IDLE = 0U,
    CANFD_JOINT_ZERO_PENDING,
    CANFD_JOINT_ZERO_DONE,
    CANFD_JOINT_ZERO_FAILED
} canfd_joint_zero_status_t;

typedef struct
{
    control_mode_t mode;
    canfd_joint_zero_status_t joint_zero;
    uint32_t generation;
    uint16_t voltage_cv;
    uint8_t gear;
    uint8_t battery_percent;
    bool mode_selected;
    bool gait_observing;
    bool battery_valid;
    bool battery_from_gauge;
    bool motor_fault;
    uint8_t posture;
} canfd_panel_state_t;
/* Panel selections keep the established settings and use the standard mode authority checks. */
bool CANFD_AppModeSelect(control_mode_t mode, uint8_t gear);
bool CANFD_AppGetPanelState(canfd_panel_state_t *state);
bool CANFD_AppPublishModeSensors(const mode_control_input_t *sensors);
bool CANFD_AppGetModeSnapshot(mode_control_config_t *config, mode_control_input_t *input,
                              uint32_t *generation);
/* Stage the next bilateral MIT command. The CAN service owns physical transmission. */
bool CANFD_AppCommitModeOutput(uint32_t generation, uint32_t produced_ms,
                               const bsp_canfd_frame_t frames[MODE_CONTROL_SIDE_COUNT]);
void CANFD_AppAbortMode(uint32_t generation);
#endif
