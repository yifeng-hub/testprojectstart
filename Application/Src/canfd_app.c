/*============================================================================
 * File: Application/Src/canfd_app.c
 * Description: This file implements the CAN FD application-layer logic, status coordination, and task-level control flow.
 * Description (Chinese): 该文件实现 CAN FD 应用层逻辑、状态协调和任务级控制流程。
 * Project: S2 Mainboard
 * Note: This file is part of the project-specific firmware and is documented for readability, maintenance, and traceability.
 * Note (Chinese): 中英文说明用于快速了解本模块的职责和用途。
 * Bilingual documentation: English and Chinese descriptions are provided above.
 *============================================================================*/

#include "canfd_app.h"
#include <stdint.h>
#include <stdbool.h>
#include <stddef.h>
#include <string.h>
#include <math.h>
#include "FreeRTOS.h"
#include "task.h"
#include "queue.h"
#include "semphr.h"
#include "bsp_canfd.h"
#include "bsp_canfd_cfg.h"
#include "bsp_flash.h"
#include "bsp_vin_adc.h"
#include "canfd_local_update.h"
#include "ota_storage.h"
#include "mainboard_registers.h"
#include "mode_register_port.h"
#include "mainboard_control.h"
#include "canfd_tx_task.h"
#include "wear_detection.h"
#include "local_mode_config.h"
#include "Control/mode_sine_test.h"
#include "Control/mode_velocity_test.h"

#define APP_REQUEST_QUEUE_LENGTH 8U
#define APP_RECOVERY_PERIOD_MS 200U
#define MODE_DRAIN_TIMEOUT_MS 500U
#define MODE_ACTION_TIMEOUT_MS 80U
#define MODE_OUTPUT_TIMEOUT_MS (2U * MODE_CONTROL_PERIOD_MS)
#define MODE_TX_COPIES_PER_OUTPUT (MODE_CONTROL_PERIOD_MS / CANFD_TX_TASK_PERIOD_MS)
#define MODE_MIT_PAYLOAD_BYTES 24U
#define MODE_MIT_DLC 12U
#define MODE_MIT_STREAM_FLAG (1U << 2U)

_Static_assert(MODE_TX_COPIES_PER_OUTPUT >= 1U &&
               (MODE_CONTROL_PERIOD_MS % CANFD_TX_TASK_PERIOD_MS) == 0U,
               "CAN slots must divide the mode computation period");
#define MODE_CONTROL_CAN_ID_BASE 0x100U
#define MODE_MOTOR_DISABLE 0U
#define MODE_MOTOR_ENABLE 1U
#define MODE_MOTOR_ENABLE_MIT 1U
#define MODE_MOTOR_STATE_DISABLED 2U
#define MODE_MOTOR_STATE_FAULT 8U
#define OTA_MOTOR_FAST_MAX_AGE_MS 200U
#define MOTOR_IQ_LIMIT_REGISTER 0x0242U
#define MOTOR_IQ_COMMISSIONING_LIMIT_A 20.0F
#define OTA_MOTOR_SLOW_MAX_AGE_MS 2000U
#define MODE_MOTOR_STATE_IDLE 3U
#define MODE_MOTOR_STATE_MIT 7U
#define MODE_MOTOR_RESULT_OK 0U
#define MODE_STOP_DISABLE_OUTPUT 1U
#define MODE_MIN_GEAR_RATIO 1.0F
#define MODE_ZERO_MAX_JOINT_RPM 1.0F
#define MODE_ZERO_MAX_POSITION_MDEG (1000)
#define MODE_ZERO_TIMEOUT_MS (350U)
#define MODE_MOTOR_GEAR_RATIO_REGISTER 0x0205U
#define MODE_DEG_TO_RAD 0.017453292519943295F
#define MODE_MAX_NATIVE_GEAR_RATIO 1000.0F
#define MODE_MILLI_PER_UNIT 1000.0F
#define PANEL_BATTERY_MAX_AGE_MS 1000U
#define PANEL_BATTERY_SAMPLE_MAX_AGE_MS 1500U
#define PANEL_BATTERY_EMPTY_CV 1247U
#define PANEL_BATTERY_FULL_CV 1640U
#define PANEL_BATTERY_PERCENT_MAX 100U
#define PANEL_MV_PER_CV 10U
#define PANEL_STRONG_START_TIMEOUT_MS 3000U

typedef enum
{
    APP_MODE_IDLE = 0,
    APP_MODE_DRAINING,
    APP_MODE_WAIT_DISABLED,
    APP_MODE_WAIT_ENABLE,
    APP_MODE_RUNNING,
    APP_MODE_WAIT_SINE_RATIO
} app_mode_phase_t;

typedef struct
{
    float joint_per_rotor;
} mode_joint_t;

typedef struct
{
    bsp_canfd_frame_t frame;
    TickType_t received_tick;
} app_received_frame_t;

typedef struct
{
    mode_command_registers_t commands[MODE_CONTROL_SIDE_COUNT];
    uint32_t produced_ms;
} app_mode_output_t;

typedef enum
{
    APP_REQUEST_SEND = 0,
    APP_REQUEST_STOP_CYCLE,
    APP_REQUEST_OTA_CANCEL,
    APP_REQUEST_OTA_QUERY
} app_request_kind_t;

typedef struct
{
    app_request_kind_t kind;
    uint8_t node;
    bool cyclic;
    uint16_t period_ms;
    bsp_canfd_frame_t frame;
} app_request_t;

volatile canfd_app_status_t g_canfd_app_status;
static QueueHandle_t s_requests;
static QueueHandle_t volatile s_received;
static SemaphoreHandle_t s_protocol_mutex;
static volatile bool s_bus_off;
static volatile bool s_ota_tx_blocked;
static volatile bool s_ready;
static bool s_motor_update_reserved;
static bool s_priority_update;
static bool s_local_update_pending;
static uint32_t s_motor_iq_request;
static uint16_t s_motor_iq_sequence;
static bsp_canfd_frame_t s_pending_local_update;
static bool s_master_update_pending;
static bool s_priority_master_active;
static uint8_t s_priority_master_node;
static canfd_master_image_t s_priority_master_image;
static uint32_t s_priority_stop_ms;
static bool s_power_off_pending;
static bool s_motor_update_in_flight;
static uint32_t s_recovery_ms;
static mode_control_config_t s_mode_config;
static mode_control_input_t s_mode_sensors;
static bool s_gait_observe;
static bool s_gait_imu_valid;
static canfd_imu_telemetry_t s_gait_imu;
static gait_phase_result_t s_gait_last_result;
static uint32_t s_mode_generation;
static app_mode_phase_t s_mode_phase;
static uint32_t s_mode_phase_started;
static uint16_t s_mode_sequence[MODE_CONTROL_SIDE_COUNT];
static mode_joint_t s_mode_joint[MODE_CONTROL_SIDE_COUNT];
/* Use the configured hip directions before any panel zero calibration. */
static const mode_joint_t s_velocity_joints[MODE_CONTROL_SIDE_COUNT] = {
    {S2_LOCAL_LEFT_JOINT_DIRECTION / S2_LOCAL_LEFT_GEAR_RATIO},
    {S2_LOCAL_RIGHT_JOINT_DIRECTION / S2_LOCAL_RIGHT_GEAR_RATIO}
};
static float s_sine_motor_ratio[MODE_CONTROL_SIDE_COUNT];
static mode_sine_reference_t s_sine_reference;
static uint32_t s_joint_calibration_generation;
static canfd_joint_zero_status_t s_joint_zero_status;
static uint32_t s_joint_zero_started_ms;
static uint16_t s_joint_zero_sequence[MODE_CONTROL_SIDE_COUNT];
static uint32_t s_joint_zero_boot_generation[MODE_CONTROL_SIDE_COUNT];
static uint8_t s_joint_zero_submitted;
static uint8_t s_panel_start_gear;
static uint16_t s_panel_vin_cv;
static uint32_t s_panel_vin_ms;
static bool s_panel_vin_valid;
static uint32_t s_panel_battery_ms;
static uint8_t s_panel_soc_percent;
static bool s_panel_soc_valid;
static int16_t s_panel_battery_current_ma;
static bool s_panel_battery_current_valid;
static uint32_t s_panel_start_requested_ms;
static bool s_mode_stop;
static bool s_locked_standby;
static bool s_standing_can_check;
static app_mode_output_t s_mode_pending_output;
static mode_control_input_t s_mode_input_registers;
static mode_control_config_t s_mode_config_registers;
static uint32_t s_mode_input_generation;
static uint32_t s_mode_input_published_ms;
static bool s_mode_input_registers_valid;
static app_mode_output_t s_mode_active_output;
static bool s_mode_output_pending;
static bool s_velocity_assist_cutoff[MODE_CONTROL_SIDE_COUNT];
static uint8_t s_mode_tx_remaining;
static uint32_t s_mode_last_computed_ms;
static uint32_t s_mode_last_tx_ms;

static void abort_mode_locked(void);
static void abort_mode_for_reason(mb_mode_stop_reason_t reason);
static void service_locked_standby(uint32_t now);
static void stop_mode_locked(bool panel_standby);
static bool request_priority_update_locked(void);
static void service_pending_updates(uint32_t now);
static void release_priority_update_locked(void);
static void send_pending_stop(uint32_t now);
#if S2_LOCAL_MODE_ENABLED
static bool s_local_start_attempted;
static uint32_t s_local_started;
static uint32_t s_local_generation;
static void service_local_startup(uint32_t now);
#endif
static void service_panel_strong_start(uint32_t now);
static void service_joint_zero(uint32_t now);
static void check_joint_zero_boot_epoch(const bsp_canfd_frame_t *frame);
static void finish_joint_zero(bool success);
static float joint_position_deg(const canfd_master_node_status_t *status);
static void service_mode(uint32_t now);
static void service_mode_outputs(uint32_t now);
static bool sine_test_can_start(uint32_t now);

static const uint8_t s_mode_nodes[MODE_CONTROL_SIDE_COUNT] = {
    CANFD_TX_MOTOR_NODE_LEFT, CANFD_TX_MOTOR_NODE_RIGHT
};

static void clear_mode_outputs(uint32_t now)
{
    s_mode_input_registers_valid = false;
    s_mode_output_pending = false;
    s_mode_tx_remaining = 0U;
    memset(s_velocity_assist_cutoff, 0, sizeof(s_velocity_assist_cutoff));
    s_mode_last_computed_ms = now;
}

/* Requires the protocol mutex. Old inference results cannot publish after a transition. */
static void set_gait_observation_locked(bool enabled, uint32_t now)
{
    if (s_gait_observe == enabled)
    {
        return;
    }
    const gait_phase_result_t state = {
        .time_ms = now, .state = enabled ? GAIT_PHASE_WAITING : GAIT_PHASE_OFF
    };
    s_gait_observe = enabled;
    s_gait_last_result = (gait_phase_result_t){0};
    ++s_mode_generation;
    MB_PublishGait(s_mode_generation, &state);
}

static void set_mode_phase(app_mode_phase_t phase, uint32_t now)
{
    s_mode_phase = phase;
    s_mode_phase_started = now;
    if (s_mode_config.mode == MODE_MANUAL_MIT)
    {
        const uint32_t limit = (phase == APP_MODE_RUNNING) ?
                               (uint32_t)(s_mode_config.maximum_torque_nm * MODE_MILLI_PER_UNIT) : 0U;
        MB_SetManualMitLimit(limit);
    }
    if (phase == APP_MODE_RUNNING)
    {
        clear_mode_outputs(now);
        s_mode_last_tx_ms = now - CANFD_TX_TASK_PERIOD_MS;
    }
}

/* Requires the protocol mutex. A new generation invalidates in-flight calculation. */
static void disarm_mode(void)
{
    s_panel_start_gear = 0U;
    if (s_joint_zero_status == CANFD_JOINT_ZERO_PENDING)
    {
        finish_joint_zero(false);
    }
    if (s_mode_phase != APP_MODE_IDLE)
    {
        s_mode_generation++;
        s_sine_reference.valid = false;
        clear_mode_outputs(0U);
        set_mode_phase(APP_MODE_IDLE, 0U);
        MB_SetStatus(2U, (uint32_t)MODE_EMPTY);
        if (s_mode_config.mode == MODE_GAIT_ASSIST)
        {
            const gait_phase_result_t off = {0};
            MB_PublishGait(s_mode_generation, &off);
        }
    }
}

/* Convert the FreeRTOS tick count to elapsed milliseconds / 将 FreeRTOS Tick 计数换算为毫秒 */
static uint32_t ticks_to_ms(TickType_t ticks)
{
    return (uint32_t)((uint64_t)ticks * 1000U / configTICK_RATE_HZ);
}

static uint32_t now_ms(void)
{
    return ticks_to_ms(xTaskGetTickCount());
}

/* 中断只计数、置位；解析、Flash 操作、总线恢复全部在任务里完成。 */
/* Record lightweight CAN events from interrupt context / 在中断上下文记录轻量级 CAN 事件 */
static void canfd_event(uint8_t instance, bsp_canfd_event_t event, void *user)
{
    (void)instance;
    (void)user;
    if (event == BSP_CANFD_EVENT_TX_COMPLETE)
    {
        g_canfd_app_status.tx_complete_count++;
        if (s_ota_tx_blocked)
        {
            CANFD_TxTaskNotifyFromISR();
        }
    }
    else if (event == BSP_CANFD_EVENT_BUS_OFF)
    {
        s_bus_off = true;
    }
    else if (event == BSP_CANFD_EVENT_ERROR)
    {
        g_canfd_app_status.irq_error_count++;
    }
}

/* Send a CAN frame through the appropriate BSP path and update counters / 通过对应 BSP 接口发送 CAN 帧并更新计数 */
static bool send_frame(const bsp_canfd_frame_t *frame, void *user)
{
    int32_t result; /* BSP submission result / BSP 提交结果 */
    (void)user;
    if ((frame->id >= 0x080U) && (frame->id <= 0x0BFU) &&
        (frame->data[0] == CANFD_CMD_EMERGENCY))
    {
        result = bsp_canfd_send_emergency(BSP_CANFD_INSTANCE_ID, frame);
    }
    else
    {
        result = bsp_canfd_send_async(BSP_CANFD_INSTANCE_ID, frame);
    }
    g_canfd_app_status.last_tx_result = result;
    if (result == BSP_CANFD_OK)
    {
        g_canfd_app_status.tx_count++;
        if ((frame->data_len == 24U) && (frame->data[0] == CANFD_CMD_MIT))
        {
            if (frame->id == (0x100U + s_mode_nodes[0]))
            {
                MB_RecordMit(MB_MIT_LEFT_BASE, frame, now_ms());
            }
            else if (frame->id == (0x100U + s_mode_nodes[1]))
            {
                MB_RecordMit(MB_MIT_RIGHT_BASE, frame, now_ms());
            }
        }
        return true;
    }
    g_canfd_app_status.tx_fail_count++;
    return false;
}

/* Allow local firmware update only when remote activity is quiescent / 仅在远端活动均停止时允许本地固件升级 */
static bool local_update_allowed(bool allow_standby_disable)
{
    uint8_t node; /* Node currently being checked / 当前检查的节点号 */
    canfd_master_node_status_t status; /* Snapshot of the node's activity / 节点活动状态快照 */
    if ((s_mode_phase != APP_MODE_IDLE) || CANFD_MasterOTABusy())
    {
        return false;
    }
    for (node = 1U; node <= CANFD_MASTER_NODE_MAX; node++)
    {
        (void)CANFD_MasterGetNode(node, &status);
        if (status.cyclic_enabled ||
            ((status.transaction == CANFD_MASTER_WAITING) &&
             (!allow_standby_disable || !MB_ControlOwnsTransaction(node, status.last_command_sequence))))
        {
            return false;
        }
    }
    return true;
}

/* Queue a received frame from ISR context and request a task switch if needed / 在中断中排队接收帧，并在需要时请求任务切换 */
static bool receive_frame_from_isr(const bsp_canfd_frame_t *frame, void *user)
{
    BaseType_t higher_priority_task_woken = pdFALSE; /* ISR queue operation wake flag / ISR 队列操作的任务唤醒标志 */

    const app_received_frame_t received = {*frame, xTaskGetTickCountFromISR()};
    (void)user;
    if (xQueueSendFromISR(s_received, &received, &higher_priority_task_woken) != pdPASS)
    {
        g_canfd_app_status.rx_queue_overflows++;
        return false;
    }
    portYIELD_FROM_ISR(higher_priority_task_woken);
    return true;
}

/* Delete any queues and mutex allocated during a failed initialization / 初始化失败时删除已创建的队列和互斥锁 */
static void release_init_resources(void)
{
    if (s_received != NULL)
    {
        vQueueDelete(s_received);
        s_received = NULL;
    }
    if (s_requests != NULL)
    {
        vQueueDelete(s_requests);
        s_requests = NULL;
    }
    if (s_protocol_mutex != NULL)
    {
        vSemaphoreDelete(s_protocol_mutex);
        s_protocol_mutex = NULL;
    }
}

/* Allocate application resources and initialize flash, protocol, and CAN / 分配应用资源并初始化 Flash、协议及 CAN */
int32_t CANFD_AppInit(void)
{
    const bsp_canfd_config_t config = {BSP_CANFD_NOMINAL_BIT_RATE, BSP_CANFD_DATA_BIT_RATE,
                                       BSP_CANFD_MODE_NORMAL, canfd_event, NULL,
                                       receive_frame_from_isr}; /* CAN operating mode and callbacks / CAN 工作模式及回调函数 */
    memset((void *)&g_canfd_app_status, 0, sizeof(g_canfd_app_status));
    g_canfd_app_status.core_clock_hz = SystemCoreClock;
    g_canfd_app_status.can_clock_hz = BSP_CANFD_CLOCK_FREQ;
    g_canfd_app_status.init_result = -(int32_t)BSP_CANFD_ERR_IO;
    s_ready = false;
    s_motor_update_reserved = false;
    s_priority_update = false;
    s_local_update_pending = false;
    s_motor_iq_request = 0U;
    s_master_update_pending = false;
    s_priority_master_active = false;
    s_priority_stop_ms = 0U;
    s_motor_update_in_flight = false;
    s_power_off_pending = false;
    s_bus_off = false;
    s_ota_tx_blocked = false;
    s_mode_stop = false;
    s_locked_standby = false;
    s_standing_can_check = false;
    s_gait_observe = false;
    s_gait_imu_valid = false;
    s_mode_phase = APP_MODE_IDLE;
    s_joint_zero_status = CANFD_JOINT_ZERO_IDLE;
    s_joint_zero_submitted = 0U;
    s_panel_vin_valid = false;
    s_panel_soc_valid = false;
    s_panel_battery_current_valid = false;
    s_panel_start_gear = 0U;
    s_sine_reference.valid = false;
    clear_mode_outputs(0U);
    s_mode_last_tx_ms = 0U;
#if S2_LOCAL_MODE_ENABLED
    s_local_start_attempted = false;
    s_local_generation = 0U;
#endif
    s_mode_generation++;
    memset(&s_mode_config, 0, sizeof(s_mode_config));
    memset(&s_mode_sensors, 0, sizeof(s_mode_sensors));
    memset(s_mode_joint, 0, sizeof(s_mode_joint));
    ++s_joint_calibration_generation;
    /* Allocate the queue before bsp_canfd_init enables reception interrupts. */
    s_received = xQueueCreate(BSP_CANFD_RX_QUEUE_LENGTH, sizeof(app_received_frame_t));
    if (s_received == NULL)
    {
        return -(int32_t)BSP_CANFD_ERR_IO;
    }
    s_requests = xQueueCreate(APP_REQUEST_QUEUE_LENGTH, sizeof(app_request_t));
    if (s_requests == NULL)
    {
        release_init_resources();
        return -(int32_t)BSP_CANFD_ERR_IO;
    }
    s_protocol_mutex = xSemaphoreCreateMutex();
    if (s_protocol_mutex == NULL)
    {
        release_init_resources();
        return -(int32_t)BSP_CANFD_ERR_IO;
    }
    if (!CANFD_MasterInit(send_frame, NULL) || (bsp_flash_init() != BSP_FLASH_OK))
    {
        release_init_resources();
        return -(int32_t)BSP_CANFD_ERR_IO;
    }
    MB_Init();
    MB_ControlInit();
    CANFD_LocalUpdateInit(send_frame, NULL);
    g_canfd_app_status.init_result = bsp_canfd_init(BSP_CANFD_INSTANCE_ID, &config);
    if (g_canfd_app_status.init_result != BSP_CANFD_OK)
    {
        release_init_resources();
        return g_canfd_app_status.init_result;
    }
    s_ready = true;
    return BSP_CANFD_OK;
}

/* Dispatch one queued application request to the protocol service / 将一条排队的应用请求分派给协议服务 */
static void process_request(const app_request_t *request, uint32_t now)
{
    bool accepted = false; /* Whether the selected protocol operation accepted the request / 对应协议操作是否接受请求 */
    bool emergency = (request->kind == APP_REQUEST_SEND) &&
                     (request->frame.id >= 0x080U) && (request->frame.id <= 0x0BFU) &&
                     (request->frame.data[0] == CANFD_CMD_EMERGENCY);
    bool stop_request = emergency || (request->kind == APP_REQUEST_STOP_CYCLE);
    if (stop_request && (s_mode_phase != APP_MODE_IDLE))
    {
        abort_mode_locked();
        return;
    }
    const bool priority_master_request = (s_master_update_pending || s_priority_master_active) &&
                                         ((request->kind == APP_REQUEST_OTA_CANCEL) ||
                                          (request->kind == APP_REQUEST_OTA_QUERY));
    if (!priority_master_request &&
        (CANFD_LocalUpdateBusy() || ((!MB_LocalEnabled() || MB_FallbackPending() || s_motor_update_reserved ||
                                    (MB_ControlOwnsMotors() || (s_mode_phase != APP_MODE_IDLE))) && !stop_request)))
    {
        g_canfd_app_status.requests_rejected++;
        return;
    }
    switch (request->kind)
    {
    case APP_REQUEST_SEND:
        accepted = CANFD_MasterSubmit(&request->frame, request->cyclic, request->period_ms, now);
        if (accepted && emergency)
        {
            disarm_mode();
            MB_RequestStop();
            MB_ControlSuspend();
        }
        break;
    case APP_REQUEST_STOP_CYCLE:
        disarm_mode();
        if (MB_ControlOwnsMotors())
        {
            MB_ControlSuspend();
        }
        CANFD_MasterStopCycle(request->node);
        accepted = true;
        break;
    case APP_REQUEST_OTA_CANCEL:
        if (s_master_update_pending)
        {
            s_master_update_pending = false;
            release_priority_update_locked();
            accepted = true;
        }
        else
        {
            accepted = CANFD_MasterOTACancel(now);
        }
        break;
    case APP_REQUEST_OTA_QUERY:
        accepted = CANFD_MasterOTAQuery(now);
        break;
    default:
        break;
    }
    if (!accepted)
    {
        g_canfd_app_status.requests_rejected++;
    }
}

/* Acquire the protocol mutex only after application initialization / 仅在应用初始化完成后获取协议互斥锁 */
static bool lock_protocol(void)
{
    if (!s_ready)
    {
        return false;
    }
    return xSemaphoreTake(s_protocol_mutex, portMAX_DELAY) == pdTRUE;
}

/* A takeover must not overlap a motor transaction or firmware update. */
static bool brain_takeover_allowed(void)
{
    uint8_t node;
    canfd_master_node_status_t status;
    if (s_power_off_pending || s_motor_update_reserved || CANFD_LocalUpdateBusy() || CANFD_MasterOTABusy())
    {
        return false;
    }
    for (node = 1U; node <= CANFD_MASTER_NODE_MAX; node++)
    {
        if (CANFD_MasterGetNode(node, &status) && (status.transaction == CANFD_MASTER_WAITING) &&
            !MB_ControlOwnsTransaction(node, status.last_command_sequence))
        {
            return false;
        }
    }
    return true;
}

static void enforce_register_owner(void)
{
    if (MB_Owner() == MB_OWNER_LOCAL)
    {
        return;
    }
    if ((MB_Owner() == MB_OWNER_LOCKED) && (s_mode_phase != APP_MODE_IDLE))
    {
        abort_mode_locked();
    }
    disarm_mode();
    CANFD_MasterStopCycle(0U);
    if (!s_locked_standby && !s_priority_update)
    {
        MB_ControlSuspend();
    }
}

/* Serialize and dispatch a received frame to local-update or motor protocol handling / 串行化处理接收帧并分派至本地升级或电机协议 */
static void parse_received_frame(const app_received_frame_t *received)
{
    const bsp_canfd_frame_t *frame = &received->frame;
    if (!lock_protocol())
    {
        return;
    }
    g_canfd_app_status.rx_count++;
    if ((frame->id == MB_REQUEST_ID) || (frame->id == MB_HEARTBEAT_ID))
    {
        bsp_canfd_frame_t reply;
        if (MB_Receive(frame, &reply, now_ms(), !brain_takeover_allowed()))
        {
            enforce_register_owner();
            (void)send_frame(&reply, NULL);
        }
    }
    else if (frame->id == CANFD_LOCAL_UPDATE_REQUEST_ID)
    {
        if (!s_local_update_pending && CANFD_LocalUpdateCanPrepare(frame) && request_priority_update_locked())
        {
            s_pending_local_update = *frame;
            s_local_update_pending = true;
        }
        else if (!s_local_update_pending)
        {
            CANFD_LocalUpdateReceive(frame, !s_motor_update_reserved && local_update_allowed(false) &&
                                     (MB_Owner() == MB_OWNER_LOCAL));
        }
    }
    else
    {
        const bool fast = (frame->id > 0x200U) && (frame->id <= 0x23FU) &&
                          ((frame->data[0] == CANFD_CMD_FAST_STATUS) ||
                           (frame->data[0] == CANFD_CMD_FAST_JOINT_STATUS));
        const uint32_t frame_ms = fast ? ticks_to_ms(received->received_tick) : now_ms();
        CANFD_MasterReceive(frame, frame_ms);
        check_joint_zero_boot_epoch(frame);
    }
    (void)xSemaphoreGive(s_protocol_mutex);
    if ((frame->id > CANFD_OTA_REPLY_BASE) && (frame->id <= CANFD_OTA_REPLY_BASE + CANFD_MASTER_NODE_MAX) &&
        (frame->data_len == 16U) && (frame->data[0] == CANFD_CMD_OTA_ACK))
    {
        CANFD_TxTaskNotify();
    }
}

/* Block for a received frame and parse it in task context / 阻塞等待接收帧，并在任务上下文解析 */
void CANFD_AppWaitReceive(void)
{
    app_received_frame_t frame; /* Received CAN frame copied from the ISR queue / 从中断队列取出的 CAN 接收帧 */

    if (!s_ready)
    {
        return;
    }
    /* Do not hold the protocol mutex while blocked waiting for an ISR frame. */
    if (xQueueReceive(s_received, &frame, portMAX_DELAY) == pdPASS)
    {
        g_canfd_app_status.last_rx_result = BSP_CANFD_OK;
        parse_received_frame(&frame);
    }
}

/* Drain queued frames without blocking, for compatibility with polling callers / 非阻塞地处理队列中的接收帧，供轮询调用者兼容使用 */
void CANFD_AppProcessRx(void)
{
    app_received_frame_t frame; /* Current frame removed from the receive queue / 当前从接收队列取出的帧 */
    uint32_t index; /* Bounded receive-queue drain counter / 有界接收队列处理计数 */

    if (!s_ready)
    {
        return;
    }
    /* Nonblocking compatibility API; the RX task uses WaitReceive instead. */
    for (index = 0U; index < BSP_CANFD_RX_QUEUE_LENGTH; index++)
    {
        if (xQueueReceive(s_received, &frame, 0U) != pdPASS)
        {
            break;
        }
        g_canfd_app_status.last_rx_result = BSP_CANFD_OK;
        parse_received_frame(&frame);
    }
}

static bool motor_update_standby_allowed(void)
{
    if (!s_motor_update_in_flight)
    {
        return true;
    }
    if (CANFD_MasterOTABusy())
    {
        return false;
    }
    s_motor_update_in_flight = false;
    if (MB_LocalEnabled())
    {
        MB_ControlResumeStandby();
    }
    return true;
}

static bool motor_iq_standby(uint32_t now)
{
    if ((s_mode_phase != APP_MODE_IDLE) || (MB_Owner() != MB_OWNER_LOCAL) ||
        s_bus_off || MB_StopRequired() || MB_FallbackPending() ||
        (s_joint_zero_status == CANFD_JOINT_ZERO_PENDING) || (s_panel_start_gear != 0U) ||
        !brain_takeover_allowed())
    {
        return false;
    }
    for (uint8_t side = 0U; side < MODE_CONTROL_SIDE_COUNT; ++side)
    {
        canfd_master_node_status_t status;
        if (!CANFD_MasterGetNode(s_mode_nodes[side], &status) || !status.fast_valid ||
            ((now - status.fast_received_ms) > OTA_MOTOR_FAST_MAX_AGE_MS) ||
            (status.fast_motor_state != MODE_MOTOR_STATE_DISABLED) ||
            (status.faults != 0U) || status.cyclic_enabled)
        {
            return false;
        }
    }
    return true;
}

static mb_swd_motor_iq_result_t motor_iq_service(const mb_swd_motor_iq_request_t *request,
                                               uint32_t now, uint32_t *readback)
{
    const uint8_t node = s_mode_nodes[request->side];
    const uint8_t command = request->write ? CANFD_CMD_PARAMETER_WRITE : CANFD_CMD_PARAMETER_READ;
    canfd_master_node_status_t status;
    bsp_canfd_frame_t frame;
    if (!CANFD_MasterGetNode(node, &status))
    {
        return MB_SWD_MOTOR_IQ_CAN_ERROR;
    }
    if (s_motor_iq_request == request->id)
    {
        if ((status.last_command != command) || (status.last_command_sequence != s_motor_iq_sequence))
        {
            return MB_SWD_MOTOR_IQ_CAN_ERROR;
        }
        if (status.transaction == CANFD_MASTER_WAITING)
        {
            return MB_SWD_MOTOR_IQ_PENDING;
        }
        if ((status.transaction != CANFD_MASTER_ACKED) || !status.parameter_valid ||
            (status.parameter_id != MOTOR_IQ_LIMIT_REGISTER) ||
            (status.parameter_length != sizeof(*readback)))
        {
            return MB_SWD_MOTOR_IQ_CAN_ERROR;
        }
        (void)memcpy(readback, status.parameter_value, sizeof(*readback));
        return MB_SWD_MOTOR_IQ_OK;
    }
    if (!motor_iq_standby(now) || (status.transaction == CANFD_MASTER_WAITING))
    {
        return MB_SWD_MOTOR_IQ_BUSY;
    }
    if (request->write)
    {
        uint32_t limit_bits;
        const float limit = MOTOR_IQ_COMMISSIONING_LIMIT_A;
        (void)memcpy(&limit_bits, &limit, sizeof(limit_bits));
        if (request->value != limit_bits)
        {
            return MB_SWD_MOTOR_IQ_REJECTED;
        }
    }
    const bool built = request->write
        ? CANFD_MasterBuildMotorFloatWrite(node, MOTOR_IQ_LIMIT_REGISTER, MOTOR_IQ_COMMISSIONING_LIMIT_A, &frame)
        : CANFD_MasterBuildMotorFloatRead(node, MOTOR_IQ_LIMIT_REGISTER, &frame);
    if (!built || !CANFD_MasterSubmit(&frame, false, 0U, now) || !CANFD_MasterGetNode(node, &status))
    {
        return MB_SWD_MOTOR_IQ_CAN_ERROR;
    }
    s_motor_iq_request = request->id;
    s_motor_iq_sequence = status.last_command_sequence;
    return MB_SWD_MOTOR_IQ_PENDING;
}

void CANFD_AppProcessOTATx(void)
{
    if (!lock_protocol())
    {
        return;
    }
    if (!s_bus_off)
    {
        send_pending_stop(now_ms());
        if (!MB_StopRequired())
        {
            /* Arm the completion wake before submission in case the mailbox is full. */
            s_ota_tx_blocked = true;
            s_ota_tx_blocked = CANFD_MasterOTAProcessReady(now_ms());
        }
    }
    (void)xSemaphoreGive(s_protocol_mutex);
}

/* Process queued requests, recover bus-off, and advance protocol transmissions / 处理请求队列、恢复 Bus-Off 并推进协议发送 */
void CANFD_AppProcessTx(void)
{
    app_request_t request; /* Next queued application request / 下一条待处理的应用请求 */
    uint32_t index; /* Bounded request-queue drain counter / 有界请求队列处理计数 */
    uint32_t now; /* Current time snapshot in milliseconds / 当前毫秒时间快照 */

    if (!lock_protocol())
    {
        return;
    }
    now = now_ms();
    for (index = 0U; index < APP_REQUEST_QUEUE_LENGTH; index++)
    {
        if (xQueueReceive(s_requests, &request, 0U) != pdTRUE)
        {
            break;
        }
        process_request(&request, now);
    }
    if (s_bus_off && s_motor_update_reserved)
    {
        s_ota_tx_blocked = false;
        CANFD_MasterOTAOnBusOff();
    }
    if (s_bus_off && (s_mode_phase != APP_MODE_IDLE))
    {
        abort_mode_for_reason(MB_MODE_STOP_BUS_OFF);
    }
    if (s_bus_off && ((uint32_t)(now - s_recovery_ms) >= APP_RECOVERY_PERIOD_MS))
    {
        s_bus_off = false;
        s_recovery_ms = now;
        if (bsp_canfd_recover_bus_off(BSP_CANFD_INSTANCE_ID) == BSP_CANFD_OK)
        {
            g_canfd_app_status.bus_off_recoveries++;
            CANFD_LocalUpdateRetryReply();
        }
        else
        {
            s_bus_off = true;
        }
    }
    if (s_mode_sensors.imu_valid &&
        ((uint32_t)(now - s_mode_sensors.imu_ms) > MODE_CONTROL_IMU_MAX_AGE_MS))
    {
        s_mode_sensors.imu_valid = false;
        MB_SetStatus(MB_REG_POSTURE_VALID, 0U);
    }
    MB_Tick(now, bsp_canfd_is_tx_idle(BSP_CANFD_INSTANCE_ID));
    if (MB_SwdConfigPending())
    {
        const bool written = MB_ServiceSwdConfig(!brain_takeover_allowed(), now, motor_iq_service);
        if (written)
        {
            enforce_register_owner();
        }
    }
    if (s_locked_standby && (MB_Owner() != MB_OWNER_LOCKED))
    {
        s_locked_standby = false;
        MB_ControlSuspend();
        if (MB_LocalEnabled())
        {
            MB_ControlResumeStandby();
        }
    }
    if (s_gait_observe && ((MB_Owner() == MB_OWNER_BRAIN) || (MB_Owner() == MB_OWNER_PENDING) ||
                          CANFD_LocalUpdateBusy()))
    {
        set_gait_observation_locked(false, now);
    }
    if (MB_FallbackPending() || !MB_LocalEnabled() || CANFD_LocalUpdateBusy())
    {
        disarm_mode();
    }
#if S2_LOCAL_MODE_ENABLED
    service_local_startup(now);
#endif
    service_joint_zero(now);
    service_panel_strong_start(now);
    if (s_mode_phase == APP_MODE_IDLE)
    {
        if (s_locked_standby || s_priority_update)
        {
            service_locked_standby(now);
        }
        else if ((s_joint_zero_status != CANFD_JOINT_ZERO_PENDING) && motor_update_standby_allowed())
        {
            MB_ServiceControl(now);
            if (!s_bus_off && !CANFD_LocalUpdateBusy() && (MB_Owner() == MB_OWNER_LOCAL))
            {
                (void)CANFD_MasterRequestFirmwareVersion(CANFD_TX_MOTOR_NODE_LEFT, now);
                (void)CANFD_MasterRequestFirmwareVersion(CANFD_TX_MOTOR_NODE_RIGHT, now);
            }
        }
    }
    else
    {
        service_mode(now);
    }
    send_pending_stop(now);
    service_pending_updates(now);
    {
        canfd_master_node_status_t left = {0};
        canfd_master_node_status_t right = {0};
        uint32_t connected = 0U;
        if (CANFD_MasterGetNode(CANFD_TX_MOTOR_NODE_LEFT, &left) && left.fast_valid &&
            ((uint32_t)(now - left.fast_received_ms) < 500U))
        {
            connected |= (1U << 0U);
        }
        if (CANFD_MasterGetNode(CANFD_TX_MOTOR_NODE_RIGHT, &right) && right.fast_valid &&
            ((uint32_t)(now - right.fast_received_ms) < 500U))
        {
            connected |= (1U << 1U);
        }
        MB_SetStatus(5U, connected);
        MB_SetStatus(22U, left.faults);
        MB_SetStatus(23U, right.faults);
        MB_RecordMotorFeedback(MB_FEEDBACK_LEFT_BASE, &left,
                               S2_LOCAL_LEFT_JOINT_DIRECTION * joint_position_deg(&left), now);
        MB_RecordMotorFeedback(MB_FEEDBACK_RIGHT_BASE, &right,
                               S2_LOCAL_RIGHT_JOINT_DIRECTION * joint_position_deg(&right), now);
    }
    if (!s_bus_off)
    {
        CANFD_MasterProcess(now_ms());
    }
    g_canfd_app_status.can_error_state = bsp_canfd_get_error_state(BSP_CANFD_INSTANCE_ID);
    CANFD_LocalUpdateProcess(bsp_canfd_is_tx_idle(BSP_CANFD_INSTANCE_ID));
    MB_SetStatus(8U, g_canfd_app_status.rx_count);
    MB_SetStatus(9U, g_canfd_app_status.tx_count);
    MB_SetStatus(10U, g_canfd_app_status.can_error_state);
    MB_SetStatus(MB_REG_CAN_INIT_RESULT, (uint32_t)g_canfd_app_status.init_result);
    MB_SetStatus(MB_REG_CAN_LAST_RX_RESULT, (uint32_t)g_canfd_app_status.last_rx_result);
    MB_SetStatus(MB_REG_CAN_LAST_TX_RESULT, (uint32_t)g_canfd_app_status.last_tx_result);
    MB_SetStatus(MB_REG_CAN_TX_COMPLETE, g_canfd_app_status.tx_complete_count);
    MB_SetStatus(MB_REG_CAN_TX_FAILED, g_canfd_app_status.tx_fail_count);
    MB_SetStatus(MB_REG_CAN_RX_OVERFLOW, g_canfd_app_status.rx_queue_overflows);
    MB_SetStatus(MB_REG_CAN_IRQ_ERRORS, g_canfd_app_status.irq_error_count);
    MB_SetStatus(MB_REG_CAN_BUS_OFF, s_bus_off ? 1U : 0U);
    MB_SetStatus(MB_REG_CAN_BUS_OFF_RECOVERIES, g_canfd_app_status.bus_off_recoveries);
    MB_SetStatus(MB_REG_CAN_REQUESTS_REJECTED, g_canfd_app_status.requests_rejected);
    MB_SetStatus(MB_REG_CORE_CLOCK_HZ, g_canfd_app_status.core_clock_hz);
    MB_SetStatus(MB_REG_CAN_CLOCK_HZ, g_canfd_app_status.can_clock_hz);
    MB_SetStatus(MB_REG_MODE_GENERATION, s_mode_generation);
    MB_SetStatus(MB_REG_MODE_CONFIG_LIMIT_MNM, (uint32_t)(s_mode_config.maximum_torque_nm * MODE_MILLI_PER_UNIT));
    MB_SetStatus(MB_REG_CONTROL_PHASE, (uint32_t)s_mode_phase);
    const uint32_t published_ms = now_ms();
    const bool battery_fresh = (published_ms - s_panel_battery_ms) <= PANEL_BATTERY_SAMPLE_MAX_AGE_MS;
    MB_SetBmsTelemetry(battery_fresh && s_panel_soc_valid, s_panel_soc_percent,
                       battery_fresh && s_panel_battery_current_valid, s_panel_battery_current_ma);
    MB_PublishCapture(published_ms);
    MB_PublishMonitor(published_ms);
    (void)xSemaphoreGive(s_protocol_mutex);
}

/* Run both nonblocking receive and transmit processing paths / 依次运行非阻塞接收与发送处理路径 */
void CANFD_AppProcess(void)
{
    CANFD_AppProcessRx();
    CANFD_AppProcessTx();
}

/* Enqueue a copied request when application services are ready / 应用服务就绪时将请求副本加入队列 */
static bool enqueue(const app_request_t *request)
{
    return s_ready && (xQueueSend(s_requests, request, 0U) == pdTRUE);
}
/* Validate scheduling arguments and queue a frame for transmission / 校验调度参数并将待发送帧加入队列 */
bool CANFD_AppSubmit(const bsp_canfd_frame_t *frame, bool cyclic, uint16_t period_ms)
{
    app_request_t request = {0}; /* Owned copy of the requested frame and scheduling options / 保存帧副本及调度参数的请求对象 */
    if ((frame == NULL) || (cyclic && ((period_ms < CANFD_MASTER_CONTROL_PERIOD_MS) ||
                                       ((period_ms % CANFD_MASTER_CONTROL_PERIOD_MS) != 0U))))
    {
        return false;
    }
    request.kind = APP_REQUEST_SEND;
    request.frame = *frame;
    request.cyclic = cyclic;
    request.period_ms = period_ms;
    return enqueue(&request);
}
/* Queue a request to stop cyclic transmission for a node / 将停止指定节点周期发送的请求加入队列 */
bool CANFD_AppStopCycle(uint8_t node)
{
    app_request_t request = {0}; /* Stop-cycle request / 停止周期发送请求 */
    if (node > CANFD_MASTER_NODE_MAX)
    {
        return false;
    }
    request.kind = APP_REQUEST_STOP_CYCLE;
    request.node = node;
    return enqueue(&request);
}
/* Queue an OTA start request with a copied image descriptor / 将携带镜像描述符副本的 OTA 启动请求加入队列 */
bool CANFD_AppOTAStart(uint8_t node, const canfd_master_image_t *image)
{
    if ((image == NULL) || (node == 0U) || (node > CANFD_MASTER_NODE_MAX) ||
        (image->read == NULL) || (image->session == 0U) || (image->size < 8U) ||
        (image->size > OTA_SLOT_SIZE) || (image->version > 0x00FFFFFFUL) || !lock_protocol())
    {
        return false;
    }

    const bool accepted = request_priority_update_locked();
    if (accepted)
    {
        s_priority_master_image = *image;
        s_priority_master_node = node;
        s_master_update_pending = true;
    }
    (void)xSemaphoreGive(s_protocol_mutex);
    if (accepted)
    {
        CANFD_TxTaskNotify();
    }
    return accepted;
}
/* Queue cancellation of the active OTA transfer / 将取消当前 OTA 传输的请求加入队列 */
bool CANFD_AppOTACancel(void)
{
    app_request_t request = {0}; /* OTA cancellation request / OTA 取消请求 */
    request.kind = APP_REQUEST_OTA_CANCEL;
    return enqueue(&request);
}
/* Queue a query for the active OTA transfer / 将查询当前 OTA 传输状态的请求加入队列 */
bool CANFD_AppOTAQuery(void)
{
    app_request_t request = {0}; /* OTA status-query request / OTA 状态查询请求 */
    request.kind = APP_REQUEST_OTA_QUERY;
    return enqueue(&request);
}
/* Retrieve a synchronized protocol status snapshot for one motor node / 获取指定电机节点的同步协议状态快照 */
bool CANFD_AppGetNode(uint8_t node, canfd_master_node_status_t *status)
{
    bool result; /* Whether the protocol layer returned a valid node status / 协议层是否成功返回有效节点状态 */

    if (!lock_protocol())
    {
        return false;
    }
    result = CANFD_MasterGetNode(node, status);
    (void)xSemaphoreGive(s_protocol_mutex);
    return result;
}

/* Retrieve a synchronized OTA status snapshot / 获取同步的 OTA 状态快照 */
void CANFD_AppOTAGetStatus(canfd_master_ota_status_t *status)
{
    if (!lock_protocol())
    {
        return;
    }
    CANFD_MasterOTAGetStatus(status);
    (void)xSemaphoreGive(s_protocol_mutex);
}

bool CANFD_AppReserveMotorUpdate(void)
{
    if (!lock_protocol())
    {
        return false;
    }
    /* Standby disable probes may finish while the slot is held. OTA start still
     * requires each target's acknowledgement and fresh disabled feedback. */
    const bool accepted = !s_motor_update_reserved && !s_bus_off && !s_power_off_pending &&
                          (s_panel_start_gear == 0U) && (s_joint_zero_status != CANFD_JOINT_ZERO_PENDING) &&
                          MB_LocalEnabled() && !MB_StopRequired() && !MB_FallbackPending() &&
                          !CANFD_LocalUpdateBusy() && local_update_allowed(true);
    if (accepted)
    {
        s_motor_update_reserved = true;
        set_gait_observation_locked(false, now_ms());
    }
    (void)xSemaphoreGive(s_protocol_mutex);
    return accepted;
}

static const uint8_t s_update_nodes[] = {CANFD_TX_MOTOR_NODE_LEFT, CANFD_TX_MOTOR_NODE_RIGHT};
#define MOTOR_UPDATE_SIDE_COUNT (sizeof(s_update_nodes) / sizeof(s_update_nodes[0]))

static bool request_priority_update_locked(void)
{
    if (s_motor_update_reserved || s_power_off_pending || CANFD_LocalUpdateBusy() || CANFD_MasterOTABusy())
    {
        return false;
    }

    s_motor_update_reserved = true;
    s_priority_update = true;
    s_priority_stop_ms = now_ms();
    set_gait_observation_locked(false, s_priority_stop_ms);
    MB_ControlSuspend();
    stop_mode_locked(false);
    return true;
}

bool CANFD_AppReservePriorityUpdate(void)
{
    if (!lock_protocol())
    {
        return false;
    }
    const bool accepted = request_priority_update_locked();
    (void)xSemaphoreGive(s_protocol_mutex);
    if (accepted)
    {
        CANFD_TxTaskNotify();
    }
    return accepted;
}

static bool priority_update_ready_locked(uint32_t now)
{
    if (!s_priority_update || !s_motor_update_reserved || s_bus_off || MB_StopRequired() ||
        (MB_Owner() != MB_OWNER_LOCKED))
    {
        return false;
    }

    const uint32_t elapsed = now - s_priority_stop_ms;
    for (uint8_t side = 0U; side < MOTOR_UPDATE_SIDE_COUNT; ++side)
    {
        canfd_master_node_status_t status;
        if (!CANFD_MasterGetNode(s_update_nodes[side], &status) || !status.fast_valid)
        {
            return false;
        }
        const uint32_t age = now - status.fast_received_ms;
        if ((age >= elapsed) || (age > MODE_CONTROL_MAX_AGE_MS) ||
            ((status.fast_motor_state != MODE_MOTOR_STATE_DISABLED) &&
             (status.fast_motor_state != MODE_MOTOR_STATE_FAULT)))
        {
            return false;
        }
    }
    return true;
}

static void release_priority_update_locked(void)
{
    s_locked_standby = s_locked_standby || s_priority_update;
    s_priority_update = false;
    s_motor_update_reserved = false;
}

static void service_pending_updates(uint32_t now)
{
    enum { CAN_UPDATE_STOP_TIMEOUT_MS = 1500U };
    if (s_priority_master_active && !CANFD_MasterOTABusy())
    {
        s_priority_master_active = false;
        release_priority_update_locked();
    }
    if (!s_local_update_pending && !s_master_update_pending)
    {
        return;
    }

    const bool ready = priority_update_ready_locked(now);
    const bool expired = (now - s_priority_stop_ms) >= CAN_UPDATE_STOP_TIMEOUT_MS;
    if (s_local_update_pending && (ready || expired))
    {
        CANFD_LocalUpdateReceive(&s_pending_local_update, ready);
        s_local_update_pending = false;
        release_priority_update_locked();
    }
    else if (s_master_update_pending)
    {
        if (ready && CANFD_MasterOTAStart(s_priority_master_node, &s_priority_master_image))
        {
            s_master_update_pending = false;
            s_priority_master_active = true;
        }
        else if (expired)
        {
            s_master_update_pending = false;
            release_priority_update_locked();
            g_canfd_app_status.requests_rejected++;
        }
    }
}

bool CANFD_AppPriorityUpdateReady(void)
{
    if (!lock_protocol())
    {
        return false;
    }
    const bool ready = priority_update_ready_locked(now_ms());
    (void)xSemaphoreGive(s_protocol_mutex);
    return ready;
}

static bool motor_ready_for_update(const canfd_master_node_status_t *status, uint32_t now)
{
    return status->fast_valid && status->slow_valid &&
           ((now - status->fast_received_ms) <= OTA_MOTOR_FAST_MAX_AGE_MS) &&
           ((now - status->slow_received_ms) <= OTA_MOTOR_SLOW_MAX_AGE_MS) &&
           ((status->fast_motor_state == MODE_MOTOR_STATE_DISABLED) ||
            (status->fast_motor_state == MODE_MOTOR_STATE_FAULT)) &&
           (status->transaction != CANFD_MASTER_WAITING) && !status->cyclic_enabled;
}

static uint8_t classify_motor_updates(uint8_t targets, uint32_t version, uint32_t now,
                                     bool allow_downgrade, canfd_motor_update_result_t *result)
{
    uint8_t ready = 0U;
    for (uint8_t side = 0U; side < MOTOR_UPDATE_SIDE_COUNT; ++side)
    {
        const uint8_t bit = (uint8_t)(1U << side);
        canfd_master_node_status_t status;
        if (((targets & bit) == 0U) || !CANFD_MasterGetNode(s_update_nodes[side], &status) ||
            !motor_ready_for_update(&status, now))
        {
            continue;
        }
        if (status.firmware_version == version)
        {
            result->current |= bit;
        }
        else if (!allow_downgrade && (status.firmware_version > version))
        {
            result->rejected |= bit;
        }
        else
        {
            ready |= bit;
        }
    }
    return ready;
}

static void start_motor_updates(uint8_t ready, const canfd_master_image_t *image, uint32_t now,
                                canfd_motor_update_result_t *result)
{
    for (uint8_t side = 0U; side < MOTOR_UPDATE_SIDE_COUNT; ++side)
    {
        const uint8_t bit = (uint8_t)(1U << side);
        if ((ready & bit) == 0U)
        {
            continue;
        }
        if (CANFD_MasterOTAStartVerified(side, s_update_nodes[side], image, now))
        {
            result->started |= bit;
        }
        else
        {
            result->rejected |= bit;
        }
    }
    if (result->started != 0U)
    {
        MB_ControlSuspend();
        s_motor_update_in_flight = true;
    }
}

canfd_motor_update_result_t CANFD_AppStartReservedMotorUpdate(uint8_t targets,
    const canfd_master_image_t *image, bool allow_partial, bool allow_downgrade)
{
    canfd_motor_update_result_t result = {0};
    if ((image == NULL) || ((targets & (uint8_t)~CANFD_MOTOR_UPDATE_BOTH) != 0U) || !lock_protocol())
    {
        result.rejected = targets;
        return result;
    }
    const uint32_t now = now_ms();
    if (!s_motor_update_reserved || s_motor_update_in_flight || (s_mode_phase != APP_MODE_IDLE) ||
        (!s_priority_update && (!MB_LocalEnabled() || MB_StopRequired() || MB_FallbackPending() || s_bus_off)))
    {
        result.rejected = targets;
    }
    else if (s_priority_update && !priority_update_ready_locked(now))
    {
        result.rejected = allow_partial ? targets : 0U;
    }
    else
    {
        const uint8_t ready = classify_motor_updates(targets, image->version, now, allow_downgrade, &result);
        const uint8_t waiting = targets & (uint8_t)~(ready | result.current | result.rejected);
        if ((waiting == 0U) || allow_partial)
        {
            result.rejected |= waiting;
            start_motor_updates(ready, image, now, &result);
        }
    }
    (void)xSemaphoreGive(s_protocol_mutex);
    return result;
}

bool CANFD_AppGetMotorUpdateStatus(uint8_t target, canfd_master_ota_status_t *status)
{
    if (((target != CANFD_MOTOR_UPDATE_LEFT) && (target != CANFD_MOTOR_UPDATE_RIGHT)) || !lock_protocol())
    {
        return false;
    }
    const uint8_t slot = (target == CANFD_MOTOR_UPDATE_LEFT) ? 0U : 1U;
    const bool available = CANFD_MasterOTAGetMotorStatus(slot, status);
    (void)xSemaphoreGive(s_protocol_mutex);
    return available;
}

void CANFD_AppReleaseMotorUpdate(void)
{
    if (lock_protocol())
    {
        if (!CANFD_MasterOTABusy())
        {
            release_priority_update_locked();
        }
        (void)xSemaphoreGive(s_protocol_mutex);
    }
}

bool CANFD_AppPublishRegister(uint16_t address, uint32_t value)
{
    if ((address != 2U) && (address != 3U) && ((address < 11U) || (address > 21U)))
    {
        return false;
    }
    if (!lock_protocol())
    {
        return false;
    }
    MB_SetStatus(address, value);
    (void)xSemaphoreGive(s_protocol_mutex);
    return true;
}

bool CANFD_AppPublishVin(uint32_t vin_mv, uint16_t raw, uint32_t status)
{
    if (!lock_protocol())
    {
        return false;
    }
    MB_SetStatus(MB_REG_VIN_MV, vin_mv);
    MB_SetStatus(MB_REG_VIN_ADC_RAW, raw);
    MB_SetStatus(MB_REG_VIN_ADC_STATUS, status);
    const uint32_t vin_cv = vin_mv / PANEL_MV_PER_CV;
    s_panel_vin_valid = (status == BSP_VIN_ADC_VALID) && (vin_cv <= UINT16_MAX);
    s_panel_vin_cv = s_panel_vin_valid ? (uint16_t)vin_cv : 0U;
    s_panel_vin_ms = now_ms();
    (void)xSemaphoreGive(s_protocol_mutex);
    return true;
}

bool CANFD_AppPublishBattery(bool soc_valid, uint8_t percent, bool current_valid, int16_t current_ma)
{
    if ((soc_valid && (percent > PANEL_BATTERY_PERCENT_MAX)) || !lock_protocol())
    {
        return false;
    }
    s_panel_soc_valid = soc_valid;
    s_panel_soc_percent = percent;
    s_panel_battery_current_valid = current_valid;
    s_panel_battery_current_ma = current_ma;
    s_panel_battery_ms = now_ms();
    (void)xSemaphoreGive(s_protocol_mutex);
    return true;
}

bool CANFD_AppPublishImuTelemetry(const canfd_imu_telemetry_t *sample)
{
    enum
    {
        IMU_REG_VALID = 0x000BU,
        IMU_REG_SAMPLE_MS = 0x000CU,
        IMU_REG_ACCEL_X = 0x000DU,
        IMU_REG_GYRO_X = 0x0010U,
        IMU_REG_ROLL = 0x0013U
    };

    if (!lock_protocol())
    {
        return false;
    }
    s_gait_imu_valid = sample != NULL;
    if (sample != NULL)
    {
        s_gait_imu = *sample;
        MB_SetStatus(IMU_REG_SAMPLE_MS, sample->sample_ms);
        for (uint16_t axis = 0U; axis < CANFD_IMU_AXIS_COUNT; ++axis)
        {
            MB_SetStatus((uint16_t)(IMU_REG_ACCEL_X + axis), (uint32_t)sample->accel_mg[axis]);
            MB_SetStatus((uint16_t)(IMU_REG_GYRO_X + axis), (uint32_t)sample->gyro_mdps[axis]);
            MB_SetStatus((uint16_t)(IMU_REG_ROLL + axis), (uint32_t)sample->attitude_mdeg[axis]);
        }
    }
    MB_SetStatus(IMU_REG_VALID, (sample != NULL) ? 1U : 0U);
    (void)xSemaphoreGive(s_protocol_mutex);
    return true;
}

bool CANFD_AppLocalAlgorithmEnabled(void)
{
    bool enabled;
    if (!lock_protocol())
    {
        return false;
    }
    enabled = MB_LocalEnabled() && !s_motor_update_reserved && !CANFD_LocalUpdateBusy();
    (void)xSemaphoreGive(s_protocol_mutex);
    return enabled;
}

/* Mode APIs serialize only snapshots and submission, never algorithm execution. */
static bool mode_service_allowed(void)
{
    return MB_LocalEnabled() && !s_motor_update_reserved && !MB_FallbackPending() && !MB_StopRequired() && !s_bus_off &&
           !CANFD_LocalUpdateBusy() && !CANFD_MasterOTABusy();
}

static void send_pending_stop(uint32_t now)
{
    bsp_canfd_frame_t stop;
    uint8_t stop_type = s_mode_stop ? MODE_STOP_DISABLE_OUTPUT : 0U;
    if (MB_StopRequired() && !s_bus_off && CANFD_MasterBuildEmergency(0U, stop_type, 0U, &stop) &&
        CANFD_MasterSubmit(&stop, false, 0U, now))
    {
        MB_StopAccepted();
        s_mode_stop = false;
    }
}

static void stop_mode_locked(bool panel_standby)
{
    s_locked_standby = false;
    disarm_mode();
    CANFD_MasterStopCycle(0U);
    if (panel_standby)
    {
        MB_RequestPanelStandby();
    }
    else
    {
        MB_RequestStop();
    }
    s_mode_stop = true;
    send_pending_stop(now_ms());
}

bool CANFD_AppEnterPanelStandby(uint32_t *generation)
{
    if ((generation == NULL) || !lock_protocol())
    {
        return false;
    }
    const bool local = MB_LocalEnabled();
    const bool locked_idle = (MB_Owner() == MB_OWNER_LOCKED) && (s_mode_phase == APP_MODE_IDLE);
    const bool accepted = (local || locked_idle) && !s_power_off_pending &&
                          !s_motor_update_reserved && !CANFD_LocalUpdateBusy() && !CANFD_MasterOTABusy();
    if (accepted && local)
    {
        set_gait_observation_locked(false, now_ms());
        stop_mode_locked(true);
    }
    if (accepted)
    {
        *generation = s_mode_generation;
    }
    (void)xSemaphoreGive(s_protocol_mutex);
    return accepted;
}

bool CANFD_AppRequestPowerOff(void)
{
    if (!lock_protocol())
    {
        return false;
    }
    const bool accepted = !s_power_off_pending && !s_motor_update_reserved &&
                          !CANFD_LocalUpdateBusy() && !CANFD_MasterOTABusy();
    if (accepted)
    {
        s_power_off_pending = true;
        stop_mode_locked(false);
        MB_ControlSuspend();
    }
    (void)xSemaphoreGive(s_protocol_mutex);
    return accepted;
}

static void abort_mode_for_reason(mb_mode_stop_reason_t reason)
{
    const bool active = s_mode_phase != APP_MODE_IDLE;
    const bool diagnose = active && (s_mode_config.mode == MODE_MANUAL_MIT) &&
                          (reason != MB_MODE_STOP_OTHER);
    if (active)
    {
        MB_SetStatus(MB_REG_MODE_STOP_REASON, (uint32_t)reason);
        MB_SetStatus(MB_REG_MODE_STOP_MS, now_ms());
        for (uint8_t side = 0U; side < MODE_CONTROL_SIDE_COUNT; ++side)
        {
            canfd_master_node_status_t motor;
            const bool valid = CANFD_MasterGetNode(s_mode_nodes[side], &motor) && motor.fast_valid;
            const int32_t velocity_mrpm = valid ? motor.velocity_mrpm : INT32_MIN;
            MB_SetStatus((uint16_t)(MB_REG_MODE_STOP_LEFT_MRPM + side), (uint32_t)velocity_mrpm);
        }
    }
    if (diagnose)
    {
        MB_ControlSuspend();
    }
    stop_mode_locked(false);
    s_locked_standby = diagnose;
}

static void abort_mode_locked(void)
{
    abort_mode_for_reason(MB_MODE_STOP_OTHER);
}

static void service_locked_standby(uint32_t now)
{
    if ((MB_Owner() != MB_OWNER_LOCKED) || MB_StopRequired() || s_bus_off || s_power_off_pending ||
        (s_motor_update_reserved && !s_priority_update) || CANFD_LocalUpdateBusy() ||
        CANFD_MasterOTABusy() || !bsp_canfd_is_tx_idle(BSP_CANFD_INSTANCE_ID))
    {
        return;
    }
    /* The locked owner only services disable and diagnostic traffic. */
    MB_ServiceLockedStandby(now);
    (void)CANFD_MasterRequestFirmwareVersion(CANFD_TX_MOTOR_NODE_LEFT, now);
    (void)CANFD_MasterRequestFirmwareVersion(CANFD_TX_MOTOR_NODE_RIGHT, now);
}

static bool configure_mode(const mode_control_config_t *config, uint32_t now, bool standing_can_check)
{
    if (config->mode == MODE_EMPTY)
    {
        if (!MB_LocalEnabled() || CANFD_LocalUpdateBusy())
        {
            return false;
        }
        if (s_gait_observe)
        {
            set_gait_observation_locked(false, now);
            return true;
        }
        abort_mode_locked();
        return true;
    }
    if (s_gait_observe)
    {
        return false;
    }
    if ((s_mode_phase != APP_MODE_IDLE) && (s_mode_config.mode == MODE_MANUAL_MIT))
    {
        return false;
    }
    const bool entering_motor_test = ((config->mode == MODE_VELOCITY_TEST) ||
                                      (config->mode == MODE_MANUAL_MIT)) &&
                                     ((s_mode_phase != APP_MODE_RUNNING) || (s_mode_config.mode != config->mode));
    if (!mode_service_allowed() || (s_joint_zero_status == CANFD_JOINT_ZERO_PENDING) ||
        ((s_joint_zero_status == CANFD_JOINT_ZERO_FAILED) && (config->mode != MODE_VELOCITY_TEST) &&
         (config->mode != MODE_MANUAL_MIT)) ||
        (!entering_motor_test && (s_mode_phase != APP_MODE_IDLE) && (s_mode_phase != APP_MODE_RUNNING)))
    {
        return false;
    }
    if (!standing_can_check && ((config->maximum_torque_nm <= 0.0F) ||
        (config->maximum_torque_nm > S2_ASSIST_MAX_TORQUE_NM) ||
        ((config->mode != MODE_VELOCITY_TEST) && (config->mode != MODE_MANUAL_MIT) &&
         ((s_mode_joint[0].joint_per_rotor == 0.0F) || (s_mode_joint[1].joint_per_rotor == 0.0F)))))
    {
        return false;
    }
    if ((config->mode == MODE_SINE_TEST) && !sine_test_can_start(now))
    {
        return false;
    }
    if ((s_mode_phase == APP_MODE_IDLE) || (config->mode == MODE_SINE_TEST) || entering_motor_test)
    {
        CANFD_MasterStopCycle(0U);
        MB_ControlSuspend();
        set_mode_phase(APP_MODE_DRAINING, now);
    }
    s_sine_reference.valid = false;
    s_standing_can_check = standing_can_check;
    clear_mode_outputs(now);
    s_mode_config = *config;
    s_mode_config.wear_detection_enabled = (S2_WEAR_DETECTION_ENABLED != 0U) && config->wear_detection_enabled;
    s_panel_start_gear = 0U;
    s_mode_generation++;
    MB_LocalModeSelected();
    MB_SetStatus(2U, (uint32_t)config->mode);
    MB_SetStatus(3U, config->gear);
    return true;
}

static void apply_joint_ratios(const canfd_mode_joint_calibration_t *calibration)
{
    s_mode_joint[0].joint_per_rotor = S2_LOCAL_LEFT_JOINT_DIRECTION / calibration->gear_ratio[0];
    s_mode_joint[1].joint_per_rotor = S2_LOCAL_RIGHT_JOINT_DIRECTION / calibration->gear_ratio[1];
    ++s_joint_calibration_generation;
    s_mode_sensors.imu_valid = false;
    MB_SetStatus(MB_REG_POSTURE_VALID, 0U);
}

static bool calibrate_joints(const canfd_mode_joint_calibration_t *calibration)
{
    uint8_t side;
    if ((calibration == NULL) || !mode_service_allowed() || (s_mode_phase != APP_MODE_IDLE) ||
        (s_joint_zero_status == CANFD_JOINT_ZERO_PENDING))
    {
        return false;
    }
    for (side = 0U; side < MODE_CONTROL_SIDE_COUNT; side++)
    {
        if (!isfinite(calibration->gear_ratio[side]) || (calibration->gear_ratio[side] < MODE_MIN_GEAR_RATIO) ||
            (calibration->gear_ratio[side] > MODE_MAX_NATIVE_GEAR_RATIO))
        {
            return false;
        }
    }
    s_panel_start_gear = 0U;
    apply_joint_ratios(calibration);
    return true;
}

#if S2_LOCAL_MODE_ENABLED
static void service_local_startup(uint32_t now)
{
    static const canfd_mode_joint_calibration_t calibration = {
        {S2_LOCAL_LEFT_GEAR_RATIO, S2_LOCAL_RIGHT_GEAR_RATIO}
    };
    static const mode_control_config_t config = {
        S2_LOCAL_STANDING_CAN_CHECK ? MODE_STRONG : S2_LOCAL_MODE, S2_LOCAL_GEAR,
        S2_LOCAL_STANDING_CAN_CHECK ? 0.0F : S2_LOCAL_LIMIT_NM, S2_LOCAL_STEP_PERIOD_S,
        S2_LOCAL_LEFT_INCREMENT, S2_LOCAL_RIGHT_INCREMENT, false
    };
    const bool standing_can_check = S2_LOCAL_STANDING_CAN_CHECK != 0U;
    if (!s_local_start_attempted && (now >= S2_LOCAL_START_DELAY_MS))
    {
        s_local_start_attempted = true;
        if ((config.mode != MODE_EMPTY) && ModeControl_ConfigValid(&config) &&
            (standing_can_check || calibrate_joints(&calibration)) &&
            configure_mode(&config, now, standing_can_check))
        {
            s_local_generation = s_mode_generation;
            s_local_started = now;
        }
    }
    if ((S2_LOCAL_SESSION_MS != 0U) && (s_mode_phase != APP_MODE_IDLE) &&
        (s_local_generation == s_mode_generation) &&
        ((uint32_t)(now - s_local_started) >= S2_LOCAL_SESSION_MS))
    {
        abort_mode_locked();
    }
}
#endif

bool CANFD_AppModeCalibrate(const canfd_mode_joint_calibration_t *calibration)
{
    bool accepted;
    if (!lock_protocol())
    {
        return false;
    }
    accepted = calibrate_joints(calibration);
    (void)xSemaphoreGive(s_protocol_mutex);
    return accepted;
}

bool CANFD_AppModeConfigure(const mode_control_config_t *config)
{
    bool accepted;
    if (!ModeControl_ConfigValid(config) || (config->mode == MODE_GAIT_ASSIST) ||
        (config->mode == MODE_MANUAL_MIT) || !lock_protocol())
    {
        return false;
    }
    accepted = configure_mode(config, now_ms(), false);
    (void)xSemaphoreGive(s_protocol_mutex);
    return accepted;
}

static bool select_panel_mode(control_mode_t mode, uint8_t gear, uint32_t now)
{
    const mode_control_config_t default_config = {
        mode, gear, S2_LOCAL_LIMIT_NM, S2_LOCAL_STEP_PERIOD_S,
        S2_LOCAL_LEFT_INCREMENT, S2_LOCAL_RIGHT_INCREMENT, false,
    };
    mode_control_config_t config = (s_mode_config.maximum_torque_nm > 0.0F) ? s_mode_config : default_config;
    if (mode == MODE_GAIT_ASSIST)
    {
        return s_mode_phase != APP_MODE_IDLE && s_mode_config.mode == MODE_GAIT_ASSIST;
    }
    config.mode = mode;
    config.gear = gear;
    if (!ModeControl_ConfigValid(&config))
    {
        return false;
    }
    if (mode == MODE_EMPTY)
    {
        return configure_mode(&config, now, false);
    }
    if ((config.maximum_torque_nm <= 0.0F) || !mode_service_allowed() ||
        !ModeControl_SensorInputValid(&config, &s_mode_sensors, now))
    {
        return false;
    }
    if (s_gait_observe && (mode == MODE_VELOCITY_TEST))
    {
        return true;
    }
    if ((mode == MODE_VELOCITY_TEST) && (s_mode_phase == APP_MODE_RUNNING) &&
        (s_mode_config.mode == MODE_VELOCITY_TEST))
    {
        /* Change assistance gain without restarting the active test. */
        s_mode_config.gear = gear;
        MB_SetStatus(3U, gear);
        return true;
    }
    return configure_mode(&config, now, false);
}

bool CANFD_AppModeSelect(control_mode_t mode, uint8_t gear)
{
    bool accepted;
    if ((mode == MODE_MANUAL_MIT) || !lock_protocol())
    {
        return false;
    }
    s_panel_start_gear = 0U;
    accepted = select_panel_mode(mode, gear, now_ms());
    (void)xSemaphoreGive(s_protocol_mutex);
    return accepted;
}

static uint8_t battery_percent_from_voltage(uint16_t voltage_cv)
{
    if (voltage_cv >= PANEL_BATTERY_FULL_CV)
    {
        return PANEL_BATTERY_PERCENT_MAX;
    }
    if (voltage_cv <= PANEL_BATTERY_EMPTY_CV)
    {
        return 0U;
    }
    return (uint8_t)(((uint32_t)voltage_cv - PANEL_BATTERY_EMPTY_CV) * PANEL_BATTERY_PERCENT_MAX /
                     (PANEL_BATTERY_FULL_CV - PANEL_BATTERY_EMPTY_CV));
}

bool CANFD_AppGetPanelState(canfd_panel_state_t *state)
{
    canfd_master_node_status_t status;
    uint8_t side;
    uint32_t now;
    if ((state == NULL) || !lock_protocol())
    {
        return false;
    }
    now = now_ms();
    *state = (canfd_panel_state_t){0};
    state->mode = s_gait_observe ? MODE_VELOCITY_TEST : s_mode_config.mode;
    state->gear = s_gait_observe ? S2_LOCAL_GEAR : s_mode_config.gear;
    state->joint_zero = s_joint_zero_status;
    state->gait_observing = s_gait_observe;
    state->mode_selected = s_gait_observe || (s_mode_phase != APP_MODE_IDLE);
    state->generation = s_mode_generation;
    state->posture = s_mode_sensors.imu_valid ? (uint8_t)s_mode_sensors.posture : (uint8_t)STAND_POSTURE;
    if (s_panel_vin_valid && ((uint32_t)(now - s_panel_vin_ms) <= PANEL_BATTERY_MAX_AGE_MS))
    {
        state->battery_valid = true;
        state->voltage_cv = s_panel_vin_cv;
    }
    for (side = 0U; side < MODE_CONTROL_SIDE_COUNT; side++)
    {
        if (!CANFD_MasterGetNode(s_mode_nodes[side], &status) || !status.fast_valid)
        {
            continue;
        }
        state->motor_fault = state->motor_fault || (status.faults != 0U);
        if (!state->battery_valid && (status.voltage_cv != 0U) &&
            ((uint32_t)(now - status.fast_received_ms) <= PANEL_BATTERY_MAX_AGE_MS))
        {
            state->battery_valid = true;
            state->voltage_cv = status.voltage_cv;
        }
    }
    if (s_panel_soc_valid && ((now - s_panel_battery_ms) <= PANEL_BATTERY_SAMPLE_MAX_AGE_MS))
    {
        state->battery_from_gauge = true;
        state->battery_valid = true;
        state->battery_percent = s_panel_soc_percent;
    }
    else if (state->battery_valid)
    {
        state->battery_percent = battery_percent_from_voltage(state->voltage_cv);
    }
    (void)xSemaphoreGive(s_protocol_mutex);
    return true;
}

bool CANFD_AppPublishModeSensors(const mode_control_input_t *sensors)
{
    if ((sensors == NULL) || !lock_protocol())
    {
        return false;
    }
    s_mode_sensors = *sensors;
    s_mode_sensors.standing_can_check = false;
    (void)xSemaphoreGive(s_protocol_mutex);
    return true;
}

static mb_mode_stop_reason_t motor_feedback_issue(uint8_t side, uint32_t now,
                                                  canfd_master_node_status_t *status)
{
    if (!CANFD_MasterGetNode(s_mode_nodes[side], status) || !status->fast_valid ||
        ((uint32_t)(now - status->fast_received_ms) > MODE_CONTROL_MAX_AGE_MS))
    {
        return MB_MODE_STOP_FEEDBACK_STALE;
    }
    return (status->faults == 0U) ? MB_MODE_STOP_NONE : MB_MODE_STOP_MOTOR_FAULT;
}

static bool read_fresh_motor(uint8_t side, uint32_t now, canfd_master_node_status_t *status)
{
    return motor_feedback_issue(side, now, status) == MB_MODE_STOP_NONE;
}

static float joint_position_deg(const canfd_master_node_status_t *status)
{
    return (float)status->position_mdeg / MODE_MILLI_PER_UNIT;
}

static float motor_velocity_rpm(const canfd_master_node_status_t *status)
{
    return (float)status->velocity_mrpm / MODE_MILLI_PER_UNIT;
}

static bool read_stationary_disabled_motor(uint8_t side, float ratio, uint32_t now,
                                          canfd_master_node_status_t *status)
{
    return isfinite(ratio) && (ratio >= MODE_MIN_GEAR_RATIO) && read_fresh_motor(side, now, status) &&
           status->joint_position_valid && (status->fast_motor_state == MODE_MOTOR_STATE_DISABLED) &&
           ((status->transaction != CANFD_MASTER_WAITING) ||
            MB_ControlOwnsTransaction(s_mode_nodes[side], status->last_command_sequence)) &&
           (fabsf(motor_velocity_rpm(status)) <= MODE_ZERO_MAX_JOINT_RPM * ratio);
}

static void service_panel_strong_start(uint32_t now)
{
    canfd_master_node_status_t status;
    if (s_panel_start_gear == 0U)
    {
        return;
    }
    if ((s_mode_phase != APP_MODE_IDLE) || !mode_service_allowed() ||
        ((uint32_t)(now - s_panel_start_requested_ms) >= PANEL_STRONG_START_TIMEOUT_MS))
    {
        s_panel_start_gear = 0U;
        return;
    }
    if ((s_joint_zero_status == CANFD_JOINT_ZERO_DONE) &&
        read_stationary_disabled_motor(0U, S2_LOCAL_LEFT_GEAR_RATIO, now, &status) &&
        read_stationary_disabled_motor(1U, S2_LOCAL_RIGHT_GEAR_RATIO, now, &status))
    {
        /* The regular selection path checks the fresh, post-calibration IMU state. */
        (void)select_panel_mode(MODE_STRONG, s_panel_start_gear, now);
    }
}

static const canfd_mode_joint_calibration_t s_panel_joint_ratio = {
    {S2_LOCAL_LEFT_GEAR_RATIO, S2_LOCAL_RIGHT_GEAR_RATIO}
};

static void finish_joint_zero(bool success)
{
    const bool was_pending = s_joint_zero_status == CANFD_JOINT_ZERO_PENDING;
    s_joint_zero_status = success ? CANFD_JOINT_ZERO_DONE : CANFD_JOINT_ZERO_FAILED;
    MB_SetStatus(MB_REG_JOINT_ZERO_VALID, success ? 1U : 0U);
    if (!success)
    {
        for (uint8_t side = 0U; side < s_joint_zero_submitted; ++side)
        {
            (void)CANFD_MasterCancelTransaction(s_mode_nodes[side], s_joint_zero_sequence[side]);
        }
        s_panel_start_gear = 0U;
    }
    else
    {
        apply_joint_ratios(&s_panel_joint_ratio);
    }

    s_joint_zero_submitted = 0U;
    if (was_pending && (s_mode_phase == APP_MODE_IDLE) && MB_LocalEnabled() && !CANFD_LocalUpdateBusy())
    {
        /* Keep feedback available while a new posture estimate is being formed. */
        MB_ControlResumeStandby();
    }
}

static void check_joint_zero_boot_epoch(const bsp_canfd_frame_t *frame)
{
    if (((s_joint_zero_status != CANFD_JOINT_ZERO_DONE) &&
         (s_joint_zero_status != CANFD_JOINT_ZERO_PENDING)) ||
        (frame->data[0] != CANFD_CMD_SLOW_STATUS))
    {
        return;
    }

    for (uint8_t side = 0U; side < MODE_CONTROL_SIDE_COUNT; ++side)
    {
        canfd_master_node_status_t status;
        if ((frame->id == (0x280U + s_mode_nodes[side])) &&
            CANFD_MasterGetNode(s_mode_nodes[side], &status) &&
            (status.boot_generation != s_joint_zero_boot_generation[side]))
        {
            finish_joint_zero(false);
            if (s_mode_phase != APP_MODE_IDLE)
            {
                abort_mode_locked();
            }
            return;
        }
    }
}

static void service_joint_zero(uint32_t now)
{
    if (s_joint_zero_status != CANFD_JOINT_ZERO_PENDING)
    {
        return;
    }
    if (!mode_service_allowed() || ((uint32_t)(now - s_joint_zero_started_ms) >= MODE_ZERO_TIMEOUT_MS))
    {
        finish_joint_zero(false);
        return;
    }

    bool confirmed = true;
    for (uint8_t side = 0U; side < MODE_CONTROL_SIDE_COUNT; ++side)
    {
        canfd_master_node_status_t status;
        if (!CANFD_MasterGetNode(s_mode_nodes[side], &status) ||
            (status.last_command != CANFD_CMD_ACTION) ||
            (status.last_command_sequence != s_joint_zero_sequence[side]) ||
            ((status.transaction != CANFD_MASTER_WAITING) &&
             ((status.transaction != CANFD_MASTER_ACKED) || (status.last_ack_state != MODE_MOTOR_STATE_DISABLED))))
        {
            finish_joint_zero(false);
            return;
        }

        confirmed = confirmed && (status.transaction == CANFD_MASTER_ACKED) &&
                    (status.fast_sequence != status.last_ack_fast_sequence) &&
                    (status.position_mdeg >= -MODE_ZERO_MAX_POSITION_MDEG) &&
                    (status.position_mdeg <= MODE_ZERO_MAX_POSITION_MDEG) &&
                    read_stationary_disabled_motor(side, s_panel_joint_ratio.gear_ratio[side], now, &status);
    }
    if (confirmed)
    {
        finish_joint_zero(true);
    }
}

static bool zero_joints(uint32_t now)
{
    if ((s_mode_phase != APP_MODE_IDLE) || !mode_service_allowed() ||
        (s_joint_zero_status == CANFD_JOINT_ZERO_PENDING))
    {
        return false;
    }

    for (uint8_t side = 0U; side < MODE_CONTROL_SIDE_COUNT; ++side)
    {
        canfd_master_node_status_t status;
        if (!read_stationary_disabled_motor(side, s_panel_joint_ratio.gear_ratio[side], now, &status))
        {
            return false;
        }
        s_joint_zero_boot_generation[side] = status.boot_generation;
    }

    MB_ControlSuspend();
    s_joint_zero_started_ms = now;
    s_joint_zero_status = CANFD_JOINT_ZERO_PENDING;
    s_joint_zero_submitted = 0U;
    for (uint8_t side = 0U; side < MODE_CONTROL_SIDE_COUNT; ++side)
    {
        const uint8_t node = s_mode_nodes[side];
        bsp_canfd_frame_t frame;
        canfd_master_node_status_t status;
        if (!CANFD_MasterBuildAction(node, CANFD_ACTION_ZERO_JOINT, 0U, &frame) ||
            !CANFD_MasterSubmit(&frame, false, 0U, now) || !CANFD_MasterGetNode(node, &status))
        {
            finish_joint_zero(false);
            return false;
        }
        s_joint_zero_sequence[side] = status.last_command_sequence;
        ++s_joint_zero_submitted;
    }

    ++s_joint_calibration_generation;
    s_mode_sensors.imu_valid = false;
    MB_SetStatus(MB_REG_POSTURE_VALID, 0U);
    MB_SetStatus(MB_REG_JOINT_ZERO_VALID, 0U);
    return true;
}

bool CANFD_AppModeZeroJoints(void)
{
    if (!lock_protocol())
    {
        return false;
    }
    const bool accepted = zero_joints(now_ms());
    if (accepted)
    {
        s_panel_start_gear = 0U;
    }
    (void)xSemaphoreGive(s_protocol_mutex);
    return accepted;
}

bool CANFD_AppModeZeroAndStartStrong(uint8_t gear)
{
    bool accepted = false;
    if ((gear < 1U) || (gear > 8U) || !lock_protocol())
    {
        return false;
    }
    const uint32_t now = now_ms();
    if (zero_joints(now))
    {
        s_panel_start_requested_ms = now;
        s_panel_start_gear = gear;
        accepted = true;
    }
    (void)xSemaphoreGive(s_protocol_mutex);
    return accepted;
}

bool CANFD_AppSetGaitObservation(bool enabled)
{
    if (!lock_protocol())
    {
        return false;
    }
    const bool accepted = s_gait_observe || (enabled && mode_service_allowed());
    if (accepted && (enabled != s_gait_observe))
    {
        if (enabled && (s_mode_phase != APP_MODE_IDLE))
        {
            stop_mode_locked(true);
        }
        s_panel_start_gear = 0U;
        set_gait_observation_locked(enabled, now_ms());
    }
    (void)xSemaphoreGive(s_protocol_mutex);
    return accepted;
}

static bool gait_motor(uint8_t side, uint32_t now, bool active, gait_phase_input_t *input)
{
    const float degrees_to_radians = 0.01745329252F;
    const float rpm_to_rads = 0.10471975512F;
    canfd_master_node_status_t status;
    if (!read_fresh_motor(side, now, &status) || !status.joint_position_valid ||
        (active ? ((status.fast_motor_state != MODE_MOTOR_STATE_IDLE) &&
                   (status.fast_motor_state != MODE_MOTOR_STATE_MIT)) :
                  (status.fast_motor_state != MODE_MOTOR_STATE_DISABLED)))
    {
        return false;
    }
    const float configured = s_mode_joint[side].joint_per_rotor;
    const float ratio = configured != 0.0F ? configured : s_velocity_joints[side].joint_per_rotor;
    const float direction = ratio < 0.0F ? -1.0F : 1.0F;
    input->joint_rad[side] = joint_position_deg(&status) * direction * degrees_to_radians;
    input->joint_rad_s[side] = motor_velocity_rpm(&status) * ratio * rpm_to_rads;
    return true;
}

bool CANFD_AppStartGaitAssist(void)
{
    const float arm_speed = 0.12F;
    const float arm_score = 0.45F;
    if (!lock_protocol())
    {
        return false;
    }
    const uint32_t now = now_ms();
    bool accepted = (s_mode_phase != APP_MODE_IDLE) && (s_mode_config.mode == MODE_GAIT_ASSIST);
    gait_phase_input_t input;
    if (!accepted && s_gait_observe && (s_gait_last_result.state == GAIT_PHASE_READY) &&
        ((uint32_t)(now - s_gait_last_result.time_ms) < MODE_CONTROL_MAX_AGE_MS) &&
        (s_gait_last_result.walking < arm_score) && (s_joint_zero_status == CANFD_JOINT_ZERO_DONE) &&
        gait_motor(0U, now, false, &input) && gait_motor(1U, now, false, &input) &&
        (fabsf(input.joint_rad_s[0]) < arm_speed) && (fabsf(input.joint_rad_s[1]) < arm_speed))
    {
        const mode_control_config_t config = {
            MODE_GAIT_ASSIST, S2_LOCAL_GEAR, S2_GAIT_ASSIST_PEAK_NM, S2_LOCAL_STEP_PERIOD_S,
            S2_LOCAL_LEFT_INCREMENT, S2_LOCAL_RIGHT_INCREMENT, false,
        };
        s_gait_observe = false;
        accepted = configure_mode(&config, now, false);
        s_gait_observe = !accepted;
    }
    (void)xSemaphoreGive(s_protocol_mutex);
    return accepted;
}

gait_phase_state_t CANFD_AppReadGait(gait_phase_input_t *input, uint32_t *generation)
{
    const uint32_t imu_max_age_ms = 60U;
    if ((input == NULL) || (generation == NULL) || !lock_protocol())
    {
        return GAIT_PHASE_OFF;
    }
    const uint32_t now = now_ms();
    const bool active = (s_mode_phase != APP_MODE_IDLE) && (s_mode_config.mode == MODE_GAIT_ASSIST);
    const bool acquiring = (s_gait_observe && (s_mode_phase == APP_MODE_IDLE)) ||
                           (active && (s_mode_phase == APP_MODE_RUNNING));
    gait_phase_state_t state = (s_gait_observe || active) ? GAIT_PHASE_WAITING : GAIT_PHASE_OFF;
    *generation = s_mode_generation;
    input->time_ms = now;
    if (acquiring && (s_joint_zero_status != CANFD_JOINT_ZERO_PENDING) &&
        mode_service_allowed() && s_gait_imu_valid &&
        ((uint32_t)(now - s_gait_imu.sample_ms) < imu_max_age_ms) &&
        gait_motor(0U, now, active, input) && gait_motor(1U, now, active, input))
    {
        (void)memcpy(input->accel_mg, s_gait_imu.accel_mg, sizeof(input->accel_mg));
        (void)memcpy(input->gyro_mdps, s_gait_imu.gyro_mdps, sizeof(input->gyro_mdps));
        state = GAIT_PHASE_READY;
    }
    (void)xSemaphoreGive(s_protocol_mutex);
    return state;
}

void CANFD_AppWriteGait(uint32_t generation, const gait_phase_result_t *result)
{
    if ((result == NULL) || !lock_protocol())
    {
        return;
    }
    const bool active = (s_mode_phase != APP_MODE_IDLE) && (s_mode_config.mode == MODE_GAIT_ASSIST);
    if ((s_gait_observe || active) && (generation == s_mode_generation))
    {
        s_gait_last_result = *result;
        MB_PublishGait(generation, result);
    }
    (void)xSemaphoreGive(s_protocol_mutex);
}

bool CANFD_AppModeStartVelocityTest(void)
{
    if (!lock_protocol())
    {
        return false;
    }
    canfd_master_node_status_t status;
    const uint32_t now = now_ms();
    const bool already_selected = (s_mode_phase != APP_MODE_IDLE) &&
                                  (s_mode_config.mode == MODE_VELOCITY_TEST) &&
                                  (s_mode_config.gear == MODE_VELOCITY_TEST_PEAK_GEAR);
    bool accepted = false;
    if (!s_gait_observe && mode_service_allowed() &&
        read_fresh_motor(0U, now, &status) && read_fresh_motor(1U, now, &status))
    {
        accepted = already_selected || select_panel_mode(MODE_VELOCITY_TEST, MODE_VELOCITY_TEST_PEAK_GEAR, now);
    }
    (void)xSemaphoreGive(s_protocol_mutex);
    return accepted;
}

bool CANFD_AppModeStartManualMit(void)
{
    if (!lock_protocol())
    {
        return false;
    }
    canfd_master_node_status_t status;
    const uint32_t now = now_ms();
    bool accepted = false;
    if (!s_gait_observe && mode_service_allowed() &&
        read_fresh_motor(0U, now, &status) && read_fresh_motor(1U, now, &status))
    {
        const bool selected = (s_mode_phase != APP_MODE_IDLE) && (s_mode_config.mode == MODE_MANUAL_MIT);
        if (selected)
        {
            accepted = true;
        }
        else
        {
            accepted = select_panel_mode(MODE_MANUAL_MIT, S2_LOCAL_GEAR, now);
        }
    }
    (void)xSemaphoreGive(s_protocol_mutex);
    return accepted;
}

bool CANFD_AppModeLeaveVelocityTest(void)
{
    if (!lock_protocol())
    {
        return false;
    }
    const bool active_test = (s_mode_phase != APP_MODE_IDLE) &&
                             ((s_mode_config.mode == MODE_VELOCITY_TEST) || (s_mode_config.mode == MODE_GAIT_ASSIST) ||
                              (s_mode_config.mode == MODE_MANUAL_MIT)) &&
                             MB_LocalEnabled() && !CANFD_LocalUpdateBusy();
    if (active_test)
    {
        stop_mode_locked(true);
    }
    (void)xSemaphoreGive(s_protocol_mutex);
    return active_test;
}

static bool read_posture_motors(uint32_t now, canfd_posture_motor_feedback_t *feedback)
{
    if ((s_joint_zero_status == CANFD_JOINT_ZERO_PENDING) || (s_joint_zero_status == CANFD_JOINT_ZERO_FAILED))
    {
        return false;
    }

    for (uint8_t side = 0U; side < MODE_CONTROL_SIDE_COUNT; ++side)
    {
        canfd_master_node_status_t status;
        const float scale = s_mode_joint[side].joint_per_rotor;

        if ((scale == 0.0F) || !read_fresh_motor(side, now, &status) ||
            ((status.fast_motor_state != MODE_MOTOR_STATE_DISABLED) &&
             (status.fast_motor_state != MODE_MOTOR_STATE_IDLE) &&
             (status.fast_motor_state != MODE_MOTOR_STATE_MIT)))
        {
            return false;
        }
        feedback->velocity_rpm[side] = motor_velocity_rpm(&status) * scale;
    }
    feedback->calibration_generation = s_joint_calibration_generation;
    return true;
}

bool CANFD_AppGetPostureFeedback(uint32_t imu_sample_ms, canfd_posture_motor_feedback_t *feedback)
{
    if ((feedback == NULL) || !lock_protocol())
    {
        return false;
    }
    const uint32_t now = now_ms();
    const bool available = !s_bus_off &&
                           ((uint32_t)(now - imu_sample_ms) <= MODE_CONTROL_MAX_AGE_MS) &&
                           read_posture_motors(now, feedback);
    (void)xSemaphoreGive(s_protocol_mutex);
    return available;
}

bool CANFD_AppPublishPosture(const canfd_mode_posture_t *posture, uint32_t calibration_generation)
{
    if (!lock_protocol())
    {
        return false;
    }
    const bool fresh = (posture != NULL) && !s_bus_off &&
                       (calibration_generation == s_joint_calibration_generation) &&
                       ((uint32_t)(now_ms() - posture->sample_ms) <= MODE_CONTROL_MAX_AGE_MS);
    if (fresh)
    {
        s_mode_sensors.imu_ms = posture->sample_ms;
        s_mode_sensors.roll_deg = posture->roll_deg;
        s_mode_sensors.pitch_deg = posture->pitch_deg;
        s_mode_sensors.yaw_deg = posture->yaw_deg;
        s_mode_sensors.world_gyro_x_rad_s = posture->world_gyro_x_rad_s;
        s_mode_sensors.world_gyro_z_average_rad_s = posture->world_gyro_z_average_rad_s;
        s_mode_sensors.world_y_velocity_abs = posture->world_y_velocity_abs;
        s_mode_sensors.posture = posture->posture;
        s_mode_sensors.ai_mode = posture->ai_mode;
        MB_SetStatus(MB_REG_POSTURE_CLASS, (uint32_t)posture->posture);
        MB_SetStatus(MB_REG_POSTURE_AI_MODE, (uint32_t)posture->ai_mode);
        MB_SetStatus(MB_REG_POSTURE_SAMPLE_MS, posture->sample_ms);
    }
    s_mode_sensors.imu_valid = fresh;
    MB_SetStatus(MB_REG_POSTURE_VALID, fresh ? 1U : 0U);
    (void)xSemaphoreGive(s_protocol_mutex);
    return fresh || (posture == NULL);
}

static mb_mode_stop_reason_t snapshot_motor(uint8_t side, uint32_t now, uint8_t expected_state,
                                            mode_control_input_t *input, bool allow_standby_probe,
                                            const mode_joint_t *joint)
{
    canfd_master_node_status_t status;
    const mb_mode_stop_reason_t issue = motor_feedback_issue(side, now, &status);
    if (issue != MB_MODE_STOP_NONE)
    {
        return issue;
    }
    if (!status.joint_position_valid)
    {
        return MB_MODE_STOP_MOTOR_POSITION;
    }
    if ((status.transaction == CANFD_MASTER_WAITING) &&
        (!allow_standby_probe || !MB_ControlOwnsTransaction(s_mode_nodes[side], status.last_command_sequence)))
    {
        return MB_MODE_STOP_MOTOR_TRANSACTION;
    }
    if ((status.fast_motor_state != expected_state) &&
        ((expected_state != MODE_MOTOR_STATE_IDLE) || (status.fast_motor_state != MODE_MOTOR_STATE_MIT)))
    {
        return MB_MODE_STOP_MOTOR_STATE;
    }
    input->received_ms[side] = status.fast_received_ms;
    if (s_standing_can_check)
    {
        input->position_deg[side] = joint_position_deg(&status);
        input->velocity_rpm[side] = motor_velocity_rpm(&status);
        return MB_MODE_STOP_NONE;
    }
    const float direction = (joint->joint_per_rotor < 0.0F) ? -1.0F : 1.0F;
    input->position_deg[side] = joint_position_deg(&status) * direction;
    input->velocity_rpm[side] = motor_velocity_rpm(&status) * joint->joint_per_rotor;
    return MB_MODE_STOP_NONE;
}

static bool sine_test_can_start(uint32_t now)
{
    mode_control_input_t input = {0};
    const uint8_t state = (s_mode_phase == APP_MODE_IDLE) ? MODE_MOTOR_STATE_DISABLED : MODE_MOTOR_STATE_IDLE;

    if (s_standing_can_check)
    {
        return false;
    }
    const bool allow_standby_probe = state == MODE_MOTOR_STATE_DISABLED;
    input.motor_valid =
        (snapshot_motor(0U, now, state, &input, allow_standby_probe, &s_mode_joint[0]) == MB_MODE_STOP_NONE) &&
        (snapshot_motor(1U, now, state, &input, allow_standby_probe, &s_mode_joint[1]) == MB_MODE_STOP_NONE);
    return ModeSineTest_Ready(&input);
}

static mb_mode_stop_reason_t mode_input(uint32_t now, uint8_t motor_state, mode_control_input_t *input)
{
    control_mode_t mode;
    *input = s_mode_sensors;
    input->sine_reference = s_sine_reference;
    if (s_standing_can_check)
    {
        *input = (mode_control_input_t){0};
        input->standing_can_check = true;
        input->posture = STAND_POSTURE;
    }
    const mode_joint_t *const joints =
        ((s_mode_config.mode == MODE_VELOCITY_TEST) || (s_mode_config.mode == MODE_MANUAL_MIT)) ?
        s_velocity_joints : s_mode_joint;
    for (uint8_t side = 0U; side < MODE_CONTROL_SIDE_COUNT; ++side)
    {
        const mb_mode_stop_reason_t issue = snapshot_motor(side, now, motor_state, input, false, &joints[side]);
        if (issue != MB_MODE_STOP_NONE)
        {
            input->motor_valid = false;
            return issue;
        }
    }
    input->motor_valid = true;
    if (!ModeControl_InputValid(&s_mode_config, input, now))
    {
        const bool velocity_test = s_mode_config.mode == MODE_VELOCITY_TEST;
        return (velocity_test && !ModeVelocityTest_WithinLimits(input)) ?
               MB_MODE_STOP_JOINT_SPEED : MB_MODE_STOP_INPUT;
    }
    mode = (s_mode_config.mode == MODE_AI) ? input->ai_mode : s_mode_config.mode;
    const bool ready = ((s_mode_config.mode != MODE_SINE_TEST) || (s_mode_phase == APP_MODE_RUNNING) ||
                        ModeSineTest_Ready(input)) &&
                       (!s_mode_config.wear_detection_enabled || ((mode != MODE_STRONG) && (mode != MODE_SOFT)) ||
                        WearDetection_FeedbackValid(input, now));
    return ready ? MB_MODE_STOP_NONE : MB_MODE_STOP_INPUT;
}

static bool motors_busy(void)
{
    uint8_t side;
    canfd_master_node_status_t status;
    for (side = 0U; side < MODE_CONTROL_SIDE_COUNT; side++)
    {
        if (!CANFD_MasterGetNode(s_mode_nodes[side], &status) || (status.transaction == CANFD_MASTER_WAITING))
        {
            return true;
        }
    }
    return false;
}

static void send_mode_action(uint32_t now, uint8_t action, uint8_t mode, app_mode_phase_t next)
{
    uint8_t side;
    bsp_canfd_frame_t frame;
    canfd_master_node_status_t status;
    for (side = 0U; side < MODE_CONTROL_SIDE_COUNT; side++)
    {
        uint8_t node = s_mode_nodes[side];
        if (!CANFD_MasterBuildAction(node, action, mode, &frame) ||
            !CANFD_MasterSubmit(&frame, false, 0U, now) || !CANFD_MasterGetNode(node, &status))
        {
            abort_mode_locked();
            return;
        }
        s_mode_sequence[side] = status.last_command_sequence;
    }
    set_mode_phase(next, now);
}

static bool mode_action_complete(uint8_t expected_state)
{
    uint8_t side;
    canfd_master_node_status_t status;
    bool waiting = false;
    for (side = 0U; side < MODE_CONTROL_SIDE_COUNT; side++)
    {
        if (!CANFD_MasterGetNode(s_mode_nodes[side], &status) ||
            (status.last_command_sequence != s_mode_sequence[side]) || (status.last_command != CANFD_CMD_ACTION))
        {
            abort_mode_locked();
            return false;
        }
        if (status.transaction == CANFD_MASTER_WAITING)
        {
            waiting = true;
        }
        else if ((status.transaction != CANFD_MASTER_ACKED) || (status.result != MODE_MOTOR_RESULT_OK) ||
                 (status.last_ack_state != expected_state))
        {
            abort_mode_locked();
            return false;
        }
    }
    return !waiting;
}

static void query_sine_parameter(uint16_t address, app_mode_phase_t phase, uint32_t now)
{
    for (uint8_t side = 0U; side < MODE_CONTROL_SIDE_COUNT; ++side)
    {
        const uint8_t node = s_mode_nodes[side];
        bsp_canfd_frame_t frame;
        canfd_master_node_status_t status;

        if (!CANFD_MasterBuildMotorFloatRead(node, address, &frame) ||
            !CANFD_MasterSubmit(&frame, false, 0U, now) || !CANFD_MasterGetNode(node, &status))
        {
            abort_mode_locked();
            return;
        }
        s_mode_sequence[side] = status.last_command_sequence;
    }
    set_mode_phase(phase, now);
}

static bool read_sine_parameter(uint16_t address, float values[MODE_CONTROL_SIDE_COUNT])
{
    for (uint8_t side = 0U; side < MODE_CONTROL_SIDE_COUNT; ++side)
    {
        canfd_master_node_status_t status;

        if (!CANFD_MasterGetNode(s_mode_nodes[side], &status) ||
            (status.last_command != CANFD_CMD_PARAMETER_READ) ||
            (status.last_command_sequence != s_mode_sequence[side]))
        {
            abort_mode_locked();
            return false;
        }
        if (status.transaction == CANFD_MASTER_WAITING)
        {
            return false;
        }
        if ((status.transaction != CANFD_MASTER_ACKED) || !status.parameter_valid ||
            (status.result != MODE_MOTOR_RESULT_OK) || (status.parameter_id != address) ||
            (status.parameter_type != CANFD_PARAMETER_FLOAT32) || (status.parameter_length != sizeof(float)))
        {
            abort_mode_locked();
            return false;
        }
        (void)memcpy(&values[side], status.parameter_value, sizeof(values[side]));
        if (!isfinite(values[side]))
        {
            abort_mode_locked();
            return false;
        }
    }
    return true;
}

static void service_sine_preparation(uint32_t now)
{
    mode_control_input_t input;
    if (!read_sine_parameter(MODE_MOTOR_GEAR_RATIO_REGISTER, s_sine_motor_ratio) ||
        (mode_input(now, MODE_MOTOR_STATE_DISABLED, &input) != MB_MODE_STOP_NONE) || !bsp_canfd_is_tx_idle(BSP_CANFD_INSTANCE_ID))
    {
        return;
    }

    for (uint8_t side = 0U; side < MODE_CONTROL_SIDE_COUNT; ++side)
    {
        if ((s_sine_motor_ratio[side] < MODE_MIN_GEAR_RATIO) ||
            (s_sine_motor_ratio[side] > MODE_MAX_NATIVE_GEAR_RATIO))
        {
            abort_mode_locked();
            return;
        }
    }
    for (uint8_t side = 0U; side < MODE_CONTROL_SIDE_COUNT; ++side)
    {
        const float direction = (s_mode_joint[side].joint_per_rotor < 0.0F) ? -1.0F : 1.0F;
        s_mode_joint[side].joint_per_rotor = direction / s_sine_motor_ratio[side];
        s_sine_reference.radians_per_joint_deg[side] = direction * MODE_DEG_TO_RAD;
        s_sine_reference.center_rad[side] = 0.0F;
    }
    s_sine_reference.valid = true;
    send_mode_action(now, MODE_MOTOR_ENABLE, MODE_MOTOR_ENABLE_MIT, APP_MODE_WAIT_ENABLE);
}

static void publish_mode_input(const mode_control_input_t *input, uint32_t now)
{
    s_mode_input_registers = *input;
    s_mode_config_registers = s_mode_config;
    s_mode_input_generation = s_mode_generation;
    s_mode_input_published_ms = now;
    s_mode_input_registers_valid = true;
}

static void service_mode(uint32_t now)
{
    mode_control_input_t input;
    uint32_t elapsed = now - s_mode_phase_started;
    if (s_mode_phase == APP_MODE_DRAINING)
    {
        if (elapsed >= MODE_DRAIN_TIMEOUT_MS)
        {
            abort_mode_locked();
        }
        else if (bsp_canfd_is_tx_idle(BSP_CANFD_INSTANCE_ID) && !motors_busy())
        {
            send_mode_action(now, MODE_MOTOR_DISABLE, 0U, APP_MODE_WAIT_DISABLED);
        }
        return;
    }
    if ((s_mode_phase != APP_MODE_RUNNING) && (elapsed >= MODE_ACTION_TIMEOUT_MS))
    {
        abort_mode_locked();
        return;
    }
    if (s_mode_phase == APP_MODE_WAIT_DISABLED)
    {
        if (mode_action_complete(MODE_MOTOR_STATE_DISABLED) &&
            (mode_input(now, MODE_MOTOR_STATE_DISABLED, &input) == MB_MODE_STOP_NONE) && bsp_canfd_is_tx_idle(BSP_CANFD_INSTANCE_ID))
        {
            if (s_mode_config.mode == MODE_SINE_TEST)
            {
                query_sine_parameter(MODE_MOTOR_GEAR_RATIO_REGISTER, APP_MODE_WAIT_SINE_RATIO, now);
            }
            else
            {
                send_mode_action(now, MODE_MOTOR_ENABLE, MODE_MOTOR_ENABLE_MIT, APP_MODE_WAIT_ENABLE);
            }
        }
        return;
    }
    if (s_mode_phase == APP_MODE_WAIT_SINE_RATIO)
    {
        service_sine_preparation(now);
        return;
    }
    if (s_mode_phase == APP_MODE_WAIT_ENABLE)
    {
        if (mode_action_complete(MODE_MOTOR_STATE_IDLE) &&
            (mode_input(now, MODE_MOTOR_STATE_IDLE, &input) == MB_MODE_STOP_NONE) &&
            bsp_canfd_is_tx_idle(BSP_CANFD_INSTANCE_ID))
        {
            set_mode_phase(APP_MODE_RUNNING, now);
            publish_mode_input(&input, now);
        }
        return;
    }
    service_mode_outputs(now);
}

bool CANFD_AppGetModeSnapshot(mode_control_config_t *config, mode_control_input_t *input,
                              uint32_t *generation)
{
    bool accepted = false;
    if ((config == NULL) || (input == NULL) || (generation == NULL) || !lock_protocol())
    {
        return false;
    }
    if ((s_mode_phase == APP_MODE_RUNNING) && mode_service_allowed())
    {
        const mb_mode_stop_reason_t issue = mode_input(now_ms(), MODE_MOTOR_STATE_IDLE, input);
        if (issue == MB_MODE_STOP_NONE)
        {
            *config = s_mode_config;
            *generation = s_mode_generation;
            accepted = true;
        }
        else
        {
            abort_mode_for_reason(issue);
        }
    }
    (void)xSemaphoreGive(s_protocol_mutex);
    return accepted;
}

bool ModeRegisters_Read(mode_control_config_t *config, mode_control_input_t *input, uint32_t *generation)
{
    bool valid;
    if ((config == NULL) || (input == NULL) || (generation == NULL) || !lock_protocol())
    {
        return false;
    }

    valid = s_mode_input_registers_valid && (s_mode_phase == APP_MODE_RUNNING) &&
            (s_mode_config.mode != MODE_MANUAL_MIT) &&
            (s_mode_input_generation == s_mode_generation) && mode_service_allowed() &&
            ((uint32_t)(now_ms() - s_mode_input_published_ms) < MODE_CONTROL_MAX_AGE_MS);
    if (valid)
    {
        *config = s_mode_config_registers;
        *input = s_mode_input_registers;
        *generation = s_mode_input_generation;
    }
    (void)xSemaphoreGive(s_protocol_mutex);
    return valid;
}

void ModeRegisters_Abort(uint32_t generation)
{
    CANFD_AppAbortMode(generation);
}

void CANFD_AppAbortMode(uint32_t generation)
{
    if (!lock_protocol())
    {
        return;
    }
    if ((s_mode_phase != APP_MODE_IDLE) && (generation == s_mode_generation))
    {
        abort_mode_locked();
    }
    (void)xSemaphoreGive(s_protocol_mutex);
}

static bool gait_pair_allowed(const mode_command_registers_t commands[MODE_CONTROL_SIDE_COUNT],
                              const mode_control_input_t *input, uint32_t now)
{
    const float left = S2_LOCAL_LEFT_JOINT_DIRECTION * commands[0].torque_nm;
    const float right = S2_LOCAL_RIGHT_JOINT_DIRECTION * commands[1].torque_nm;
    if (!s_gait_imu_valid || ((uint32_t)(now - s_gait_imu.sample_ms) >= 60U) ||
        !isfinite(left) || !isfinite(right) || (left == 0.0F) || (left != -right) ||
        (fabsf(left) > S2_GAIT_ASSIST_PEAK_NM))
    {
        return false;
    }
    const uint8_t flexion_side = (left < 0.0F) ? 0U : 1U;
    return GaitAssist_AllowsPair(&s_gait_last_result, input, flexion_side, now);
}

static bool send_mode_outputs(const mode_command_registers_t commands[MODE_CONTROL_SIDE_COUNT],
                              const mode_control_input_t *input, uint32_t now)
{
    static const mode_command_registers_t neutral = {0};
    bsp_canfd_frame_t frames[MODE_CONTROL_SIDE_COUNT];
    const bool velocity_test = s_mode_config.mode == MODE_VELOCITY_TEST;
    const bool paired_test = s_mode_config.mode == MODE_GAIT_ASSIST;
    const bool paired_allowed = paired_test && gait_pair_allowed(commands, input, now);
    const float torque_limit = velocity_test ? ModeVelocityTest_TorqueLimit(&s_mode_config) : 0.0F;
    for (uint8_t side = 0U; side < MODE_CONTROL_SIDE_COUNT; ++side)
    {
        mode_command_registers_t command = s_standing_can_check ? neutral : commands[side];
        if (velocity_test)
        {
            /* A reversal, overspeed or stale sample ends this pulse even between control updates. */
            const bool fresh = (uint32_t)(now - input->received_ms[side]) <= MODE_VELOCITY_TEST_MAX_FEEDBACK_AGE_MS;
            const float assist_nm = fresh ? ModeVelocityTest_AssistTorque(input->velocity_rpm[side],
                command.torque_nm, torque_limit) : 0.0F;
            const float direction = (side == 0U) ? S2_LOCAL_LEFT_JOINT_DIRECTION : S2_LOCAL_RIGHT_JOINT_DIRECTION;
            s_velocity_assist_cutoff[side] = (command.torque_nm < 0.0F) &&
                                            (s_velocity_assist_cutoff[side] || (assist_nm == 0.0F));
            command = neutral;
            if (!s_velocity_assist_cutoff[side] && (assist_nm < 0.0F))
            {
                command.torque_nm = direction * assist_nm;
            }
        }
        if (paired_test)
        {
            command = neutral;
            if (paired_allowed && !s_standing_can_check)
            {
                command.torque_nm = commands[side].torque_nm;
            }
        }
        if (!CANFD_MasterBuildMIT(s_mode_nodes[side], command.torque_nm, command.position_rad,
                                  command.velocity_rad_s, command.kp, command.kd, &frames[side]))
        {
            return false;
        }
    }
    return CANFD_MasterSubmit(&frames[0], false, 0U, now) &&
           CANFD_MasterSubmit(&frames[1], false, 0U, now);
}

static void service_manual_mit(const mode_control_input_t *input, uint32_t now)
{
    int32_t torque_mnm[MODE_CONTROL_SIDE_COUNT];
    mode_command_registers_t commands[MODE_CONTROL_SIDE_COUNT] = {0};

    MB_GetManualMitMnm(torque_mnm);
    if (torque_mnm[0] != 0)
    {
        commands[0].torque_nm = S2_LOCAL_LEFT_JOINT_DIRECTION * (float)torque_mnm[0] / MODE_MILLI_PER_UNIT;
    }
    if (torque_mnm[1] != 0)
    {
        commands[1].torque_nm = S2_LOCAL_RIGHT_JOINT_DIRECTION * (float)torque_mnm[1] / MODE_MILLI_PER_UNIT;
    }
    s_mode_last_tx_ms = now;
    if (!bsp_canfd_is_tx_idle(BSP_CANFD_INSTANCE_ID))
    {
        abort_mode_for_reason(MB_MODE_STOP_TX_BUSY);
    }
    else if (!send_mode_outputs(commands, input, now))
    {
        abort_mode_for_reason(MB_MODE_STOP_TX_SUBMIT);
    }
}

static void service_mode_outputs(uint32_t now)
{
    mode_control_input_t input;
    const bool manual_mit = s_mode_config.mode == MODE_MANUAL_MIT;

    if (!mode_service_allowed())
    {
        abort_mode_for_reason(MB_MODE_STOP_CONTROL_GATE);
        return;
    }
    const mb_mode_stop_reason_t issue = mode_input(now, MODE_MOTOR_STATE_IDLE, &input);
    if (issue != MB_MODE_STOP_NONE)
    {
        abort_mode_for_reason(issue);
        return;
    }
    if (!manual_mit && ((uint32_t)(now - s_mode_last_computed_ms) >= MODE_OUTPUT_TIMEOUT_MS))
    {
        abort_mode_for_reason(MB_MODE_STOP_OUTPUT_TIMEOUT);
        return;
    }
    publish_mode_input(&input, now);

    if ((uint32_t)(now - s_mode_last_tx_ms) < CANFD_TX_TASK_PERIOD_MS)
    {
        return;
    }
    if (manual_mit)
    {
        service_manual_mit(&input, now);
        return;
    }
    if ((s_mode_tx_remaining == 0U) && s_mode_output_pending)
    {
        s_mode_active_output = s_mode_pending_output;
        s_mode_output_pending = false;
        s_mode_tx_remaining = MODE_TX_COPIES_PER_OUTPUT;
    }
    if (s_mode_tx_remaining == 0U)
    {
        return;
    }
    if (((uint32_t)(now - s_mode_active_output.produced_ms) >= MODE_OUTPUT_TIMEOUT_MS) ||
        !bsp_canfd_is_tx_idle(BSP_CANFD_INSTANCE_ID) ||
        !send_mode_outputs(s_mode_active_output.commands, &input, now))
    {
        abort_mode_locked();
        return;
    }
    --s_mode_tx_remaining;
    s_mode_last_tx_ms = now;
}

static bool valid_mode_output(const bsp_canfd_frame_t *frame, uint8_t node)
{
    return (frame->id == MODE_CONTROL_CAN_ID_BASE + node) && !frame->is_extended_id &&
           !frame->is_remote_frame && frame->fd_format && frame->brs_enable &&
           (frame->dlc == MODE_MIT_DLC) && (frame->data_len == MODE_MIT_PAYLOAD_BYTES) &&
           (frame->data[0] == CANFD_CMD_MIT) && (frame->data[1] == MODE_MIT_STREAM_FLAG);
}

static bool valid_command(const mode_command_registers_t *command)
{
    return isfinite(command->torque_nm) && isfinite(command->position_rad) &&
           isfinite(command->velocity_rad_s) && isfinite(command->kp) && isfinite(command->kd) &&
           (command->kp >= 0.0F) && (command->kd >= 0.0F);
}

static bool write_mode_registers(uint32_t generation, uint32_t produced_ms,
                                 const mode_command_registers_t commands[MODE_CONTROL_SIDE_COUNT],
                                 const mode_control_output_t *mode)
{
    bool accepted = false;
    mode_control_input_t input;
    if ((commands == NULL) || !lock_protocol())
    {
        return false;
    }
    const uint32_t now = now_ms();
    if ((s_mode_phase == APP_MODE_RUNNING) && (generation == s_mode_generation) && mode_service_allowed())
    {
        accepted = !s_mode_output_pending &&
                   ((uint32_t)(now - s_mode_last_computed_ms) < MODE_OUTPUT_TIMEOUT_MS) &&
                   ((uint32_t)(now - produced_ms) < MODE_OUTPUT_TIMEOUT_MS) &&
                   (mode_input(now, MODE_MOTOR_STATE_IDLE, &input) == MB_MODE_STOP_NONE) &&
                   valid_command(&commands[0]) && valid_command(&commands[1]);
        if (accepted)
        {
            (void)memcpy(s_mode_pending_output.commands, commands, sizeof(s_mode_pending_output.commands));
            s_mode_pending_output.produced_ms = produced_ms;
            s_mode_last_computed_ms = produced_ms;
            s_mode_output_pending = true;
            MB_RecordCaptureControl(generation, mode);
        }
        else
        {
            abort_mode_locked();
        }
    }
    (void)xSemaphoreGive(s_protocol_mutex);
    return accepted;
}

bool ModeRegisters_Write(uint32_t generation, uint32_t produced_ms,
                         const mode_command_registers_t commands[MODE_CONTROL_SIDE_COUNT])
{
    return write_mode_registers(generation, produced_ms, commands, NULL);
}

bool ModeRegisters_WriteControl(uint32_t generation, const mode_control_output_t *mode,
                                const mode_command_registers_t commands[MODE_CONTROL_SIDE_COUNT])
{
    return (mode != NULL) && write_mode_registers(generation, mode->produced_ms, commands, mode);
}

bool CANFD_AppCommitModeOutput(uint32_t generation, uint32_t produced_ms,
                               const bsp_canfd_frame_t frames[MODE_CONTROL_SIDE_COUNT])
{
    mode_command_registers_t commands[MODE_CONTROL_SIDE_COUNT];
    if (frames != NULL)
    {
        for (uint8_t side = 0U; side < MODE_CONTROL_SIDE_COUNT; side++)
        {
            if (!valid_mode_output(&frames[side], s_mode_nodes[side]))
            {
                CANFD_AppAbortMode(generation);
                return false;
            }
            float values[5];
            (void)memcpy(values, &frames[side].data[4], sizeof(values));
            commands[side] = (mode_command_registers_t){values[0], values[1], values[2], values[3], values[4]};
        }
        return ModeRegisters_Write(generation, produced_ms, commands);
    }
    return false;
}
