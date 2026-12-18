#ifndef MAINBOARD_REGISTERS_H
#define MAINBOARD_REGISTERS_H
#include <stdint.h>
#include <stdbool.h>
#include "bsp_canfd.h"
#include "canfd_protocol.h"
#include "mode_control.h"
#include "gait_phase_model.h"
#define MB_REQUEST_ID 0x601U
#define MB_RESPONSE_ID 0x681U
#define MB_HEARTBEAT_ID 0x602U
#define MB_HEARTBEAT_REPLY_ID 0x682U
#define MB_MIT_LEFT_BASE 0x0030U
#define MB_MIT_RIGHT_BASE 0x003AU
#define MB_MIT_REGISTER_WORDS 10U
#define MB_REG_CONTROL_PHASE 0x0044U
#define MB_FEEDBACK_LEFT_BASE 0x0045U
#define MB_FEEDBACK_RIGHT_BASE 0x0050U
#define MB_FEEDBACK_WORDS 11U
#define MB_REG_CAN_INIT_RESULT 0x005BU
#define MB_REG_CAN_LAST_RX_RESULT 0x005CU
#define MB_REG_CAN_LAST_TX_RESULT 0x005DU
#define MB_REG_CAN_TX_COMPLETE 0x005EU
#define MB_REG_CAN_TX_FAILED 0x005FU
#define MB_REG_CAN_RX_OVERFLOW 0x0060U
#define MB_REG_CAN_IRQ_ERRORS 0x0061U
#define MB_REG_CAN_BUS_OFF 0x0062U
#define MB_REG_CAN_BUS_OFF_RECOVERIES 0x0063U
#define MB_REG_CAN_REQUESTS_REJECTED 0x0064U
#define MB_REG_CORE_CLOCK_HZ 0x0065U
#define MB_REG_CAN_CLOCK_HZ 0x0066U
#define MB_FEEDBACK_DIAG_LEFT_BASE 0x0067U
#define MB_FEEDBACK_DIAG_RIGHT_BASE 0x006EU
#define MB_REG_MODE_GENERATION 0x0075U
#define MB_REG_MODE_CONFIG_LIMIT_MNM 0x0076U
#define MB_REG_MOTOR_LOAD_LEFT_CNM 0x0077U
#define MB_REG_MOTOR_LOAD_RIGHT_CNM 0x0078U
#define MB_REG_MOTOR_LOAD_VALID 0x0079U
#define MB_REG_MOTOR_VERSION_LEFT 0x007AU
#define MB_REG_MOTOR_VERSION_RIGHT 0x007BU
#define MB_SWD_MANUAL_MIT_LEFT 0x007CU
#define MB_SWD_MANUAL_MIT_RIGHT 0x007DU
#define MB_REG_MODE_STOP_REASON 0x007EU
#define MB_REG_MODE_STOP_MS 0x007FU
#define MB_REG_MODE_STOP_LEFT_MRPM 0x0080U
#define MB_REG_MODE_STOP_RIGHT_MRPM 0x0081U
/* SWD-only addresses. Values are IEEE-754 single-precision amperes. */
#define MB_SWD_MOTOR_IQ_LEFT 0x0082U
#define MB_SWD_MOTOR_IQ_RIGHT 0x0083U
#define MB_REG_BMS_SOC_PERCENT 0x0084U
#define MB_REG_BMS_CURRENT_MA 0x0085U
#define MB_REG_BMS_VALID 0x0086U
#define MB_BMS_SOC_VALID (1U << 0U)
#define MB_BMS_CURRENT_VALID (1U << 1U)
typedef enum
{
    MB_MODE_STOP_NONE = 0,
    MB_MODE_STOP_OTHER = 1,
    MB_MODE_STOP_CONTROL_GATE = 2,
    MB_MODE_STOP_FEEDBACK_STALE = 3,
    MB_MODE_STOP_MOTOR_FAULT = 4,
    MB_MODE_STOP_MOTOR_POSITION = 5,
    MB_MODE_STOP_MOTOR_TRANSACTION = 6,
    MB_MODE_STOP_MOTOR_STATE = 7,
    MB_MODE_STOP_JOINT_SPEED = 8,
    MB_MODE_STOP_INPUT = 9,
    MB_MODE_STOP_OUTPUT_TIMEOUT = 10,
    MB_MODE_STOP_TX_BUSY = 11,
    MB_MODE_STOP_TX_SUBMIT = 12,
    MB_MODE_STOP_BUS_OFF = 13
} mb_mode_stop_reason_t;
#define MB_MOTOR_LOAD_LEFT_VALID (1U << 0U)
#define MB_MOTOR_LOAD_RIGHT_VALID (1U << 1U)
#define MB_MONITOR_REGISTER_COUNT (MB_REG_MOTOR_VERSION_RIGHT + 1U)
#define MB_REGISTER_COUNT (MB_REG_BMS_VALID + 1U)
#define MB_REG_POSTURE_VALID 0x0028U
#define MB_REG_POSTURE_CLASS 0x0029U
#define MB_REG_POSTURE_AI_MODE 0x002AU
#define MB_REG_POSTURE_SAMPLE_MS 0x002BU
#define MB_REG_JOINT_ZERO_VALID 0x002CU
#define MB_REG_VIN_MV 0x002DU
#define MB_REG_VIN_ADC_RAW 0x002EU
#define MB_REG_VIN_ADC_STATUS 0x002FU
#define MB_OWNER_LOCAL 0U
#define MB_OWNER_PENDING 1U
#define MB_OWNER_BRAIN 2U
#define MB_OWNER_LOCKED 3U
#define MB_FALLBACK_TORQUE_MNM 0
/* All calls require the application protocol mutex; never call from ISR. */
void MB_Init(void);
bool MB_Receive(const bsp_canfd_frame_t *request, bsp_canfd_frame_t *reply, uint32_t now, bool maintenance);
void MB_Tick(uint32_t now, bool tx_idle);
bool MB_SwdConfigPending(void);
typedef enum
{
    MB_SWD_MOTOR_IQ_OK = 0,
    MB_SWD_MOTOR_IQ_REJECTED = 3,
    MB_SWD_MOTOR_IQ_BUSY = 4,
    MB_SWD_MOTOR_IQ_CAN_ERROR = 5,
    MB_SWD_MOTOR_IQ_PENDING = 6
} mb_swd_motor_iq_result_t;

typedef struct
{
    uint32_t id;
    uint32_t value;
    uint8_t side;
    bool write;
} mb_swd_motor_iq_request_t;

typedef mb_swd_motor_iq_result_t (*mb_swd_motor_iq_handler_t)(
    const mb_swd_motor_iq_request_t *request, uint32_t now, uint32_t *readback);

bool MB_ServiceSwdConfig(bool maintenance, uint32_t now, mb_swd_motor_iq_handler_t motor_iq);
void MB_SetManualMitLimit(uint32_t limit_mnm);
void MB_GetManualMitMnm(int32_t torque[MODE_CONTROL_SIDE_COUNT]);
uint32_t MB_Owner(void);
bool MB_LocalEnabled(void);
bool MB_StopRequired(void);
void MB_StopAccepted(void);
bool MB_FallbackPending(void);
void MB_FallbackAccepted(void);
void MB_LocalModeSelected(void);
void MB_RequestStop(void);
/* Panel exit resumes disable-only standby once the stop has drained. */
void MB_RequestPanelStandby(void);
void MB_SetStatus(uint16_t address, uint32_t value);
void MB_RecordMit(uint16_t base, const bsp_canfd_frame_t *frame, uint32_t now);
void MB_RecordMotorFeedback(uint16_t base, const canfd_master_node_status_t *status, float joint_deg, uint32_t now);
void MB_SetBmsTelemetry(bool soc_valid, uint8_t percent, bool current_valid, int16_t current_ma);
void MB_PublishMonitor(uint32_t now);
void MB_RecordCaptureControl(uint32_t generation, const mode_control_output_t *mode);
void MB_PublishCapture(uint32_t now);
void MB_PublishGait(uint32_t generation, const gait_phase_result_t *result);
#endif
