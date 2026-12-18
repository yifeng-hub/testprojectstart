#include "mainboard_control.h"
#include "mainboard_registers.h"
#include "canfd_protocol.h"
#include "canfd_tx_task.h"
#include <stdint.h>
#include <stdbool.h>
#include <string.h>
#define CONTROL_NODE_COUNT 2U
#define DISCOVERY_PERIOD_MS 500U
#define STANDBY_FEEDBACK_PERIOD_MS 40U
#define STANDBY_FEEDBACK_REFRESH_AGE_MS 15U
#define DISABLE_ACK_LIMIT_MS 210U
#define ONLINE_MAX_AGE_MS 100U
#define STATE_DISABLED 2U
#define STATE_FAULT 8U
#define ACTION_DISABLE 0U
#define STATUS_LEFT_STAGE 28U
#define STATUS_LEFT_ERROR 30U
#define STATUS_LEFT_MOTOR 36U
#define STATUS_LEFT_RESULT 38U

typedef enum
{
    CONTROL_IDLE = 0,
    CONTROL_WAIT_ONLINE = 1,
    CONTROL_WAIT_DISABLE = 2,
    CONTROL_DISABLED = 4,
    CONTROL_FAILED = 5
} control_stage_t;
typedef enum
{
    CONTROL_OK = 0,
    CONTROL_OFFLINE = 1,
    CONTROL_BUSY = 3,
    CONTROL_SUBMIT = 4,
    CONTROL_NACK = 5,
    CONTROL_TIMEOUT = 6,
    CONTROL_STATE = 7,
    CONTROL_INTERRUPTED = 8
} control_error_t;
typedef struct
{
    uint8_t node;
    control_stage_t stage;
    control_error_t error;
    uint16_t sequence;
    uint32_t started;
    uint32_t last_probe;
    uint32_t last_feedback;
    bool has_probed;
    bool feedback_requested;
} control_node_t;
static control_node_t s_control[CONTROL_NODE_COUNT];
static bool s_episode;

bool MB_ControlOwnsTransaction(uint8_t node, uint16_t sequence)
{
    uint8_t index;
    for (index = 0U; index < CONTROL_NODE_COUNT; index++)
    {
        if ((s_control[index].node == node) && (s_control[index].sequence == sequence) &&
            (s_control[index].stage == CONTROL_WAIT_DISABLE))
        {
            return true;
        }
    }
    return false;
}
void MB_ControlInit(void)
{
    memset(s_control, 0, sizeof(s_control));
    s_control[0].node = CANFD_TX_MOTOR_NODE_LEFT;
    s_control[1].node = CANFD_TX_MOTOR_NODE_RIGHT;
    s_episode = false;
}

void MB_ControlResumeStandby(void)
{
    MB_ControlInit();
    s_episode = true;
}
static void cancel_node(control_node_t *control)
{
    CANFD_MasterStopCycle(control->node);
    if (MB_ControlOwnsTransaction(control->node, control->sequence))
    {
        (void)CANFD_MasterCancelTransaction(control->node, control->sequence);
    }
}
void MB_ControlSuspend(void)
{
    uint8_t index;
    for (index = 0U; index < CONTROL_NODE_COUNT; index++)
    {
        cancel_node(&s_control[index]);
        s_control[index].stage = CONTROL_IDLE;
        s_control[index].error = CONTROL_OK;
        MB_SetStatus((uint16_t)(STATUS_LEFT_STAGE + index), (uint32_t)CONTROL_IDLE);
        MB_SetStatus((uint16_t)(STATUS_LEFT_ERROR + index), (uint32_t)CONTROL_OK);
    }
    s_episode = false;
}
bool MB_ControlOwnsMotors(void)
{
    return s_episode;
}
static void fail_node(control_node_t *control, control_error_t error)
{
    cancel_node(control);
    control->stage = CONTROL_FAILED;
    control->error = error;
}
static void start_disable(control_node_t *control, const canfd_master_node_status_t *status, uint32_t now)
{
    bsp_canfd_frame_t frame;
    canfd_master_node_status_t submitted;
    if (status->transaction == CANFD_MASTER_WAITING)
    {
        fail_node(control, CONTROL_BUSY);
        return;
    }
    if (!CANFD_MasterBuildAction(control->node, ACTION_DISABLE, 0U, &frame) ||
        !CANFD_MasterSubmit(&frame, false, 0U, now))
    {
        fail_node(control, CONTROL_SUBMIT);
        return;
    }
    (void)CANFD_MasterGetNode(control->node, &submitted);
    control->sequence = submitted.last_command_sequence;
    control->stage = CONTROL_WAIT_DISABLE;
    control->started = now;
    control->last_probe = now;
    control->last_feedback = now;
    control->feedback_requested = false;
    control->has_probed = true;
    control->error = CONTROL_OK;
}
static void finish_disable(control_node_t *control, const canfd_master_node_status_t *status, uint32_t now)
{
    if ((status->last_command_sequence != control->sequence) || (status->last_command != CANFD_CMD_ACTION))
    {
        fail_node(control, CONTROL_INTERRUPTED);
        return;
    }
    if ((status->transaction == CANFD_MASTER_TIMED_OUT) ||
        ((uint32_t)(now - control->started) >= DISABLE_ACK_LIMIT_MS))
    {
        cancel_node(control);
        control->stage = CONTROL_WAIT_ONLINE;
        control->error = CONTROL_TIMEOUT;
        return;
    }
    if (status->transaction == CANFD_MASTER_WAITING)
    {
        return;
    }
    if ((status->transaction != CANFD_MASTER_ACKED) || (status->result != 0U))
    {
        fail_node(control, CONTROL_NACK);
        return;
    }
    /* Disable also succeeds in the fault state, with faults left latched. */
    if ((status->last_ack_state != STATE_DISABLED) && (status->last_ack_state != STATE_FAULT))
    {
        fail_node(control, CONTROL_STATE);
        return;
    }
    control->stage = CONTROL_DISABLED;
    control->error = CONTROL_OK;
}
static void query_standby_feedback(control_node_t *control, uint32_t now)
{
    if (((uint32_t)(now - control->last_feedback) >= STANDBY_FEEDBACK_PERIOD_MS) &&
        CANFD_MasterRequestFeedback(control->node))
    {
        control->last_feedback = now;
        control->feedback_requested = true;
    }
}

static void service_node(control_node_t *control, const canfd_master_node_status_t *status, uint32_t now)
{
    if (control->stage == CONTROL_FAILED)
    {
        return;
    }
    if (control->stage == CONTROL_WAIT_DISABLE)
    {
        finish_disable(control, status, now);
        return;
    }
    if ((control->stage == CONTROL_DISABLED) && status->fast_valid &&
        ((uint32_t)(now - status->fast_received_ms) < ONLINE_MAX_AGE_MS) &&
        ((status->fast_motor_state == STATE_DISABLED) || (status->fast_motor_state == STATE_FAULT)))
    {
        /* The motor sends feedback for 100 ms after a request. Keep this window
         * open with a read-only query once the disable handshake has completed. */
        if ((control->feedback_requested || CANFD_MasterFeedbackQueryUnsupported(control->node)) &&
            (status->fast_motor_state == STATE_DISABLED) &&
            (status->faults == 0U) &&
            ((uint32_t)(now - status->fast_received_ms) >= STANDBY_FEEDBACK_REFRESH_AGE_MS))
        {
            /* Older motor firmware does not reopen feedback on a read. Refresh
             * the window only for a node already confirmed disabled and healthy. */
            start_disable(control, status, now);
            return;
        }
        query_standby_feedback(control, now);
        return;
    }
    if ((control->stage == CONTROL_DISABLED) && status->fast_valid &&
        (status->fast_motor_state == STATE_FAULT))
    {
        query_standby_feedback(control, now);
        return;
    }
    if (control->has_probed && ((uint32_t)(now - control->last_probe) < DISCOVERY_PERIOD_MS))
    {
        if (!status->fast_valid || ((uint32_t)(now - status->fast_received_ms) >= ONLINE_MAX_AGE_MS))
        {
            control->stage = CONTROL_WAIT_ONLINE;
            control->error = CONTROL_OFFLINE;
        }
        return;
    }
    /* Only disable is ever submitted: no enable, fault clear, or motion cycle. */
    start_disable(control, status, now);
}
static void publish_node(uint8_t index, const canfd_master_node_status_t *status)
{
    MB_SetStatus((uint16_t)(STATUS_LEFT_STAGE + index), (uint32_t)s_control[index].stage);
    MB_SetStatus((uint16_t)(STATUS_LEFT_ERROR + index), (uint32_t)s_control[index].error);
    MB_SetStatus((uint16_t)(STATUS_LEFT_MOTOR + index), status->fast_valid ? status->motor_state : UINT8_MAX);
    MB_SetStatus((uint16_t)(STATUS_LEFT_RESULT + index), status->result);
}
static void service_standby(uint32_t now)
{
    for (uint8_t index = 0U; index < CONTROL_NODE_COUNT; index++)
    {
        canfd_master_node_status_t status;
        if (CANFD_MasterGetNode(s_control[index].node, &status))
        {
            service_node(&s_control[index], &status, now);
            publish_node(index, &status);
        }
    }
}

void MB_ServiceLockedStandby(uint32_t now)
{
    if ((MB_Owner() != MB_OWNER_LOCKED) || MB_StopRequired())
    {
        return;
    }
    if (!s_episode)
    {
        MB_ControlResumeStandby();
    }
    service_standby(now);
}

void MB_ServiceControl(uint32_t now)
{
    if (!MB_LocalEnabled())
    {
        CANFD_MasterStopCycle(0U);
        MB_ControlSuspend();
        return;
    }
    if (MB_FallbackPending())
    {
        MB_ControlSuspend();
        MB_ControlResumeStandby();
        CANFD_MasterStopCycle(0U);
        MB_FallbackAccepted();
    }
    if (!s_episode)
    {
        return;
    }
    service_standby(now);
}
