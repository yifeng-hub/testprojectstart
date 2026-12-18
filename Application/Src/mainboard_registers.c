#include "mainboard_registers.h"
#include "local_mode_config.h"
#include <stdint.h>
#include <stdbool.h>
#include <stddef.h>
#include <string.h>
#if defined(__ARMCC_VERSION)
#include "cmsis_compiler.h"
#endif
#define MB_PROTOCOL_VERSION 1U
#define MB_OP_READ 1U
#define MB_OP_WRITE 2U
#define MB_CONFIG_LOCAL 32U
#define MB_CONFIG_BRAIN 33U
#define MB_CONFIG_TIMEOUT 34U
#define MB_CONFIG_RESET 35U
#define MB_TIMEOUT_MIN 100U
#define MB_TIMEOUT_MAX 5000U
#define MB_TIMEOUT_DEFAULT 500U
enum
{
    MB_RESULT_OK = 0U,
    MB_RESULT_OPERATION = 1U,
    MB_RESULT_ADDRESS = 2U,
    MB_RESULT_REJECTED = 3U,
    MB_RESULT_MAINTENANCE = 4U,
    SWD_CONFIG_MAGIC = 0x53324346U,
    SWD_CONFIG_ABI_VERSION = 2U,
    SWD_MANUAL_MIT_LEASE_MS = 500U
};

typedef struct
{
    uint32_t magic;
    uint32_t abi;
    uint32_t request;
    uint32_t operation;
    uint32_t address;
    uint32_t value;
    uint32_t reply;
    uint32_t result;
    uint32_t readback;
    int32_t manual_mit_mnm[MODE_CONTROL_SIDE_COUNT];
    uint32_t manual_heartbeat;
} swd_config_mailbox_t;

#if defined(__ARMCC_VERSION)
__attribute__((section(".bss.s2_swd_config"), aligned(4), used))
#endif
static volatile swd_config_mailbox_t s_swd_config;
_Static_assert(sizeof(swd_config_mailbox_t) == 48U, "SWD configuration mailbox ABI");
_Static_assert(offsetof(swd_config_mailbox_t, request) == 8U, "SWD request offset");
_Static_assert(offsetof(swd_config_mailbox_t, reply) == 24U, "SWD reply offset");
_Static_assert(offsetof(swd_config_mailbox_t, manual_mit_mnm) == 36U, "SWD manual MIT offset");
_Static_assert(offsetof(swd_config_mailbox_t, manual_heartbeat) == 44U, "SWD manual MIT heartbeat offset");
static uint32_t s_manual_limit_mnm;
static uint32_t s_manual_last_heartbeat;
static uint32_t s_manual_heartbeat_ms;
static bool s_manual_link_alive;

static void clear_manual_mit(void)
{
    s_swd_config.manual_mit_mnm[0] = 0;
    s_swd_config.manual_mit_mnm[1] = 0;
    s_manual_link_alive = false;
}

void MB_SetManualMitLimit(uint32_t limit_mnm)
{
    s_manual_limit_mnm = limit_mnm;
    s_manual_last_heartbeat = s_swd_config.manual_heartbeat;
    clear_manual_mit();
}

void MB_GetManualMitMnm(int32_t torque[MODE_CONTROL_SIDE_COUNT])
{
    torque[0] = s_swd_config.manual_mit_mnm[0];
    torque[1] = s_swd_config.manual_mit_mnm[1];
}

static void service_manual_mit_lease(uint32_t now)
{
    if (s_manual_limit_mnm == 0U)
    {
        return;
    }
    const uint32_t heartbeat = s_swd_config.manual_heartbeat;
    if (heartbeat != s_manual_last_heartbeat)
    {
        s_manual_last_heartbeat = heartbeat;
        s_manual_heartbeat_ms = now;
        s_manual_link_alive = true;
    }
    else if ((uint32_t)(now - s_manual_heartbeat_ms) >= SWD_MANUAL_MIT_LEASE_MS)
    {
        clear_manual_mit();
    }
}

enum
{
    MONITOR_MAGIC = 0x53325357U,
    BMS_MONITOR_MAGIC = 0x5332424DU,
    MONITOR_ABI_VERSION = 2U,
    MONITOR_HEADER_WORDS = 4U,
    MONITOR_BANK_WORDS = 126U,
    MONITOR_PERIOD_MS = 20U
};

static volatile uint32_t s_registers[MB_REGISTER_COUNT];
#if defined(__ARMCC_VERSION)
__attribute__((section(".bss.s2_swd_registers"), aligned(4), used))
#endif
static volatile uint32_t s_monitor[MONITOR_HEADER_WORDS + 2U * MONITOR_BANK_WORDS];
_Static_assert(sizeof(s_monitor) == 0x400U, "SWD monitor must match the reserved SRAM");

typedef struct
{
    uint32_t magic;
    uint32_t generation;
    uint32_t soc_percent;
    uint32_t current_ma;
    uint32_t valid;
    uint32_t generation_end;
} bms_monitor_t;

#if defined(__ARMCC_VERSION)
__attribute__((section(".bss.s2_swd_bms"), aligned(4), used))
#endif
static volatile bms_monitor_t s_bms_monitor;
_Static_assert(sizeof(s_bms_monitor) == 24U, "SWD BMS snapshot ABI");
_Static_assert(MB_MONITOR_REGISTER_COUNT <= MONITOR_BANK_WORDS - 2U, "SWD register count exceeds bank capacity");

enum
{
    CAPTURE_MAGIC = 0x53324341U,
    CAPTURE_ABI_VERSION = 1U,
    CAPTURE_OBSERVATIONS = 128U,
    CAPTURE_MIT_FRAMES = 256U,
    CAPTURE_MIT_WORDS = 6U,
    CAPTURE_AXES = 3U,
    CAPTURE_IMU_MAX_AGE_MS = 60U,
    CAPTURE_MOTOR_VALID_LEFT = (1U << 0U),
    CAPTURE_MOTOR_VALID_RIGHT = (1U << 1U),
    CAPTURE_LOAD_VALID_LEFT = (1U << 2U),
    CAPTURE_LOAD_VALID_RIGHT = (1U << 3U),
    CAPTURE_IMU_VALID = (1U << 4U),
    CAPTURE_POSTURE_VALID = (1U << 5U),
    CAPTURE_ZERO_VALID = (1U << 6U),
    CAPTURE_CONTROL_VALID = (1U << 7U),
    CAPTURE_BUS_OFF = (1U << 8U),
    CAPTURE_REG_MODE = 2U,
    CAPTURE_REG_GEAR = 3U,
    CAPTURE_REG_MODE_FLAGS = 7U,
    CAPTURE_REG_IMU_VALID = 11U,
    CAPTURE_REG_IMU_MS = 12U,
    CAPTURE_REG_ACCEL = 13U,
    CAPTURE_REG_GYRO = 16U,
    CAPTURE_MODE_SELECTED = (1U << 0U),
    CAPTURE_GEAR_VALID = (1U << 1U),
    CAPTURE_MODE_RUNNING = 4U,
    CAPTURE_VIN_VALID = 1U
};

typedef struct
{
    uint32_t received_ms;
    uint32_t feedback_sequence;
    uint32_t state;
    uint32_t joint_deg_bits;
    uint32_t rotor_mrpm;
    uint32_t current_ca;
    uint32_t load_cnm;
    uint32_t faults;
} capture_motor_t;

typedef struct
{
    uint32_t first;
    uint32_t time_ms;
    uint32_t flags;
    uint32_t mode;
    uint32_t gear;
    uint32_t phase;
    uint32_t posture;
    uint32_t generation;
    uint32_t control_ms;
    uint32_t envelope_bits;
    uint32_t torque_bits[MODE_CONTROL_SIDE_COUNT];
    uint32_t filtered_rpm_bits[MODE_CONTROL_SIDE_COUNT];
    uint32_t imu_ms;
    uint32_t accel_mg[CAPTURE_AXES];
    uint32_t gyro_mdps[CAPTURE_AXES];
    capture_motor_t motor[MODE_CONTROL_SIDE_COUNT];
    uint32_t vin_mv;
    uint32_t owner;
    uint32_t last;
} capture_observation_t;

typedef struct
{
    uint32_t first;
    uint32_t time_ms;
    uint32_t can_id;
    uint32_t payload[CAPTURE_MIT_WORDS];
    uint32_t last;
} capture_mit_t;

typedef struct
{
    uint32_t magic;
    uint32_t version;
    uint32_t header_bytes;
    uint32_t observation_bytes;
    uint32_t observation_capacity;
    uint32_t mit_bytes;
    uint32_t mit_capacity;
    uint32_t period_ms;
    uint32_t observation_head;
    uint32_t mit_head;
    int32_t left_joint_direction;
    int32_t right_joint_direction;
    uint32_t reserved[4];
    capture_observation_t observation[CAPTURE_OBSERVATIONS];
    capture_mit_t mit[CAPTURE_MIT_FRAMES];
} capture_buffer_t;

#if defined(__ARMCC_VERSION)
__attribute__((section(".bss.s2_swd_capture"), aligned(4), used))
#endif
static volatile capture_buffer_t s_capture;
enum { GAIT_SWD_MAGIC = 0x53324750U, GAIT_SWD_VERSION = 1U, GAIT_SWD_WORDS = 16U };
typedef struct
{
    uint32_t magic;
    uint32_t version;
    uint32_t words;
    uint32_t first;
    uint32_t generation;
    uint32_t time_ms;
    uint32_t state;
    uint32_t history_count;
    uint32_t walking;
    uint32_t phase[GAIT_PHASE_COUNT];
    uint32_t reserved[2];
    uint32_t last;
} gait_swd_t;
#if defined(__ARMCC_VERSION)
__attribute__((section(".bss.s2_swd_gait"), aligned(4), used))
#endif
static volatile gait_swd_t s_gait;
_Static_assert(sizeof(gait_swd_t) == (GAIT_SWD_WORDS * sizeof(uint32_t)), "Gait SWD ABI");
static mode_control_output_t s_capture_control;
static uint32_t s_capture_control_generation;
static uint32_t s_capture_last_ms;

_Static_assert(sizeof(float) == sizeof(uint32_t), "Capture uses binary32");
_Static_assert(offsetof(capture_buffer_t, observation) == 64U, "Capture header ABI");
_Static_assert(sizeof(capture_observation_t) == 160U, "Observation ABI");
_Static_assert(sizeof(capture_mit_t) == 40U, "MIT capture ABI");
_Static_assert(sizeof(capture_buffer_t) == 0x7840U, "Capture SRAM size");

static void capture_barrier(void)
{
#if defined(__ARMCC_VERSION)
    __DMB();
#endif
}

static void capture_init(void)
{
    s_capture.magic = 0U;
    s_capture.version = CAPTURE_ABI_VERSION;
    s_capture.header_bytes = (uint32_t)offsetof(capture_buffer_t, observation);
    s_capture.observation_bytes = (uint32_t)sizeof(capture_observation_t);
    s_capture.observation_capacity = CAPTURE_OBSERVATIONS;
    s_capture.mit_bytes = (uint32_t)sizeof(capture_mit_t);
    s_capture.mit_capacity = CAPTURE_MIT_FRAMES;
    s_capture.period_ms = MODE_CONTROL_PERIOD_MS;
    s_capture.observation_head = 0U;
    s_capture.mit_head = 0U;
    s_capture.left_joint_direction = (int32_t)S2_LOCAL_LEFT_JOINT_DIRECTION;
    s_capture.right_joint_direction = (int32_t)S2_LOCAL_RIGHT_JOINT_DIRECTION;
    s_capture_control.valid = false;
    s_capture_last_ms = 0U;
    capture_barrier();
    s_capture.magic = CAPTURE_MAGIC;
}

static void capture_begin(volatile uint32_t *first, volatile uint32_t *last, uint32_t sequence)
{
    *first = ~sequence;
    *last = ~sequence;
    capture_barrier();
}

static void capture_commit(volatile uint32_t *first, volatile uint32_t *last,
                           volatile uint32_t *head, uint32_t sequence)
{
    capture_barrier();
    *last = sequence;
    *first = sequence;
    capture_barrier();
    *head = sequence;
}

static uint32_t capture_float_bits(float value)
{
    uint32_t bits;
    (void)memcpy(&bits, &value, sizeof(bits));
    return bits;
}

void MB_PublishGait(uint32_t generation, const gait_phase_result_t *result)
{
    uint32_t sequence = s_gait.first + 2U;
    if (sequence == 0U)
    {
        sequence = 2U;
    }
    capture_begin(&s_gait.first, &s_gait.last, sequence);
    s_gait.generation = generation;
    s_gait.time_ms = result->time_ms;
    s_gait.state = (uint32_t)result->state;
    s_gait.history_count = result->history_count;
    s_gait.walking = capture_float_bits(result->walking);
    for (uint8_t i = 0U; i < GAIT_PHASE_COUNT; ++i)
    {
        s_gait.phase[i] = capture_float_bits(result->phase[i]);
    }
    capture_barrier();
    s_gait.last = sequence;
    s_gait.first = sequence;
}
static uint32_t s_monitor_last_ms;
static uint32_t s_last_heartbeat;
static uint32_t s_owner;
static bool s_stop_required;
static bool s_panel_standby;
static bool s_fallback_pending;
static bool s_startup_wait;
static uint32_t get_u32(const uint8_t *data)
{
    return (uint32_t)data[0] | ((uint32_t)data[1] << 8U) |
           ((uint32_t)data[2] << 16U) | ((uint32_t)data[3] << 24U);
}
static void put_u32(uint8_t *data, uint32_t value)
{
    data[0] = (uint8_t)value;
    data[1] = (uint8_t)(value >> 8U);
    data[2] = (uint8_t)(value >> 16U);
    data[3] = (uint8_t)(value >> 24U);
}
void MB_Init(void)
{
    const gait_phase_result_t off = {0};
    s_gait.magic = 0U;
    s_gait.version = GAIT_SWD_VERSION;
    s_gait.words = GAIT_SWD_WORDS;
    s_gait.first = 0U;
    MB_PublishGait(0U, &off);
    capture_barrier();
    s_gait.magic = GAIT_SWD_MAGIC;
    s_monitor[0] = 0U;
    s_monitor[3] = 0U;
    s_bms_monitor.magic = 0U;
    s_monitor_last_ms = 0U;
    for (uint16_t address = 0U; address < MB_REGISTER_COUNT; address++)
    {
        s_registers[address] = 0U;
    }
    s_registers[0] = MB_PROTOCOL_VERSION;
    s_registers[MB_CONFIG_LOCAL] = 1U;
    s_registers[MB_CONFIG_BRAIN] = 1U;
    s_registers[MB_CONFIG_TIMEOUT] = MB_TIMEOUT_DEFAULT;
    s_owner = MB_OWNER_LOCAL;
    s_last_heartbeat = 0U;
    s_stop_required = false;
    s_panel_standby = false;
    s_fallback_pending = false;
    s_startup_wait = true;
    s_registers[26] = (uint32_t)MB_FALLBACK_TORQUE_MNM;
    capture_init();
    s_swd_config.magic = 0U;
    s_swd_config.abi = SWD_CONFIG_ABI_VERSION;
    s_swd_config.request = 0U;
    s_swd_config.reply = 0U;
    s_swd_config.manual_heartbeat = 0U;
    MB_SetManualMitLimit(0U);
    capture_barrier();
    s_swd_config.magic = SWD_CONFIG_MAGIC;
}
static void lock_control(void)
{
    s_startup_wait = false;
    s_owner = MB_OWNER_LOCKED;
    s_stop_required = true;
    s_panel_standby = false;
    s_fallback_pending = false;
    s_registers[24] = 0U;
}
static void restore_local_control(void)
{
    s_startup_wait = false;
    s_owner = MB_OWNER_LOCAL;
    s_registers[MB_CONFIG_LOCAL] = 1U;
    s_stop_required = false;
    s_fallback_pending = true;
    s_registers[24] = 1U;
    s_registers[25]++;
}
void MB_RequestStop(void)
{
    lock_control();
}

void MB_RequestPanelStandby(void)
{
    lock_control();
    s_panel_standby = true;
}

void MB_Tick(uint32_t now, bool tx_idle)
{
    service_manual_mit_lease(now);
    if (s_panel_standby && !s_stop_required && tx_idle)
    {
        s_panel_standby = false;
        s_owner = MB_OWNER_LOCAL;
        s_fallback_pending = true;
    }
    if (s_startup_wait && (now >= s_registers[MB_CONFIG_TIMEOUT]))
    {
        restore_local_control();
    }
    s_registers[1] = now;
    s_registers[4] = s_owner;
    s_registers[6] = 0U;
    if ((s_owner == MB_OWNER_PENDING) || (s_owner == MB_OWNER_BRAIN))
    {
        s_registers[6] = 1U;
        if ((uint32_t)(now - s_last_heartbeat) >= s_registers[MB_CONFIG_TIMEOUT])
        {
            restore_local_control();
        }
        else if ((s_owner == MB_OWNER_PENDING) && tx_idle)
        {
            s_owner = MB_OWNER_BRAIN;
        }
    }
    s_registers[4] = s_owner;
    s_registers[6] = ((s_owner == MB_OWNER_BRAIN) || (s_owner == MB_OWNER_PENDING)) ? 1U : 0U;
    s_registers[27] = MB_LocalEnabled() ? 1U : 0U;
}
static uint8_t write_register(uint32_t address, uint32_t value)
{
    if ((address == MB_CONFIG_TIMEOUT) && (value >= MB_TIMEOUT_MIN) && (value <= MB_TIMEOUT_MAX))
    {
        s_registers[address] = value;
        return MB_RESULT_OK;
    }
    if (((address == MB_CONFIG_LOCAL) || (address == MB_CONFIG_BRAIN)) && (value <= 1U))
    {
        s_registers[address] = value;
        if (value == 0U)
        {
            lock_control();
        }
        return MB_RESULT_OK;
    }
    if ((address == MB_CONFIG_RESET) && (value == 1U) && (s_owner == MB_OWNER_LOCKED) &&
        !s_stop_required && !s_panel_standby)
    {
        s_owner = MB_OWNER_LOCAL;
        return MB_RESULT_OK;
    }
    return MB_RESULT_REJECTED;
}

static uint8_t access_register(uint32_t operation, uint32_t address, uint32_t value,
                               bool maintenance, uint32_t *readback)
{
    uint8_t result = MB_RESULT_OK;
    *readback = 0U;
    if ((address >= MB_REGISTER_COUNT) ||
        ((address >= MB_SWD_MANUAL_MIT_LEFT) && (address <= MB_SWD_MANUAL_MIT_RIGHT)) ||
        ((address >= MB_SWD_MOTOR_IQ_LEFT) && (address <= MB_SWD_MOTOR_IQ_RIGHT)))
    {
        return MB_RESULT_ADDRESS;
    }
    if (operation == MB_OP_WRITE)
    {
        result = maintenance ? MB_RESULT_MAINTENANCE : write_register(address, value);
    }
    else if (operation != MB_OP_READ)
    {
        return MB_RESULT_OPERATION;
    }
    if (result == MB_RESULT_OK)
    {
        *readback = s_registers[address];
    }
    return result;
}

bool MB_SwdConfigPending(void)
{
    const uint32_t request = s_swd_config.request;
    const uint32_t reply = s_swd_config.reply;
    return (request != 0U) && (request != reply);
}

static uint8_t access_manual_mit(uint32_t operation, uint32_t address, uint32_t value,
                                 bool maintenance, uint32_t *readback)
{
    const uint32_t side = address - MB_SWD_MANUAL_MIT_LEFT;
    *readback = 0U;
    if (operation == MB_OP_WRITE)
    {
        if (maintenance)
        {
            return MB_RESULT_MAINTENANCE;
        }
        if (!s_manual_link_alive || (s_manual_limit_mnm == 0U))
        {
            return MB_RESULT_REJECTED;
        }
        if (value <= s_manual_limit_mnm)
        {
            s_swd_config.manual_mit_mnm[side] = (int32_t)value;
        }
        else
        {
            const uint32_t magnitude = 0U - value;
            if (magnitude > s_manual_limit_mnm)
            {
                return MB_RESULT_REJECTED;
            }
            s_swd_config.manual_mit_mnm[side] = -(int32_t)magnitude;
        }
    }
    else if (operation != MB_OP_READ)
    {
        return MB_RESULT_OPERATION;
    }
    *readback = (uint32_t)s_swd_config.manual_mit_mnm[side];
    return MB_RESULT_OK;
}

bool MB_ServiceSwdConfig(bool maintenance, uint32_t now, mb_swd_motor_iq_handler_t motor_iq)
{
    const uint32_t request = s_swd_config.request;
    const uint32_t reply = s_swd_config.reply;
    uint32_t operation;
    uint32_t address;
    uint32_t value;
    uint32_t readback;
    uint8_t result;
    bool motor_address;
    if ((request == 0U) || (request == reply))
    {
        return false;
    }
    capture_barrier();
    operation = s_swd_config.operation;
    address = s_swd_config.address;
    value = s_swd_config.value;
    motor_address = (address == MB_SWD_MOTOR_IQ_LEFT) || (address == MB_SWD_MOTOR_IQ_RIGHT);
    if ((address == MB_SWD_MANUAL_MIT_LEFT) || (address == MB_SWD_MANUAL_MIT_RIGHT))
    {
        result = access_manual_mit(operation, address, value, maintenance, &readback);
    }
    else if (motor_address && (motor_iq != NULL))
    {
        const mb_swd_motor_iq_request_t iq_request =
        {
            request, value, (uint8_t)(address - MB_SWD_MOTOR_IQ_LEFT), operation == MB_OP_WRITE
        };
        if ((operation != MB_OP_READ) && (operation != MB_OP_WRITE))
        {
            result = MB_RESULT_OPERATION;
            readback = 0U;
        }
        else
        {
            readback = 0U;
            result = (uint8_t)motor_iq(&iq_request, now, &readback);
        }
        if (result == (uint8_t)MB_SWD_MOTOR_IQ_PENDING)
        {
            return false;
        }
    }
    else
    {
        result = access_register(operation, address, value, maintenance, &readback);
    }
    s_swd_config.result = result;
    s_swd_config.readback = readback;
    capture_barrier();
    s_swd_config.reply = request;
    return !motor_address && (result == MB_RESULT_OK) && (operation == MB_OP_WRITE);
}

bool MB_Receive(const bsp_canfd_frame_t *request, bsp_canfd_frame_t *reply, uint32_t now, bool maintenance)
{
    uint16_t address;
    uint32_t readback;
    if ((request == NULL) || (reply == NULL) || request->is_extended_id ||
        request->is_remote_frame || !request->fd_format || !request->brs_enable ||
        (request->data_len != 8U) || (request->dlc != 8U))
    {
        return false;
    }
    if ((request->id != MB_REQUEST_ID) && (request->id != MB_HEARTBEAT_ID))
    {
        return false;
    }
    MB_Tick(now, false);
    *reply = *request;
    reply->id = MB_RESPONSE_ID;
    if (request->id == MB_HEARTBEAT_ID)
    {
        reply->id = MB_HEARTBEAT_REPLY_ID;
        if ((request->data[0] != MB_PROTOCOL_VERSION) || (request->data[1] > 1U))
        {
            return false;
        }
        if (request->data[1] == 0U)
        {
            if ((s_owner == MB_OWNER_BRAIN) || (s_owner == MB_OWNER_PENDING))
            {
                lock_control();
            }
        }
        else if (!maintenance && (s_registers[MB_CONFIG_BRAIN] != 0U) && (s_owner != MB_OWNER_LOCKED))
        {
            s_startup_wait = false;
            s_last_heartbeat = now;
            if (s_owner == MB_OWNER_LOCAL)
            {
                s_owner = MB_OWNER_PENDING;
                s_fallback_pending = false;
                s_registers[24] = 0U;
            }
        }
        reply->data[1] = (uint8_t)s_owner;
        put_u32(&reply->data[4], now);
        return true;
    }
    address = (uint16_t)((uint16_t)request->data[2] | ((uint16_t)request->data[3] << 8U));
    reply->data[0] = (uint8_t)(request->data[0] | (1U << 7U));
    reply->data[1] = access_register(request->data[0], address, get_u32(&request->data[4]),
                                     maintenance, &readback);
    put_u32(&reply->data[4], readback);
    return true;
}
uint32_t MB_Owner(void)
{
    return s_owner;
}
bool MB_LocalEnabled(void)
{
    return (s_owner == MB_OWNER_LOCAL) && (s_registers[MB_CONFIG_LOCAL] != 0U);
}
bool MB_StopRequired(void)
{
    return s_stop_required;
}
void MB_StopAccepted(void)
{
    s_stop_required = false;
}
bool MB_FallbackPending(void)
{
    return s_fallback_pending;
}
void MB_FallbackAccepted(void)
{
    s_fallback_pending = false;
}
void MB_SetStatus(uint16_t address, uint32_t value)
{
    if ((address == MB_REG_CONTROL_PHASE) ||
        ((address >= MB_REG_CAN_INIT_RESULT) && (address <= MB_REG_CAN_CLOCK_HZ)) ||
        ((address >= MB_REG_MODE_GENERATION) && (address <= MB_REG_MODE_CONFIG_LIMIT_MNM)) ||
        ((address >= MB_REG_MODE_STOP_REASON) && (address <= MB_REG_MODE_STOP_RIGHT_MRPM)))
    {
        s_registers[address] = value;
        return;
    }
    if ((((address >= 2U) && (address < MB_CONFIG_LOCAL)) ||
         ((address >= 36U) && (address <= MB_REG_VIN_ADC_STATUS))) &&
        (address != 4U) && (address != 6U))
    {
        s_registers[address] = value;
        if (address == 2U)
        {
            s_registers[7] |= (1U << 0U);
        }
        else if (address == 3U)
        {
            s_registers[7] |= (1U << 1U);
        }
    }
}

void MB_RecordMotorFeedback(uint16_t base, const canfd_master_node_status_t *status, float joint_deg, uint32_t now)
{
    const uint32_t invalid_angle_bits = 0x7FC00000U; /* IEEE 754 quiet NaN on the wire. */
    uint32_t joint_bits = invalid_angle_bits;
    if ((status == NULL) || ((base != MB_FEEDBACK_LEFT_BASE) && (base != MB_FEEDBACK_RIGHT_BASE)))
    {
        return;
    }

    if (status->fast_valid && status->joint_position_valid &&
        ((uint32_t)(now - status->fast_received_ms) < CANFD_MASTER_LOAD_MAX_AGE_MS))
    {
        (void)memcpy(&joint_bits, &joint_deg, sizeof(joint_bits));
    }
    s_registers[base] = status->fast_valid ? 1U : 0U;
    s_registers[base + 1U] = status->fast_received_ms;
    s_registers[base + 2U] = status->fast_motor_state;
    s_registers[base + 3U] = (uint32_t)status->velocity_mrpm;
    s_registers[base + 4U] = (uint32_t)status->position_mdeg;
    s_registers[base + 5U] = (uint32_t)(int32_t)status->current_ca;
    s_registers[base + 6U] = status->voltage_cv;
    s_registers[base + 7U] = (uint32_t)(int32_t)status->temperature_dc;
    s_registers[base + 8U] = status->faults;
    s_registers[base + 9U] = status->status_bits;
    s_registers[base + 10U] = joint_bits;

    const uint16_t diag = (base == MB_FEEDBACK_LEFT_BASE) ? MB_FEEDBACK_DIAG_LEFT_BASE : MB_FEEDBACK_DIAG_RIGHT_BASE;
    s_registers[diag] = status->fast_sequence;
    s_registers[diag + 1U] = status->lost_status_frames;
    s_registers[diag + 2U] = status->rejected_frames;
    s_registers[diag + 3U] = status->slow_valid ? 1U : 0U;
    s_registers[diag + 4U] = status->slow_received_ms;
    s_registers[diag + 5U] = status->firmware_version;
    s_registers[diag + 6U] = status->uptime_ms;

    const bool left = base == MB_FEEDBACK_LEFT_BASE;
    s_registers[left ? MB_REG_MOTOR_VERSION_LEFT : MB_REG_MOTOR_VERSION_RIGHT] = status->firmware_full_version;
    const uint16_t load_address = left ? MB_REG_MOTOR_LOAD_LEFT_CNM : MB_REG_MOTOR_LOAD_RIGHT_CNM;
    const uint32_t load_bit = left ? MB_MOTOR_LOAD_LEFT_VALID : MB_MOTOR_LOAD_RIGHT_VALID;
    const bool load_valid = status->fast_valid && status->load_torque_valid &&
                            ((uint32_t)(now - status->fast_received_ms) < CANFD_MASTER_LOAD_MAX_AGE_MS);
    s_registers[load_address] = load_valid ? (uint32_t)(int32_t)status->load_torque_cnm : 0U;
    s_registers[MB_REG_MOTOR_LOAD_VALID] = (s_registers[MB_REG_MOTOR_LOAD_VALID] & ~load_bit) |
                                          (load_valid ? load_bit : 0U);
}

void MB_SetBmsTelemetry(bool soc_valid, uint8_t percent, bool current_valid, int16_t current_ma)
{
    s_registers[MB_REG_BMS_SOC_PERCENT] = soc_valid ? (uint32_t)percent : 0U;
    s_registers[MB_REG_BMS_CURRENT_MA] = current_valid ? (uint32_t)(int32_t)current_ma : 0U;
    s_registers[MB_REG_BMS_VALID] = (soc_valid ? MB_BMS_SOC_VALID : 0U) |
                                   (current_valid ? MB_BMS_CURRENT_VALID : 0U);
}

static void publish_bms_monitor(uint32_t generation)
{
    s_bms_monitor.generation = generation - 1U;
    s_bms_monitor.generation_end = generation - 1U;
    capture_barrier();
    s_bms_monitor.soc_percent = s_registers[MB_REG_BMS_SOC_PERCENT];
    s_bms_monitor.current_ma = s_registers[MB_REG_BMS_CURRENT_MA];
    s_bms_monitor.valid = s_registers[MB_REG_BMS_VALID];
    s_bms_monitor.generation_end = generation;
    capture_barrier();
    s_bms_monitor.generation = generation;
    s_bms_monitor.magic = BMS_MONITOR_MAGIC;
}

void MB_PublishMonitor(uint32_t now)
{
    uint32_t generation = s_monitor[3] + 2U;
    uint32_t bank;
    if ((s_monitor[3] != 0U) && ((uint32_t)(now - s_monitor_last_ms) < MONITOR_PERIOD_MS))
    {
        return;
    }
    if (generation == 0U)
    {
        generation = 4U;
    }

    bank = MONITOR_HEADER_WORDS + ((generation >> 1U) & 1U) * MONITOR_BANK_WORDS;
    s_monitor[bank] = generation - 1U;
    s_monitor[bank + MONITOR_BANK_WORDS - 1U] = generation - 1U;
    for (uint16_t address = 0U; address < MB_MONITOR_REGISTER_COUNT; address++)
    {
        s_monitor[bank + 1U + address] = s_registers[address];
    }
    s_monitor[bank + 2U] = now;
    s_monitor[1] = MONITOR_ABI_VERSION;
    s_monitor[2] = MB_MONITOR_REGISTER_COUNT;
    s_monitor[bank + MONITOR_BANK_WORDS - 1U] = generation;
    s_monitor[bank] = generation;
    s_monitor[3] = generation;
    s_monitor[0] = MONITOR_MAGIC;
    publish_bms_monitor(generation);
    s_monitor_last_ms = now;
}

void MB_RecordCaptureControl(uint32_t generation, const mode_control_output_t *mode)
{
    s_capture_control.valid = false;
    if (mode != NULL)
    {
        s_capture_control = *mode;
        s_capture_control_generation = generation;
    }
}

static bool capture_motor(volatile capture_motor_t *motor, uint16_t base, uint16_t diag,
                          uint16_t load_address, uint32_t now)
{
    motor->received_ms = s_registers[base + 1U];
    motor->feedback_sequence = s_registers[diag];
    motor->state = s_registers[base + 2U];
    motor->joint_deg_bits = s_registers[base + 10U];
    motor->rotor_mrpm = s_registers[base + 3U];
    motor->current_ca = s_registers[base + 5U];
    motor->load_cnm = s_registers[load_address];
    motor->faults = s_registers[base + 8U];
    return (s_registers[base] != 0U) &&
           ((uint32_t)(now - motor->received_ms) < CANFD_MASTER_LOAD_MAX_AGE_MS);
}

static void capture_control(volatile capture_observation_t *sample, bool valid)
{
    sample->control_ms = valid ? s_capture_control.produced_ms : 0U;
    sample->envelope_bits = valid ? capture_float_bits(s_capture_control.gait_envelope) : 0U;
    for (uint8_t side = 0U; side < MODE_CONTROL_SIDE_COUNT; ++side)
    {
        sample->torque_bits[side] = valid ? capture_float_bits(s_capture_control.torque_nm[side]) : 0U;
        sample->filtered_rpm_bits[side] =
            valid ? capture_float_bits(s_capture_control.filtered_velocity_rpm[side]) : 0U;
    }
}

void MB_PublishCapture(uint32_t now)
{
    if ((s_capture.observation_head != 0U) && ((uint32_t)(now - s_capture_last_ms) < MODE_CONTROL_PERIOD_MS))
    {
        return;
    }
    const uint32_t sequence = s_capture.observation_head + 1U;
    volatile capture_observation_t *sample = &s_capture.observation[(sequence - 1U) % CAPTURE_OBSERVATIONS];
    const uint32_t mode_flags = s_registers[CAPTURE_REG_MODE_FLAGS];
    const uint32_t phase = s_registers[MB_REG_CONTROL_PHASE];
    const uint32_t generation = s_registers[MB_REG_MODE_GENERATION];
    const bool control_valid = s_capture_control.valid && (phase == CAPTURE_MODE_RUNNING) &&
                               (s_capture_control_generation == generation) &&
                               ((uint32_t)(now - s_capture_control.produced_ms) < MODE_CONTROL_MAX_AGE_MS);
    const bool imu_valid = (s_registers[CAPTURE_REG_IMU_VALID] != 0U) &&
                           ((uint32_t)(now - s_registers[CAPTURE_REG_IMU_MS]) < CAPTURE_IMU_MAX_AGE_MS);
    const bool posture_valid = s_registers[MB_REG_POSTURE_VALID] != 0U;
    const uint32_t load_valid = s_registers[MB_REG_MOTOR_LOAD_VALID];
    capture_begin(&sample->first, &sample->last, sequence);
    const bool left = capture_motor(&sample->motor[0], MB_FEEDBACK_LEFT_BASE, MB_FEEDBACK_DIAG_LEFT_BASE,
                                    MB_REG_MOTOR_LOAD_LEFT_CNM, now);
    const bool right = capture_motor(&sample->motor[1], MB_FEEDBACK_RIGHT_BASE, MB_FEEDBACK_DIAG_RIGHT_BASE,
                                     MB_REG_MOTOR_LOAD_RIGHT_CNM, now);
    sample->time_ms = now;
    sample->flags = (left ? CAPTURE_MOTOR_VALID_LEFT : 0U) |
                    (right ? CAPTURE_MOTOR_VALID_RIGHT : 0U) |
                    ((left && ((load_valid & MB_MOTOR_LOAD_LEFT_VALID) != 0U)) ? CAPTURE_LOAD_VALID_LEFT : 0U) |
                    ((right && ((load_valid & MB_MOTOR_LOAD_RIGHT_VALID) != 0U)) ? CAPTURE_LOAD_VALID_RIGHT : 0U) |
                    (imu_valid ? CAPTURE_IMU_VALID : 0U) |
                    (posture_valid ? CAPTURE_POSTURE_VALID : 0U) |
                    ((s_registers[MB_REG_JOINT_ZERO_VALID] != 0U) ? CAPTURE_ZERO_VALID : 0U) |
                    (control_valid ? CAPTURE_CONTROL_VALID : 0U) |
                    ((s_registers[MB_REG_CAN_BUS_OFF] != 0U) ? CAPTURE_BUS_OFF : 0U);
    sample->mode = ((mode_flags & CAPTURE_MODE_SELECTED) != 0U) ? s_registers[CAPTURE_REG_MODE] : UINT32_MAX;
    sample->gear = ((mode_flags & CAPTURE_GEAR_VALID) != 0U) ? s_registers[CAPTURE_REG_GEAR] : UINT32_MAX;
    sample->phase = phase;
    sample->posture = posture_valid ? s_registers[MB_REG_POSTURE_CLASS] : UINT32_MAX;
    sample->generation = generation;
    capture_control(sample, control_valid);
    sample->imu_ms = s_registers[CAPTURE_REG_IMU_MS];
    for (uint8_t axis = 0U; axis < CAPTURE_AXES; ++axis)
    {
        sample->accel_mg[axis] = s_registers[CAPTURE_REG_ACCEL + axis];
        sample->gyro_mdps[axis] = s_registers[CAPTURE_REG_GYRO + axis];
    }
    sample->vin_mv = (s_registers[MB_REG_VIN_ADC_STATUS] == CAPTURE_VIN_VALID) ?
                      s_registers[MB_REG_VIN_MV] : UINT32_MAX;
    sample->owner = s_owner;
    capture_commit(&sample->first, &sample->last, &s_capture.observation_head, sequence);
    s_capture_last_ms = now;
}

static void capture_mit(const bsp_canfd_frame_t *frame, uint32_t now)
{
    const uint32_t sequence = s_capture.mit_head + 1U;
    volatile capture_mit_t *sample = &s_capture.mit[(sequence - 1U) % CAPTURE_MIT_FRAMES];
    capture_begin(&sample->first, &sample->last, sequence);
    sample->time_ms = now;
    sample->can_id = frame->id;
    for (uint8_t word = 0U; word < CAPTURE_MIT_WORDS; ++word)
    {
        sample->payload[word] = get_u32(&frame->data[word * sizeof(uint32_t)]);
    }
    capture_commit(&sample->first, &sample->last, &s_capture.mit_head, sequence);
}

void MB_LocalModeSelected(void)
{
    if (MB_LocalEnabled())
    {
        s_startup_wait = false;
    }
}

void MB_RecordMit(uint16_t base, const bsp_canfd_frame_t *frame, uint32_t now)
{
    enum
    {
        MIT_CMD = 0x06U,
        MIT_BYTES = 24U,
        MIT_DLC = 12U,
        MIT_WORDS = 6U,
        MIT_PAYLOAD_OFFSET = 3U,
        MIT_END_OFFSET = MB_MIT_REGISTER_WORDS - 1U
    };
    uint32_t committed;
    if ((frame == NULL) || ((base != MB_MIT_LEFT_BASE) && (base != MB_MIT_RIGHT_BASE)) ||
        frame->is_extended_id || frame->is_remote_frame || !frame->fd_format || !frame->brs_enable ||
        (frame->data_len != MIT_BYTES) || (frame->dlc != MIT_DLC) || (frame->data[0] != MIT_CMD))
    {
        return;
    }

    /* SWD reads the two generation words around the payload while the CPU runs. */
    committed = s_registers[base] + 2U;
    if (committed == 0U)
    {
        committed = 2U;
    }
    s_registers[base] = committed - 1U;
    s_registers[base + MIT_END_OFFSET] = committed - 1U;
    s_registers[base + 1U] = now;
    s_registers[base + 2U] = frame->id;
    for (uint16_t index = 0U; index < MIT_WORDS; index++)
    {
        s_registers[base + MIT_PAYLOAD_OFFSET + index] = get_u32(&frame->data[index * sizeof(uint32_t)]);
    }
    s_registers[base + MIT_END_OFFSET] = committed;
    s_registers[base] = committed;
    capture_mit(frame, now);
}
