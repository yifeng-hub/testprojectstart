#include <stdint.h>
#include <stdbool.h>
#include <stdio.h>
#include <math.h>
#include <stdlib.h>
#include <string.h>
#include "FreeRTOS.h"
#include "queue.h"
#include "semphr.h"
#include "canfd_app.h"
#include "canfd_local_update.h"
#include "mainboard_registers.h"
#include "mainboard_control.h"
#include "mode_actuator.h"
#include "mode_register_port.h"
#include "local_mode_config.h"
#include "ota_storage.h"
#include "tuya_motor_ota.h"
#include "bsp_flash.h"
#include "bsp_vin_adc.h"
#include "Control/x1_posture.h"

#define CHECK(value) check((value), #value, __LINE__)
#define TEST_SENT_MAX 256U
struct test_queue
{
    uint8_t *data;
    uint32_t length;
    uint32_t item_size;
    uint32_t count;
};
uint32_t SystemCoreClock = 240000000U;
static uint32_t s_ticks;
static uint32_t s_checks;
static uint32_t s_count;
static bool s_idle = true;
static bool s_update;
static bool s_fail_right;
static uint8_t s_mutex;
static bsp_canfd_rx_callback_t s_rx;
static void *s_rx_user;
static bsp_canfd_frame_t s_sent[TEST_SENT_MAX];
static uint8_t s_update_flash[OTA_SLOT_SIZE];
static uint32_t s_update_erase_count;
static bool s_local_update_may_start;

static void check(bool condition, const char *expression, uint32_t line)
{
    s_checks++;
    if (!condition)
    {
        printf("FAIL %u: %s\n", line, expression);
        exit(EXIT_FAILURE);
    }
}

TickType_t xTaskGetTickCount(void)
{
    return s_ticks;
}

TickType_t xTaskGetTickCountFromISR(void)
{
    return s_ticks;
}

QueueHandle_t xQueueCreate(UBaseType_t count, UBaseType_t size)
{
    QueueHandle_t queue = calloc(1U, sizeof(*queue));
    CHECK(queue != NULL);
    queue->data = calloc(count, size);
    CHECK(queue->data != NULL);
    queue->length = count;
    queue->item_size = size;
    return queue;
}

BaseType_t xQueueSend(QueueHandle_t queue, const void *item, TickType_t timeout)
{
    (void)timeout;
    if (queue->count == queue->length)
    {
        return pdFALSE;
    }
    memcpy(&queue->data[queue->count * queue->item_size], item, queue->item_size);
    queue->count++;
    return pdTRUE;
}

BaseType_t xQueueSendFromISR(QueueHandle_t queue, const void *item, BaseType_t *wake)
{
    *wake = pdFALSE;
    return xQueueSend(queue, item, 0U);
}

BaseType_t xQueueReceive(QueueHandle_t queue, void *item, TickType_t timeout)
{
    (void)timeout;
    if (queue->count == 0U)
    {
        return pdFALSE;
    }
    memcpy(item, queue->data, queue->item_size);
    queue->count--;
    memmove(queue->data, &queue->data[queue->item_size], queue->count * queue->item_size);
    return pdTRUE;
}

void vQueueDelete(QueueHandle_t queue)
{
    free(queue->data);
    free(queue);
}

SemaphoreHandle_t xSemaphoreCreateMutex(void)
{
    s_mutex = 0U;
    return &s_mutex;
}

BaseType_t xSemaphoreTake(SemaphoreHandle_t semaphore, TickType_t timeout)
{
    (void)timeout;
    CHECK(*semaphore == 0U); /* Catch recursive protocol locking. */
    *semaphore = 1U;
    return pdTRUE;
}

BaseType_t xSemaphoreGive(SemaphoreHandle_t semaphore)
{
    CHECK(*semaphore == 1U);
    *semaphore = 0U;
    return pdTRUE;
}

void vSemaphoreDelete(SemaphoreHandle_t semaphore)
{
    *semaphore = 0U;
}

static uint32_t s_ota_tx_notifications;

void CANFD_TxTaskNotify(void)
{
    ++s_ota_tx_notifications;
}

void CANFD_TxTaskNotifyFromISR(void)
{
}

int32_t bsp_flash_init(void)
{
    return BSP_FLASH_OK;
}

int32_t bsp_flash_erase(uint32_t address, uint32_t length)
{
    CHECK(address >= OTA_UPDATE_BASE && length == BSP_FLASH_ERASE_SIZE);
    const uint32_t offset = address - OTA_UPDATE_BASE;
    CHECK(offset <= (sizeof(s_update_flash) - length) && (offset % BSP_FLASH_ERASE_SIZE) == 0U);
    memset(&s_update_flash[offset], BSP_FLASH_ERASED_VALUE, length);
    ++s_update_erase_count;
    return BSP_FLASH_OK;
}

int32_t bsp_flash_write(uint32_t address, const uint8_t *data, uint32_t length)
{
    CHECK(address >= OTA_UPDATE_BASE && length <= sizeof(s_update_flash));
    const uint32_t offset = address - OTA_UPDATE_BASE;
    CHECK(offset <= (sizeof(s_update_flash) - length) && (offset % BSP_FLASH_WRITE_SIZE) == 0U &&
          (length % BSP_FLASH_WRITE_SIZE) == 0U);
    memcpy(&s_update_flash[offset], data, length);
    return BSP_FLASH_OK;
}

int32_t bsp_flash_read(uint32_t address, uint8_t *data, uint32_t length)
{
    CHECK(address >= OTA_UPDATE_BASE && length <= sizeof(s_update_flash));
    const uint32_t offset = address - OTA_UPDATE_BASE;
    CHECK(offset <= (sizeof(s_update_flash) - length));
    memcpy(data, &s_update_flash[offset], length);
    return BSP_FLASH_OK;
}

int32_t bsp_canfd_init(uint8_t instance, const bsp_canfd_config_t *config)
{
    (void)instance;
    s_rx = config->rx_callback;
    s_rx_user = config->user_data;
    return BSP_CANFD_OK;
}

int32_t bsp_canfd_send_async(uint8_t instance, const bsp_canfd_frame_t *frame)
{
    (void)instance;
    if (s_fail_right && (frame->id == 0x102U))
    {
        return -(int32_t)BSP_CANFD_ERR_FULL;
    }
    CHECK(s_count < TEST_SENT_MAX);
    s_sent[s_count] = *frame;
    s_count++;
    return BSP_CANFD_OK;
}

int32_t bsp_canfd_send_emergency(uint8_t instance, const bsp_canfd_frame_t *frame)
{
    return bsp_canfd_send_async(instance, frame);
}

uint32_t bsp_canfd_get_error_state(uint8_t instance)
{
    (void)instance;
    return 0U;
}

bool bsp_canfd_is_tx_idle(uint8_t instance)
{
    (void)instance;
    return s_idle;
}

int32_t bsp_canfd_recover_bus_off(uint8_t instance)
{
    (void)instance;
    return BSP_CANFD_OK;
}

void CANFD_LocalUpdateInit(canfd_master_send_t send, void *user)
{
    (void)send;
    (void)user;
}

bool CANFD_LocalUpdateCanPrepare(const bsp_canfd_frame_t *frame)
{
    return (frame != NULL) && (frame->id == CANFD_LOCAL_UPDATE_REQUEST_ID) &&
           (frame->data_len == 32U) && (frame->data[0] == CANFD_CMD_OTA_START);
}

void CANFD_LocalUpdateReceive(const bsp_canfd_frame_t *frame, bool may_start)
{
    (void)frame;
    s_local_update_may_start = may_start;
}

void CANFD_LocalUpdateProcess(bool idle)
{
    (void)idle;
}

bool CANFD_LocalUpdateBusy(void)
{
    return s_update;
}

void CANFD_LocalUpdateRetryReply(void)
{
}

static bsp_canfd_frame_t received(uint32_t id, uint8_t length)
{
    bsp_canfd_frame_t frame = {0};
    frame.id = id;
    frame.fd_format = true;
    frame.brs_enable = true;
    frame.data_len = length;
    frame.dlc = (length == 24U) ? 12U : 8U;
    return frame;
}

static void inject(const bsp_canfd_frame_t *frame)
{
    CHECK(s_rx(frame, s_rx_user));
    CANFD_AppProcessRx();
}

enum
{
    TEST_MOTOR_DISABLED = 2U,
    TEST_MOTOR_IDLE = 3U,
    TEST_MOTOR_TORQUE = 4U,
    TEST_MOTOR_MIT = 7U
};

static const mode_control_config_t s_demo = {MODE_DEMO, 1U, 0.65F, 1.2F, 1.0F, 1.0F, false};

static void put_word(uint8_t *bytes, uint32_t value)
{
    bytes[0] = (uint8_t)value;
    bytes[1] = (uint8_t)(value >> 8U);
    bytes[2] = (uint8_t)(value >> 16U);
    bytes[3] = (uint8_t)(value >> 24U);
}

static bsp_canfd_frame_t motor_feedback(uint8_t side, uint8_t state, int32_t speed, int32_t position)
{
    const uint16_t voltage_cv = 1500U;
    bsp_canfd_frame_t frame = received(0x201U + side, 24U);
    frame.data[0] = CANFD_CMD_FAST_JOINT_STATUS;
    frame.data[1] = state;
    frame.data[2] = (uint8_t)s_ticks;
    frame.data[3] = (uint8_t)(s_ticks >> 8U);
    put_word(&frame.data[4], (uint32_t)speed);
    put_word(&frame.data[8], (uint32_t)position);
    frame.data[14] = (uint8_t)voltage_cv;
    frame.data[15] = (uint8_t)(voltage_cv >> 8U);
    return frame;
}

static void refresh_motor(uint8_t side, uint8_t state)
{
    const bsp_canfd_frame_t frame = motor_feedback(side, state, 30000, 10000);
    inject(&frame);
}

static void refresh_motors(uint8_t state)
{
    refresh_motor(0U, state);
    refresh_motor(1U, state);
}

static void acknowledge(const bsp_canfd_frame_t *command, uint8_t state, uint8_t result, bool matching)
{
    bsp_canfd_frame_t ack = received(command->id + 0x80U, 8U);
    ack.data[0] = (result == 0U) ? CANFD_CMD_ACK : CANFD_CMD_NACK;
    ack.data[1] = CANFD_CMD_ACTION;
    ack.data[2] = matching ? command->data[2] : (uint8_t)(command->data[2] + 1U);
    ack.data[3] = command->data[3];
    ack.data[4] = state;
    ack.data[5] = result;
    inject(&ack);
}

static void init_app(void)
{
    canfd_mode_joint_calibration_t calibration = {{10.0F, 0.0F}};
    s_ticks = 0U;
    s_count = 0U;
    s_idle = true;
    s_fail_right = false;
    CHECK(CANFD_AppInit() == BSP_CANFD_OK);
    CANFD_AppProcessTx();
    CHECK(s_count == 0U);
    CHECK(!CANFD_AppModeConfigure(&s_demo));
    CHECK(!CANFD_AppModeCalibrate(&calibration));
    calibration.gear_ratio[1] = 10.0F;
    CHECK(CANFD_AppModeCalibrate(&calibration));
}

static uint32_t start_enable(void)
{
    uint32_t count = s_count;
    CANFD_AppProcessTx();
    CHECK(s_count == count + 2U);
    CHECK(s_sent[count].id == 0x101U && s_sent[count].data[0] == CANFD_CMD_ACTION &&
          s_sent[count].data[4] == 0U);
    CHECK(s_sent[count + 1U].id == 0x102U && s_sent[count + 1U].data[0] == CANFD_CMD_ACTION &&
          s_sent[count + 1U].data[4] == 0U);
    acknowledge(&s_sent[count], TEST_MOTOR_DISABLED, 0U, true);
    acknowledge(&s_sent[count + 1U], TEST_MOTOR_DISABLED, 0U, true);
    s_ticks += 2U;
    refresh_motors(TEST_MOTOR_DISABLED);
    count = s_count;
    CANFD_AppProcessTx();
    CHECK(s_count == count + 2U);
    CHECK(s_sent[count].id == 0x101U && s_sent[count].data[0] == CANFD_CMD_ACTION &&
          s_sent[count].data[4] == 1U && s_sent[count].data[5] == 1U);
    CHECK(s_sent[count + 1U].id == 0x102U && s_sent[count + 1U].data[0] == CANFD_CMD_ACTION &&
          s_sent[count + 1U].data[4] == 1U && s_sent[count + 1U].data[5] == 1U);
    return count;
}

static void check_stop(void)
{
    CHECK(s_sent[s_count - 1U].id == 0x080U);
    CHECK(s_sent[s_count - 1U].data[0] == CANFD_CMD_EMERGENCY);
    CHECK(s_sent[s_count - 1U].data[4] == 1U);
    CHECK(MB_Owner() == MB_OWNER_LOCKED);
}

static void test_start_and_send(void)
{
    mode_control_config_t requested = s_demo;
    mode_control_config_t config;
    mode_control_input_t input;
    mode_control_output_t output;
    wear_output_t wear = {0};
    bsp_canfd_frame_t frames[MODE_CONTROL_SIDE_COUNT];
    mode_command_registers_t commands[MODE_CONTROL_SIDE_COUNT];
    canfd_master_node_status_t node;
    uint32_t generation;
    uint32_t previous;
    uint32_t count;
    float left;
    float right;

    init_app();
    s_update = true;
    CHECK(!CANFD_AppModeConfigure(&s_demo));
    s_update = false;
    requested.wear_detection_enabled = true;
    CHECK(CANFD_AppModeConfigure(&requested));
    s_idle = false;
    count = s_count;
    CANFD_AppProcessTx();
    CHECK(s_count == count);
    s_idle = true;
    count = start_enable();
    acknowledge(&s_sent[count], TEST_MOTOR_IDLE, 0U, true);
    acknowledge(&s_sent[count + 1U], TEST_MOTOR_IDLE, 0U, false);
    s_ticks += 2U;
    const bsp_canfd_frame_t left_feedback = motor_feedback(0U, TEST_MOTOR_IDLE, -30000, 10000);
    const bsp_canfd_frame_t right_feedback = motor_feedback(1U, TEST_MOTOR_IDLE, -30000, 10000);
    inject(&left_feedback);
    inject(&right_feedback);
    CANFD_AppProcessTx();
    CHECK(!CANFD_AppGetModeSnapshot(&config, &input, &generation));
    CHECK(s_count == count + 2U);

    acknowledge(&s_sent[count + 1U], TEST_MOTOR_IDLE, 0U, true);
    CANFD_AppProcessTx();
    CHECK(ModeRegisters_Read(&config, &input, &generation));
    CHECK(config.mode == MODE_DEMO && !input.imu_valid);
    CHECK(config.wear_detection_enabled == (S2_WEAR_DETECTION_ENABLED != 0U));
    CHECK(input.position_deg[0] == -10.0F && input.position_deg[1] == 10.0F);
    CHECK(input.velocity_rpm[0] == 3.0F && input.velocity_rpm[1] == -3.0F);
    ModeControl_Reset();
    ModeActuator_Reset();
    CHECK(ModeControl_Step(&config, &input, 20U, &output));
    CHECK(ModeActuator_BuildRegisters(&output, &wear, 20U, commands));
    count = s_count;
    CHECK(ModeRegisters_Write(generation, 20U, commands));
    CHECK(s_count == count);
    ++s_ticks;
    CANFD_AppProcessTx();
    CHECK(s_count == count + 2U && s_sent[count].id == 0x101U && s_sent[count + 1U].id == 0x102U);
    CHECK(s_sent[count].data[0] == CANFD_CMD_MIT && s_sent[count + 1U].data[0] == CANFD_CMD_MIT);
    memcpy(&left, &s_sent[count].data[4], sizeof(left));
    memcpy(&right, &s_sent[count + 1U].data[4], sizeof(right));
    CHECK((left > 0.4F) && (right < -0.4F));
    CHECK(CANFD_AppGetNode(1U, &node) && !node.cyclic_enabled);

    ++s_ticks;
    refresh_motors(TEST_MOTOR_MIT);
    CANFD_AppProcessTx();
    CHECK(s_count == count + 4U);
    for (uint8_t side = 0U; side < MODE_CONTROL_SIDE_COUNT; ++side)
    {
        const bsp_canfd_frame_t *first = &s_sent[count + side];
        const bsp_canfd_frame_t *repeat = &s_sent[count + 2U + side];
        CHECK(first->id == repeat->id);
        CHECK(memcmp(&first->data[4], &repeat->data[4], first->data_len - 4U) == 0);
        CHECK(first->data[2] != repeat->data[2] || first->data[3] != repeat->data[3]);
    }
    CANFD_AppProcessTx();
    CHECK(s_count == count + 4U);
    CHECK(ModeRegisters_Write(generation, 30U, commands));
    previous = generation;
    CHECK(!CANFD_AppModeSelect(MODE_STRONG, 4U));
    CHECK(CANFD_AppModeSelect(MODE_EXERCISE, 4U));
    CHECK(CANFD_AppGetModeSnapshot(&config, &input, &generation));
    CHECK(config.mode == MODE_EXERCISE && config.gear == 4U);
    CHECK(config.maximum_torque_nm == s_demo.maximum_torque_nm);
    {
        canfd_panel_state_t panel;
        CHECK(CANFD_AppGetPanelState(&panel));
        CHECK(panel.mode_selected && panel.mode == MODE_EXERCISE && panel.gear == 4U);
        CHECK(panel.generation == generation && panel.battery_valid && (panel.voltage_cv == 1500U));
        CHECK(!panel.motor_fault);
    }
    CHECK(previous != generation);
    count = s_count;
    CHECK(!ModeRegisters_Write(previous, 30U, commands));
    CHECK(count == s_count);

    ++s_ticks;
    CANFD_AppProcessTx();
    CHECK(count == s_count); /* The mode change discarded the staged command. */
    CHECK(CANFD_MasterBuildMIT(1U, 0.0F, 0.0F, 0.0F, 0.0F, 0.0F, &frames[0]));
    CHECK(CANFD_MasterBuildMIT(2U, 0.0F, 0.0F, 0.0F, 0.0F, 0.0F, &frames[1]));
    CHECK(CANFD_AppCommitModeOutput(generation, 35U, frames));
    s_fail_right = true;
    ++s_ticks;
    CANFD_AppProcessTx();
    check_stop();
    CHECK(!CANFD_AppGetModeSnapshot(&config, &input, &generation));
}

static void test_enable_nack(void)
{
    uint32_t count;
    init_app();
    CHECK(CANFD_AppModeConfigure(&s_demo));
    count = start_enable();
    acknowledge(&s_sent[count], TEST_MOTOR_IDLE, 0U, true);
    acknowledge(&s_sent[count + 1U], TEST_MOTOR_DISABLED, 4U, true);
    CANFD_AppProcessTx();
    check_stop();
}

static void test_compute_stall_exhausts_two_slots(void)
{
    uint32_t count;
    uint32_t generation;
    mode_control_config_t config;
    mode_control_input_t input;
    bsp_canfd_frame_t frames[MODE_CONTROL_SIDE_COUNT];

    init_app();
    CHECK(CANFD_AppModeConfigure(&s_demo));
    count = start_enable();
    acknowledge(&s_sent[count], TEST_MOTOR_IDLE, 0U, true);
    acknowledge(&s_sent[count + 1U], TEST_MOTOR_IDLE, 0U, true);
    s_ticks += 2U;
    refresh_motors(TEST_MOTOR_IDLE);
    CANFD_AppProcessTx();
    CHECK(CANFD_AppGetModeSnapshot(&config, &input, &generation));
    CHECK(CANFD_MasterBuildMIT(1U, 0.5F, 0.0F, 0.0F, 0.0F, 0.0F, &frames[0]));
    CHECK(CANFD_MasterBuildMIT(2U, 0.5F, 0.0F, 0.0F, 0.0F, 0.0F, &frames[1]));
    CHECK(CANFD_AppCommitModeOutput(generation, s_ticks * 5U, frames));
    count = s_count;
    for (uint8_t slot = 1U; slot <= 3U; ++slot)
    {
        ++s_ticks;
        CANFD_AppProcessTx();
        CHECK(s_count == count + (2U * ((slot < 3U) ? slot : 2U)));
    }
    ++s_ticks;
    refresh_motors(TEST_MOTOR_MIT);
    CANFD_AppProcessTx();
    CHECK(s_count == count + 5U);
    check_stop();
}

static void test_enable_timeout_and_stop_command(void)
{
    uint32_t count;
    init_app();
    CHECK(CANFD_AppModeConfigure(&s_demo));
    count = start_enable();
    acknowledge(&s_sent[count], TEST_MOTOR_IDLE, 0U, true);
    s_ticks += 16U;
    CANFD_AppProcessTx();
    check_stop();

    init_app();
    CHECK(CANFD_AppModeConfigure(&s_demo));
    (void)start_enable();
    {
        mode_control_config_t stop = s_demo;
        stop.mode = MODE_EMPTY;
        CHECK(CANFD_AppModeConfigure(&stop));
    }
    check_stop();
}

static void test_missing_imu(void)
{
    mode_control_config_t config = s_demo;
    uint32_t count;
    init_app();
    config.mode = MODE_STRONG;
    {
        mode_control_input_t input = {0};
        input.standing_can_check = true;
        CHECK(CANFD_AppPublishModeSensors(&input));
    }
    CHECK(CANFD_AppModeConfigure(&config));
    count = s_count;
    CANFD_AppProcessTx();
    acknowledge(&s_sent[count], TEST_MOTOR_DISABLED, 0U, true);
    acknowledge(&s_sent[count + 1U], TEST_MOTOR_DISABLED, 0U, true);
    s_ticks += 2U;
    refresh_motors(TEST_MOTOR_DISABLED);
    CANFD_AppProcessTx();
    CHECK(s_count == count + 2U);
    s_ticks += 14U;
    refresh_motors(TEST_MOTOR_DISABLED);
    CANFD_AppProcessTx();
    check_stop();
}

static void inject_feedback(uint8_t state, int32_t speed, int32_t left, int32_t right)
{
    const bsp_canfd_frame_t a = motor_feedback(0U, state, speed, left);
    const bsp_canfd_frame_t b = motor_feedback(1U, state, speed, right);
    inject(&a);
    inject(&b);
}

static void acknowledge_standby_disable(uint32_t first)
{
    CHECK(s_count == first + 2U);
    CHECK(s_sent[first].id == 0x101U && s_sent[first].data[0] == CANFD_CMD_ACTION &&
          s_sent[first].data[4] == 0U);
    CHECK(s_sent[first + 1U].id == 0x102U && s_sent[first + 1U].data[0] == CANFD_CMD_ACTION &&
          s_sent[first + 1U].data[4] == 0U);
    acknowledge(&s_sent[first], TEST_MOTOR_DISABLED, 0U, true);
    acknowledge(&s_sent[first + 1U], TEST_MOTOR_DISABLED, 0U, true);
    CANFD_AppProcessTx();
}

static void complete_joint_zero(void)
{
    const uint32_t first = s_count;
    canfd_panel_state_t panel;
    CANFD_AppProcessTx();
    CHECK(s_count == first + 2U);
    CHECK(s_sent[first].id == 0x101U && s_sent[first].data[4] == CANFD_ACTION_ZERO_JOINT);
    CHECK(s_sent[first + 1U].id == 0x102U && s_sent[first + 1U].data[4] == CANFD_ACTION_ZERO_JOINT);
    acknowledge(&s_sent[first], TEST_MOTOR_DISABLED, 0U, true);
    acknowledge(&s_sent[first + 1U], TEST_MOTOR_DISABLED, 0U, true);
    CANFD_AppProcessTx();
    CHECK(CANFD_AppGetPanelState(&panel) && panel.joint_zero == CANFD_JOINT_ZERO_PENDING);
    ++s_ticks;
    inject_feedback(TEST_MOTOR_DISABLED, 0, 0, 0);
    CANFD_AppProcessTx();
    CHECK(CANFD_AppGetPanelState(&panel) && panel.joint_zero == CANFD_JOINT_ZERO_DONE);
    acknowledge_standby_disable(first + 2U);
}

static void acknowledge_float_read(const bsp_canfd_frame_t *request, uint16_t address, float value)
{
    bsp_canfd_frame_t response = received(request->id + 0x40U, 12U);
    CHECK(request->data[0] == CANFD_CMD_PARAMETER_READ && request->data[1] == 1U);
    CHECK(request->data[4] == (uint8_t)address && request->data[5] == (uint8_t)(address >> 8U));
    CHECK(request->data[6] == 2U && request->data[7] == 0U);
    response.dlc = 9U;
    response.data[0] = 0x50U;
    memcpy(&response.data[2], &request->data[2], 5U);
    memcpy(&response.data[8], &value, sizeof(value));
    inject(&response);
}

static uint32_t finish_sine_preparation(uint32_t queries)
{
    CHECK(s_count == queries + 2U && s_sent[queries].id == 0x381U && s_sent[queries + 1U].id == 0x382U);
    acknowledge_float_read(&s_sent[queries], 0x0205U, 9.6F);
    acknowledge_float_read(&s_sent[queries + 1U], 0x0205U, 9.25F);
    CANFD_AppProcessTx();
    CHECK(s_count == queries + 4U);
    return queries + 2U;
}

static void test_velocity_mode_handoff(void)
{
    mode_control_config_t config;
    mode_control_input_t input;
    bsp_canfd_frame_t frames[MODE_CONTROL_SIDE_COUNT];
    uint32_t generation;
    float torque;

    s_ticks = 0U;
    s_count = 0U;
    s_idle = true;
    s_fail_right = false;
    CHECK(CANFD_AppInit() == BSP_CANFD_OK);
    CHECK(!CANFD_AppModeStartVelocityTest());
    inject_feedback(TEST_MOTOR_DISABLED, 144000, -187500, 229167);
    CHECK(CANFD_AppModeStartVelocityTest());
    const uint32_t enable = start_enable();
    acknowledge(&s_sent[enable], TEST_MOTOR_IDLE, 0U, true);
    acknowledge(&s_sent[enable + 1U], TEST_MOTOR_IDLE, 0U, true);
    s_ticks += 2U;
    const bsp_canfd_frame_t left_lift = motor_feedback(0U, TEST_MOTOR_IDLE, 144000, 15417);
    const bsp_canfd_frame_t right_lift = motor_feedback(1U, TEST_MOTOR_IDLE, -144000, -78333);
    inject(&left_lift);
    inject(&right_lift);
    CANFD_AppProcessTx();
    CHECK(CANFD_AppGetModeSnapshot(&config, &input, &generation));
    CHECK(config.mode == MODE_VELOCITY_TEST && config.gear == 8U && !input.imu_valid);
    CHECK(fabsf(input.velocity_rpm[0] + 15.0F) < 0.01F && fabsf(input.velocity_rpm[1] + 15.0F) < 0.01F);
    CHECK(CANFD_MasterBuildMIT(1U, -12.0F, 0.0F, 0.0F, 0.0F, 0.0F, &frames[0]));
    CHECK(CANFD_MasterBuildMIT(2U, -12.0F, 0.0F, 0.0F, 0.0F, 0.0F, &frames[1]));
    CHECK(CANFD_AppCommitModeOutput(generation, s_ticks * 5U, frames));
    const uint32_t first = s_count;
    ++s_ticks;
    CANFD_AppProcessTx();
    CHECK(s_count == first + 2U);
    CHECK(s_sent[first].id == 0x101U && s_sent[first + 1U].id == 0x102U);
    memcpy(&torque, &s_sent[first].data[4], sizeof(torque));
    CHECK(fabsf(torque - 12.0F) < 0.001F);
    memcpy(&torque, &s_sent[first + 1U].data[4], sizeof(torque));
    CHECK(fabsf(torque + 12.0F) < 0.001F);
    for (uint8_t offset = 8U; offset < 24U; ++offset)
    {
        CHECK(s_sent[first].data[offset] == 0U && s_sent[first + 1U].data[offset] == 0U);
    }

    ++s_ticks;
    const bsp_canfd_frame_t landing = motor_feedback(0U, TEST_MOTOR_MIT, -144000, 15417);
    inject(&landing);
    CANFD_AppProcessTx();
    CHECK(s_count == first + 4U);
    for (uint8_t offset = 4U; offset < 24U; ++offset)
    {
        CHECK(s_sent[first + 2U].data[offset] == 0U);
    }
    CHECK(memcmp(&s_sent[first + 1U].data[4], &s_sent[first + 3U].data[4], 20U) == 0);

    ++s_ticks;
    const bsp_canfd_frame_t left_rebound = motor_feedback(0U, TEST_MOTOR_MIT, 144000, 15417);
    const bsp_canfd_frame_t right_continues = motor_feedback(1U, TEST_MOTOR_MIT, -144000, -78333);
    inject(&left_rebound);
    inject(&right_continues);
    CHECK(CANFD_AppCommitModeOutput(generation, s_ticks * 5U, frames));
    CANFD_AppProcessTx();
    CHECK(s_count == first + 6U);
    CHECK(memcmp(&s_sent[first + 2U].data[4], &s_sent[first + 4U].data[4], 20U) == 0);
    CHECK(memcmp(&s_sent[first + 3U].data[4], &s_sent[first + 5U].data[4], 20U) == 0);

    const uint32_t before_gear_change = generation;
    CHECK(CANFD_AppModeSelect(MODE_VELOCITY_TEST, 2U));
    CHECK(CANFD_AppGetModeSnapshot(&config, &input, &generation));
    CHECK(config.gear == 2U && generation == before_gear_change);
    CHECK(CANFD_AppModeLeaveVelocityTest());
    check_stop();
    const uint32_t stopped = s_count;
    s_idle = false;
    CANFD_AppProcessTx();
    CHECK(MB_Owner() == MB_OWNER_LOCKED && s_count == stopped);
    CHECK(!CANFD_AppModeStartVelocityTest());
    s_idle = true;
    ++s_ticks;
    CANFD_AppProcessTx();
    CHECK(MB_Owner() == MB_OWNER_LOCAL && !MB_FallbackPending());
    CHECK(s_count == stopped + 2U);
    for (uint8_t side = 0U; side < MODE_CONTROL_SIDE_COUNT; ++side)
    {
        CHECK(s_sent[stopped + side].data[0] == CANFD_CMD_ACTION && s_sent[stopped + side].data[4] == 0U);
        acknowledge(&s_sent[stopped + side], TEST_MOTOR_DISABLED, 0U, true);
    }
    ++s_ticks;
    refresh_motors(TEST_MOTOR_DISABLED);
    CANFD_AppProcessTx();
    CHECK(CANFD_AppModeStartVelocityTest());
}

static void test_velocity_switches_from_running_mode(void)
{
    mode_control_config_t config;
    mode_control_input_t input;
    uint32_t generation;

    init_app();
    CHECK(CANFD_AppModeConfigure(&s_demo));
    uint32_t enable = start_enable();
    acknowledge(&s_sent[enable], TEST_MOTOR_IDLE, 0U, true);
    acknowledge(&s_sent[enable + 1U], TEST_MOTOR_IDLE, 0U, true);
    s_ticks += 2U;
    refresh_motors(TEST_MOTOR_MIT);
    CANFD_AppProcessTx();
    CHECK(CANFD_AppGetModeSnapshot(&config, &input, &generation) && config.mode == MODE_DEMO);
    CHECK(CANFD_AppModeStartVelocityTest());
    CHECK(!CANFD_AppGetModeSnapshot(&config, &input, &generation));
    enable = start_enable();
    acknowledge(&s_sent[enable], TEST_MOTOR_IDLE, 0U, true);
    acknowledge(&s_sent[enable + 1U], TEST_MOTOR_IDLE, 0U, true);
    s_ticks += 2U;
    refresh_motors(TEST_MOTOR_IDLE);
    CANFD_AppProcessTx();
    CHECK(CANFD_AppGetModeSnapshot(&config, &input, &generation) && config.mode == MODE_VELOCITY_TEST);
}

static void test_manual_mit_neutral_and_exit(void)
{
    mode_control_config_t config;
    mode_control_input_t input;
    uint32_t generation;
    init_app();
    CHECK(!CANFD_AppModeStartManualMit());
    refresh_motors(TEST_MOTOR_DISABLED);
    CHECK(CANFD_AppModeStartManualMit());
    const uint32_t enable = start_enable();
    acknowledge(&s_sent[enable], TEST_MOTOR_IDLE, 0U, true);
    acknowledge(&s_sent[enable + 1U], TEST_MOTOR_IDLE, 0U, true);
    s_ticks += 2U;
    refresh_motors(TEST_MOTOR_IDLE);
    CANFD_AppProcessTx();
    CHECK(CANFD_AppGetModeSnapshot(&config, &input, &generation));
    CHECK(config.mode == MODE_MANUAL_MIT && config.maximum_torque_nm == 12.0F);
    CHECK(!ModeRegisters_Read(&config, &input, &generation));
    CHECK(!CANFD_AppReserveMotorUpdate());
    for (uint32_t tick = 0U; tick < 15U; tick++)
    {
        const uint32_t first = s_count;
        ++s_ticks;
        refresh_motors(TEST_MOTOR_MIT);
        CANFD_AppProcessTx();
        CHECK(s_count == first + 2U);
        CHECK(s_sent[first].id == 0x101U && s_sent[first + 1U].id == 0x102U);
        CHECK(s_sent[first].data[0] == CANFD_CMD_MIT && s_sent[first + 1U].data[0] == CANFD_CMD_MIT);
        for (uint8_t offset = 4U; offset < 24U; offset++)
        {
            CHECK(s_sent[first].data[offset] == 0U && s_sent[first + 1U].data[offset] == 0U);
        }
    }
    CHECK(CANFD_AppModeLeaveVelocityTest());
    check_stop();
}

static void test_sine_mode_handoff(void)
{
    mode_control_config_t config;
    mode_control_input_t input;
    mode_control_output_t output;
    const wear_output_t wear = {0};
    bsp_canfd_frame_t frames[MODE_CONTROL_SIDE_COUNT];
    uint32_t generation;

    init_app();
    inject_feedback(TEST_MOTOR_DISABLED, 0, 100000, 100000);
    CHECK(!CANFD_AppModeSelect(MODE_SINE_TEST, 1U));
    CHECK(CANFD_AppModeZeroJoints());
    complete_joint_zero();
    const uint32_t start = s_count;
    CHECK(CANFD_AppModeSelect(MODE_SINE_TEST, 1U));
    CANFD_AppProcessTx();
    CHECK(s_count == start + 2U && s_sent[start].data[4] == 0U && s_sent[start + 1U].data[4] == 0U);
    acknowledge(&s_sent[start], TEST_MOTOR_DISABLED, 0U, true);
    acknowledge(&s_sent[start + 1U], TEST_MOTOR_DISABLED, 0U, true);
    s_ticks += 2U;
    inject_feedback(TEST_MOTOR_DISABLED, 0, 0, 0);
    CANFD_AppProcessTx();
    const uint32_t enable = finish_sine_preparation(start + 2U);
    CHECK(s_sent[enable].data[4] == 1U && s_sent[enable + 1U].data[4] == 1U);
    acknowledge(&s_sent[enable], TEST_MOTOR_IDLE, 0U, true);
    acknowledge(&s_sent[enable + 1U], TEST_MOTOR_IDLE, 0U, true);
    s_ticks += 2U;
    inject_feedback(TEST_MOTOR_IDLE, 0, 0, 0);
    CANFD_AppProcessTx();
    CHECK(CANFD_AppGetModeSnapshot(&config, &input, &generation));
    CHECK(config.mode == MODE_SINE_TEST && !input.imu_valid);
    CHECK(input.sine_reference.valid);
    CHECK(input.sine_reference.center_rad[0] == 0.0F);
    CHECK(input.sine_reference.center_rad[1] == 0.0F);
    CHECK(fabsf(input.sine_reference.radians_per_joint_deg[1] - 0.01745329F) < 0.00001F);
    ModeControl_Reset();
    ModeActuator_Reset();
    const uint32_t sample_ms = s_ticks * 5U;
    CHECK(ModeControl_Step(&config, &input, sample_ms, &output));
    CHECK(ModeActuator_Build(&output, &wear, sample_ms, frames));
    CHECK(CANFD_AppCommitModeOutput(generation, sample_ms, frames));
    ++s_ticks;
    CANFD_AppProcessTx();
    CHECK(s_count == enable + 4U && s_sent[enable + 2U].data[0] == CANFD_CMD_MIT &&
          s_sent[enable + 3U].data[0] == CANFD_CMD_MIT);
    CHECK(memcmp(&s_sent[enable + 2U].data[4], &frames[0].data[4], 20U) == 0);
    CHECK(memcmp(&s_sent[enable + 3U].data[4], &frames[1].data[4], 20U) == 0);
    ++s_ticks;
    inject_feedback(TEST_MOTOR_MIT, 0, 107292, 0);
    CANFD_AppProcessTx();
    CHECK(s_count == enable + 5U);
    check_stop();
}

static uint32_t read_register(uint16_t address)
{
    bsp_canfd_frame_t request = received(MB_REQUEST_ID, 8U);
    bsp_canfd_frame_t reply;
    uint32_t value;

    request.data[0] = 1U;
    request.data[2] = (uint8_t)address;
    request.data[3] = (uint8_t)(address >> 8U);
    CHECK(MB_Receive(&request, &reply, s_ticks * 5U, false));
    CHECK(reply.data[1] == 0U);
    memcpy(&value, &reply.data[4], sizeof(value));
    return value;
}

static void start_manual_mit_running(void)
{
    init_app();
    refresh_motors(TEST_MOTOR_DISABLED);
    CHECK(CANFD_AppModeStartManualMit());
    const uint32_t enable = start_enable();
    acknowledge(&s_sent[enable], TEST_MOTOR_IDLE, 0U, true);
    acknowledge(&s_sent[enable + 1U], TEST_MOTOR_IDLE, 0U, true);
    s_ticks += 2U;
    refresh_motors(TEST_MOTOR_IDLE);
    CANFD_AppProcessTx();
    ++s_ticks;
    refresh_motors(TEST_MOTOR_MIT);
    CANFD_AppProcessTx();
    CHECK(s_sent[s_count - 1U].data[0] == CANFD_CMD_MIT);
}

static void test_panel_restore_defaults_stops_output(void)
{
    canfd_panel_state_t panel;
    uint32_t generation;
    start_manual_mit_running();
    CHECK(CANFD_AppEnterPanelStandby(&generation));
    check_stop();
    CHECK(CANFD_AppGetPanelState(&panel) && !panel.mode_selected && panel.generation == generation);
    ++s_ticks;
    CANFD_AppProcessTx();
    CHECK(read_register(MB_REG_CONTROL_PHASE) == 0U);
    CHECK(MB_Owner() == MB_OWNER_LOCAL);

    init_app();
    CHECK(CANFD_AppReservePriorityUpdate());
    CHECK(!CANFD_AppEnterPanelStandby(&generation));
}

static void test_manual_mit_abort_standby(void)
{
    const int32_t overspeed_mrpm = 600000;
    start_manual_mit_running();
    ++s_ticks;
    const bsp_canfd_frame_t right_mit = motor_feedback(1U, TEST_MOTOR_MIT, overspeed_mrpm, 0);
    inject(&right_mit);
    const uint32_t before_mit = s_count;
    CANFD_AppProcessTx();
    CHECK(s_count == before_mit + 2U && s_sent[before_mit].data[0] == CANFD_CMD_MIT &&
          s_sent[before_mit + 1U].data[0] == CANFD_CMD_MIT);
    CHECK(MB_Owner() == MB_OWNER_LOCAL);
    CHECK(read_register(MB_REG_MODE_STOP_REASON) == MB_MODE_STOP_NONE);

    ++s_ticks;
    const bsp_canfd_frame_t right_disabled = motor_feedback(1U, TEST_MOTOR_DISABLED, 0, 0);
    inject(&right_disabled);
    const uint32_t before_stop = s_count;
    s_idle = false;
    CANFD_AppProcessTx();
    CHECK(s_count == before_stop + 1U);
    check_stop();
    CHECK(read_register(MB_REG_MODE_STOP_REASON) == MB_MODE_STOP_MOTOR_STATE);
    CHECK(read_register(MB_REG_MODE_STOP_MS) == s_ticks * 5U);
    CHECK(read_register(MB_REG_MODE_STOP_RIGHT_MRPM) == 0U);
    CHECK(!CANFD_AppModeStartManualMit());

    const uint32_t before_standby = s_count;
    ++s_ticks;
    CANFD_AppProcessTx();
    CHECK(s_count == before_standby);
    s_idle = true;
    ++s_ticks;
    CANFD_AppProcessTx();
    acknowledge_standby_disable(before_standby);
    CHECK(MB_Owner() == MB_OWNER_LOCKED);

    bsp_canfd_frame_t query = received(MB_REQUEST_ID, 8U);
    query.data[0] = 1U;
    query.data[2] = (uint8_t)MB_REG_MODE_STOP_REASON;
    inject(&query);
    CHECK(s_sent[s_count - 1U].id == MB_RESPONSE_ID);
    s_ticks += 8U;
    refresh_motors(TEST_MOTOR_DISABLED);
    const uint32_t before_feedback = s_count;
    CANFD_AppProcessTx();
    CHECK(s_count == before_feedback + 2U);
    CHECK(s_sent[before_feedback].id == 0x341U && s_sent[before_feedback].data[0] == 0x07U);
    CHECK(s_sent[before_feedback + 1U].id == 0x342U && s_sent[before_feedback + 1U].data[0] == 0x07U);
    CHECK(MB_Owner() == MB_OWNER_LOCKED);
    CHECK(read_register(MB_REG_MODE_STOP_REASON) == MB_MODE_STOP_MOTOR_STATE);

    /* Older motor firmware may leave the feedback window closed after the read. */
    const uint32_t before_refresh = s_count;
    s_ticks += 3U;
    CANFD_AppProcessTx();
    acknowledge_standby_disable(before_refresh);
    CHECK(MB_Owner() == MB_OWNER_LOCKED);

    CHECK(CANFD_AppRequestPowerOff());
    const uint32_t before_power_off = s_count;
    s_ticks += 100U;
    CANFD_AppProcessTx();
    CHECK(s_count == before_power_off);
}

static void test_priority_update_preempts_manual_mit(void)
{
    start_manual_mit_running();
    const uint32_t before = s_count;
    CHECK(CANFD_AppReservePriorityUpdate());
    CHECK(s_count == before + 1U);
    check_stop();
    CHECK(!CANFD_AppPriorityUpdateReady());
    CHECK(!CANFD_AppModeStartManualMit());
    CHECK(!CANFD_AppRequestPowerOff());

    ++s_ticks;
    const bsp_canfd_frame_t left = motor_feedback(0U, TEST_MOTOR_DISABLED, 0, 0);
    const bsp_canfd_frame_t right = motor_feedback(1U, TEST_MOTOR_DISABLED, 0, 0);
    inject(&left);
    CHECK(!CANFD_AppPriorityUpdateReady());
    inject(&right);
    CHECK(CANFD_AppPriorityUpdateReady());
    CANFD_AppReleaseMotorUpdate();
    CHECK(MB_Owner() == MB_OWNER_LOCKED && !CANFD_AppPriorityUpdateReady());
    CHECK(!CANFD_AppModeStartManualMit());
}

static void test_priority_local_can_update_waits_for_stop(void)
{
    start_manual_mit_running();
    bsp_canfd_frame_t start = received(CANFD_LOCAL_UPDATE_REQUEST_ID, 32U);
    start.data[0] = CANFD_CMD_OTA_START;
    s_local_update_may_start = false;
    inject(&start);
    check_stop();
    CHECK(!s_local_update_may_start);
    CANFD_AppProcessTx();
    CHECK(!s_local_update_may_start);

    ++s_ticks;
    refresh_motors(TEST_MOTOR_DISABLED);
    CANFD_AppProcessTx();
    CHECK(s_local_update_may_start);
    CHECK(MB_Owner() == MB_OWNER_LOCKED);
}

static void test_manual_mit_abort_reason(void)
{
    start_manual_mit_running();
    s_idle = false;
    ++s_ticks;
    refresh_motors(TEST_MOTOR_MIT);
    CANFD_AppProcessTx();
    check_stop();
    CHECK(read_register(MB_REG_MODE_STOP_REASON) == MB_MODE_STOP_TX_BUSY);

    start_manual_mit_running();
    s_idle = false;
    s_ticks += 7U;
    CANFD_AppProcessTx();
    check_stop();
    CHECK(read_register(MB_REG_MODE_STOP_REASON) == MB_MODE_STOP_FEEDBACK_STALE);
}

static void test_posture_feedback_and_zero(void)
{
    canfd_posture_motor_feedback_t feedback;
    mode_control_config_t excessive = s_demo;
    init_app();
    CHECK(!CANFD_AppModeZeroJoints());
    CHECK(!CANFD_AppGetPostureFeedback(0U, &feedback));
    refresh_motors(TEST_MOTOR_DISABLED);
    CHECK(!CANFD_AppModeZeroJoints()); /* 30 rotor rpm is above the zeroing threshold. */
    s_ticks += 2U;
    inject_feedback(TEST_MOTOR_IDLE, 0, 100000, 100000);
    CHECK(!CANFD_AppModeZeroJoints());
    s_ticks += 2U;
    inject_feedback(TEST_MOTOR_DISABLED, 0, 100000, 100000);
    CHECK(CANFD_AppModeZeroJoints());
    CHECK(read_register(MB_REG_JOINT_ZERO_VALID) == 0U);
    complete_joint_zero();
    CHECK(read_register(MB_REG_JOINT_ZERO_VALID) == 1U);
    CHECK(CANFD_AppGetPostureFeedback(s_ticks * 5U, &feedback));
    const uint32_t saved_calibration = feedback.calibration_generation;
    const canfd_mode_posture_t posture = { .sample_ms = s_ticks * 5U, .ai_mode = MODE_SOFT };
    CHECK(CANFD_AppModeZeroJoints());
    complete_joint_zero();
    CHECK(!CANFD_AppPublishPosture(&posture, saved_calibration));
    CHECK(read_register(MB_REG_POSTURE_VALID) == 0U);
    const uint32_t first_query = s_count;
    s_ticks += 8U;
    inject_feedback(TEST_MOTOR_DISABLED, 0, 0, 0);
    CANFD_AppProcessTx();
    CHECK(s_count == first_query + 2U);
    CHECK(s_sent[first_query].id == 0x341U && s_sent[first_query].data[1] == 0x0FU);
    CHECK(s_sent[first_query + 1U].id == 0x342U && s_sent[first_query + 1U].data[1] == 0x0FU);
    excessive.maximum_torque_nm = S2_ASSIST_MAX_TORQUE_NM + 1.0F;
    CHECK(!CANFD_AppModeConfigure(&excessive));

    s_ticks += 2U;
    const bsp_canfd_frame_t left = motor_feedback(0U, TEST_MOTOR_DISABLED, 0, 100000);
    const bsp_canfd_frame_t right = motor_feedback(1U, TEST_MOTOR_DISABLED, 0, 100000);
    CHECK(s_rx(&left, s_rx_user));
    CHECK(s_rx(&right, s_rx_user));
    s_ticks += 7U;
    CANFD_AppProcessRx();
    CHECK(!CANFD_AppGetPostureFeedback(s_ticks * 5U, &feedback));
}

static void test_joint_zero_refusal_and_legacy_feedback(void)
{
    init_app();
    canfd_panel_state_t panel;
    bsp_canfd_frame_t frame = motor_feedback(0U, TEST_MOTOR_DISABLED, 0, 0);
    frame.data[0] = CANFD_CMD_FAST_STATUS;
    inject(&frame);
    ++s_ticks;
    frame = motor_feedback(1U, TEST_MOTOR_DISABLED, 0, 0);
    inject(&frame);
    CHECK(!CANFD_AppModeZeroJoints());
    ++s_ticks;
    inject_feedback(TEST_MOTOR_DISABLED, 0, 9000, -7000);
    CHECK(CANFD_AppModeZeroAndStartStrong(3U));
    const uint32_t first = s_count;
    CANFD_AppProcessTx();
    CHECK(s_count == first + 2U);
    acknowledge(&s_sent[first], TEST_MOTOR_DISABLED, 0U, true);
    acknowledge(&s_sent[first + 1U], TEST_MOTOR_DISABLED, 4U, true);
    ++s_ticks;
    inject_feedback(TEST_MOTOR_DISABLED, 0, 0, -7000);
    CANFD_AppProcessTx();
    CHECK(CANFD_AppGetPanelState(&panel) && panel.joint_zero == CANFD_JOINT_ZERO_FAILED &&
          !panel.mode_selected);
    acknowledge_standby_disable(first + 2U);
    CHECK(read_register(MB_REG_JOINT_ZERO_VALID) == 0U);
    CHECK(!CANFD_AppModeConfigure(&s_demo));
    CHECK(CANFD_AppModeZeroJoints());
    complete_joint_zero();

    bsp_canfd_frame_t slow = received(0x281U, 32U);
    slow.dlc = 13U;
    slow.data[0] = CANFD_CMD_SLOW_STATUS;
    slow.data[1] = TEST_MOTOR_DISABLED;
    slow.data[12] = 1U;
    put_word(&slow.data[4], 1000U);
    inject(&slow);
    put_word(&slow.data[4], 10U);
    inject(&slow);
    CHECK(CANFD_AppGetPanelState(&panel) && panel.joint_zero == CANFD_JOINT_ZERO_FAILED);
    CHECK(read_register(MB_REG_JOINT_ZERO_VALID) == 0U);
}

static void test_motor_load_registers(void)
{
    init_app();
    CHECK(read_register(MB_REG_MOTOR_LOAD_VALID) == 0U);

    s_ticks = 10U;
    bsp_canfd_frame_t left = motor_feedback(0U, TEST_MOTOR_DISABLED, 0, 0);
    bsp_canfd_frame_t right = motor_feedback(1U, TEST_MOTOR_DISABLED, 0, 0);
    left.data[22] = 0x06U;
    left.data[23] = 0xFFU; /* Valid signed 15-bit value: -250. */
    right.data[22] = 0x7DU;
    right.data[23] = 0x80U; /* Valid +125. */
    inject(&left);
    inject(&right);
    CANFD_AppProcessTx();
    CHECK(read_register(MB_REG_MOTOR_LOAD_LEFT_CNM) == (uint32_t)(int32_t)-250);
    CHECK(read_register(MB_REG_MOTOR_LOAD_RIGHT_CNM) == 125U);
    CHECK(read_register(MB_REG_MOTOR_LOAD_VALID) == (MB_MOTOR_LOAD_LEFT_VALID | MB_MOTOR_LOAD_RIGHT_VALID));

    ++s_ticks;
    right = motor_feedback(1U, TEST_MOTOR_DISABLED, 0, 0);
    right.data[23] = 0x80U; /* A valid zero is different from an invalid estimate. */
    inject(&right);
    CANFD_AppProcessTx();
    CHECK(read_register(MB_REG_MOTOR_LOAD_RIGHT_CNM) == 0U);
    CHECK(read_register(MB_REG_MOTOR_LOAD_VALID) == (MB_MOTOR_LOAD_LEFT_VALID | MB_MOTOR_LOAD_RIGHT_VALID));

    s_ticks += 5U;
    CANFD_AppProcessTx();
    CHECK(read_register(MB_REG_MOTOR_LOAD_LEFT_CNM) == 0U);
    CHECK(read_register(MB_REG_MOTOR_LOAD_VALID) == MB_MOTOR_LOAD_RIGHT_VALID);

    ++s_ticks;
    right = motor_feedback(1U, TEST_MOTOR_DISABLED, 0, 0);
    inject(&right);
    CANFD_AppProcessTx();
    CHECK(read_register(MB_REG_MOTOR_LOAD_VALID) == 0U);
}

static void test_passive_gait_observation(void)
{
    canfd_panel_state_t panel;
    gait_phase_input_t input;
    uint32_t generation;
    init_app();
    s_ticks = 100U;
    CANFD_AppProcessTx();
    acknowledge_standby_disable(0U);
    CHECK(CANFD_AppSetGaitObservation(true));
    CHECK(CANFD_AppGetPanelState(&panel) && panel.mode_selected && panel.gait_observing &&
          panel.mode == MODE_VELOCITY_TEST);
    CHECK(CANFD_AppReadGait(&input, &generation) == GAIT_PHASE_WAITING);
    inject_feedback(TEST_MOTOR_DISABLED, 96000, 37000, -37000);
    const canfd_imu_telemetry_t imu = {.sample_ms = s_ticks * 5U, .accel_mg = {1, 2, 1000}};
    CHECK(CANFD_AppPublishImuTelemetry(&imu));
    CHECK(CANFD_AppReadGait(&input, &generation) == GAIT_PHASE_READY);
    CHECK(input.joint_rad[0] < 0.0F && input.joint_rad[1] < 0.0F);
    CHECK(input.joint_rad_s[0] < 0.0F && input.joint_rad_s[1] > 0.0F && input.accel_mg[2] == 1000);
    CHECK(!CANFD_AppModeConfigure(&s_demo));
    const uint32_t sent = s_count;
    CANFD_AppProcessTx();
    CHECK(s_count == sent);
    s_update = true;
    CHECK(!CANFD_AppReserveMotorUpdate());
    CHECK(CANFD_AppGetPanelState(&panel) && panel.gait_observing);
    s_update = false;
    CHECK(CANFD_AppReserveMotorUpdate());
    CHECK(CANFD_AppReadGait(&input, &generation) == GAIT_PHASE_OFF);
    CHECK(CANFD_AppGetPanelState(&panel) && !panel.mode_selected && !panel.gait_observing);
    CHECK(!CANFD_AppSetGaitObservation(true));
    CANFD_AppReleaseMotorUpdate();
    CHECK(CANFD_AppReadGait(&input, &generation) == GAIT_PHASE_OFF);
}

static void test_gait_assist_can_cutoff(void)
{
    gait_phase_input_t input = {0};
    uint32_t generation;
    init_app();
    s_ticks = 100U;
    CANFD_AppProcessTx();
    acknowledge_standby_disable(0U);
    CHECK(!CANFD_AppStartGaitAssist());
    CHECK(CANFD_AppSetGaitObservation(true));
    CHECK(!CANFD_AppStartGaitAssist());
    ++s_ticks;
    inject_feedback(TEST_MOTOR_DISABLED, 0, 0, 0);
    CHECK(CANFD_AppModeZeroJoints());
    complete_joint_zero();
    canfd_imu_telemetry_t imu = {.sample_ms = s_ticks * 5U, .accel_mg = {0, 0, 1000}};
    CHECK(CANFD_AppPublishImuTelemetry(&imu));
    CHECK(CANFD_AppReadGait(&input, &generation) == GAIT_PHASE_READY);
    gait_phase_result_t gait = {.time_ms = input.time_ms, .state = GAIT_PHASE_READY, .walking = 0.02F};
    CANFD_AppWriteGait(generation, &gait);
    CHECK(CANFD_AppStartGaitAssist());
    const uint32_t enable = start_enable();
    acknowledge(&s_sent[enable], TEST_MOTOR_IDLE, 0U, true);
    acknowledge(&s_sent[enable + 1U], TEST_MOTOR_IDLE, 0U, true);
    s_ticks += 2U;
    inject_feedback(TEST_MOTOR_IDLE, 96000, 0, 0);
    CANFD_AppProcessTx();
    imu.sample_ms = s_ticks * 5U;
    CHECK(CANFD_AppPublishImuTelemetry(&imu));
    CHECK(CANFD_AppReadGait(&input, &generation) == GAIT_PHASE_READY);
    gait.time_ms = input.time_ms;
    gait.walking = 0.99F;
    gait.phase[0] = 0.64F;
    gait.phase[1] = 0.20F;
    gait.phase[2] = 0.10F;
    CANFD_AppWriteGait(generation, &gait);
    const mode_command_registers_t commands[2] = {
        {.torque_nm = S2_GAIT_ASSIST_PEAK_NM}, {.torque_nm = S2_GAIT_ASSIST_PEAK_NM}
    };
    const mode_control_output_t mode = {.produced_ms = input.time_ms, .valid = true};
    CHECK(ModeRegisters_WriteControl(generation, &mode, commands));
    const uint32_t first = s_count;
    CANFD_AppProcessTx();
    CHECK(s_count == first + 2U);
    float torque[2];
    memcpy(&torque[0], &s_sent[first].data[4], sizeof(float));
    memcpy(&torque[1], &s_sent[first + 1U].data[4], sizeof(float));
    CHECK(s_sent[first].data[0] == CANFD_CMD_MIT && fabsf(torque[0] - S2_GAIT_ASSIST_PEAK_NM) < 0.001F);
    CHECK(s_sent[first + 1U].data[0] == CANFD_CMD_MIT && torque[1] == torque[0]);
    ++s_ticks;
    const bsp_canfd_frame_t left_flexion = motor_feedback(0U, TEST_MOTOR_MIT, 96000, 0);
    const bsp_canfd_frame_t right_reversal = motor_feedback(1U, TEST_MOTOR_MIT, -96000, 0);
    inject(&left_flexion);
    inject(&right_reversal);
    CANFD_AppProcessTx();
    CHECK(s_count == first + 4U);
    memcpy(&torque[0], &s_sent[first + 2U].data[4], sizeof(float));
    memcpy(&torque[1], &s_sent[first + 3U].data[4], sizeof(float));
    CHECK(torque[0] == 0.0F && torque[1] == 0.0F);
    CHECK(CANFD_AppModeLeaveVelocityTest());
    check_stop();
}

static void test_vin_registers(void)
{
    canfd_panel_state_t panel;
    init_app();
    CHECK(read_register(MB_REG_VIN_ADC_STATUS) == BSP_VIN_ADC_UNINITIALIZED);
    CHECK(CANFD_AppGetPanelState(&panel) && !panel.battery_valid);
    CHECK(CANFD_AppPublishVin(16000U, 1805U, BSP_VIN_ADC_VALID));
    CHECK(read_register(MB_REG_VIN_MV) == 16000U);
    CHECK(read_register(MB_REG_VIN_ADC_RAW) == 1805U);
    CHECK(read_register(MB_REG_VIN_ADC_STATUS) == BSP_VIN_ADC_VALID);
    CHECK(CANFD_AppGetPanelState(&panel) && panel.battery_valid && panel.voltage_cv == 1600U);
    refresh_motors(TEST_MOTOR_DISABLED);
    CHECK(CANFD_AppGetPanelState(&panel) && panel.battery_valid && panel.voltage_cv == 1600U);
    CHECK(CANFD_AppPublishVin(0U, 0U, BSP_VIN_ADC_DIVIDER_OUT_OF_RANGE));
    CHECK(read_register(MB_REG_VIN_MV) == 0U);
    CHECK(read_register(MB_REG_VIN_ADC_STATUS) == BSP_VIN_ADC_DIVIDER_OUT_OF_RANGE);
    CHECK(CANFD_AppGetPanelState(&panel) && panel.battery_valid && panel.voltage_cv == 1500U);
    CHECK(CANFD_AppPublishVin(16000U, 1805U, BSP_VIN_ADC_VALID));
    s_ticks += 201U;
    refresh_motors(TEST_MOTOR_DISABLED);
    CHECK(CANFD_AppGetPanelState(&panel) && panel.battery_valid && panel.voltage_cv == 1500U);
}

static void test_battery_source_priority(void)
{
    canfd_panel_state_t panel;
    init_app();
    CHECK(CANFD_AppGetPanelState(&panel) && !panel.battery_valid && !panel.battery_from_gauge);

    CHECK(CANFD_AppPublishBattery(true, 0U, false, 0));
    CHECK(CANFD_AppGetPanelState(&panel) && panel.battery_valid && panel.battery_from_gauge &&
          (panel.battery_percent == 0U) && (panel.voltage_cv == 0U));

    refresh_motors(TEST_MOTOR_DISABLED);
    CHECK(CANFD_AppPublishVin(16000U, 1805U, BSP_VIN_ADC_VALID));
    CHECK(CANFD_AppPublishBattery(true, 67U, true, -325));
    CHECK(!CANFD_AppPublishBattery(true, 101U, false, 0));
    CANFD_AppProcessTx();
    CHECK(read_register(MB_REG_BMS_SOC_PERCENT) == 67U);
    CHECK(read_register(MB_REG_BMS_CURRENT_MA) == (uint32_t)(int32_t)-325);
    CHECK(read_register(MB_REG_BMS_VALID) == (MB_BMS_SOC_VALID | MB_BMS_CURRENT_VALID));
    CHECK(CANFD_AppGetPanelState(&panel) && panel.battery_from_gauge &&
          (panel.battery_percent == 67U) && (panel.voltage_cv == 1600U));

    CHECK(CANFD_AppPublishBattery(false, 0U, true, 0));
    CANFD_AppProcessTx();
    CHECK(read_register(MB_REG_BMS_CURRENT_MA) == 0U);
    CHECK(read_register(MB_REG_BMS_VALID) == MB_BMS_CURRENT_VALID);
    CHECK(CANFD_AppGetPanelState(&panel) && panel.battery_valid && !panel.battery_from_gauge &&
          (panel.battery_percent == 89U) && (panel.voltage_cv == 1600U));

    CHECK(CANFD_AppPublishBattery(true, 100U, false, 0));
    s_ticks += 301U;
    refresh_motors(TEST_MOTOR_DISABLED);
    CANFD_AppProcessTx();
    CHECK(read_register(MB_REG_BMS_SOC_PERCENT) == 0U);
    CHECK(read_register(MB_REG_BMS_VALID) == 0U);
    CHECK(CANFD_AppGetPanelState(&panel) && panel.battery_valid && !panel.battery_from_gauge &&
          (panel.battery_percent == 64U) && (panel.voltage_cv == 1500U));
    s_ticks += 201U;
    CHECK(CANFD_AppGetPanelState(&panel) && !panel.battery_valid && !panel.battery_from_gauge);
}

static void motor_ota_slow_status(uint8_t node, uint32_t version)
{
    bsp_canfd_frame_t slow = received(0x280U + node, 32U);
    slow.dlc = 13U;
    slow.data[0] = CANFD_CMD_SLOW_STATUS;
    slow.data[1] = TEST_MOTOR_DISABLED;
    slow.data[2] = (uint8_t)s_ticks;
    slow.data[3] = (uint8_t)(s_ticks >> 8U);
    slow.data[12] = node;
    put_word(&slow.data[4], s_ticks * 5U);
    put_word(&slow.data[8], version);
    inject(&slow);
}

static void ack_motor_ota(const bsp_canfd_frame_t *request)
{
    bsp_canfd_frame_t ack = received(request->id + 0x80U, 16U);
    ack.dlc = 10U;
    ack.data[0] = CANFD_CMD_OTA_ACK;
    ack.data[1] = request->data[0];
    memcpy(&ack.data[2], &request->data[2], 6U);
    if (request->data[0] == CANFD_CMD_OTA_DATA)
    {
        memcpy(&ack.data[8], &request->data[8], 4U);
    }
    inject(&ack);
}

static void ack_ota_setup_frame(uint32_t id, uint8_t command)
{
    s_count = 0U;
    CANFD_AppProcessTx();
    CHECK(s_count == 1U && s_sent[0].id == id && s_sent[0].data[0] == command);
    ack_motor_ota(&s_sent[0]);
}

static void forward_motor_package(const uint8_t *image, uint32_t size, uint32_t version)
{
    uint32_t offset[2] = {0U};
    uint8_t activated = 0U;
    ++s_ticks;
    refresh_motors(TEST_MOTOR_DISABLED);
    motor_ota_slow_status(1U, version - 1U);
    motor_ota_slow_status(2U, version - 1U);
    TuyaMotorOta_Service(s_ticks * 5U + 25100U);
    ack_ota_setup_frame(0x401U, CANFD_CMD_OTA_START);
    s_ticks += 2U;
    ack_ota_setup_frame(0x401U, CANFD_CMD_OTA_ERASE);
    ++s_ticks;
    ack_ota_setup_frame(0x402U, CANFD_CMD_OTA_START);
    s_ticks += 2U;
    ack_ota_setup_frame(0x402U, CANFD_CMD_OTA_ERASE);
    s_count = 0U;
    CANFD_AppProcessOTATx();
    CHECK(s_count == 2U);
    CHECK(s_sent[0].id == 0x401U && s_sent[1].id == 0x402U);
    CHECK(s_sent[0].data[0] == CANFD_CMD_OTA_DATA && s_sent[1].data[0] == CANFD_CMD_OTA_DATA);

    /* DATA ACKs advance without another RTOS tick. Flash commands use periodic TX. */
    for (uint32_t step = 0U; (step < 20U) && TuyaMotorOta_IsForwarding(); ++step)
    {
        const uint32_t count = s_count;
        for (uint32_t sent = 0U; sent < count; ++sent)
        {
            const bsp_canfd_frame_t frame = s_sent[sent];
            CHECK((frame.id == 0x401U) || (frame.id == 0x402U));
            const uint8_t side = (uint8_t)(frame.id - 0x401U);
            if (frame.data[0] == CANFD_CMD_OTA_DATA)
            {
                const uint8_t chunk = frame.data[12];
                CHECK((chunk > 0U) && (chunk <= (size - offset[side])));
                CHECK(memcmp(&frame.data[14], &image[offset[side]], chunk) == 0);
                offset[side] += chunk;
            }
            const uint32_t before_ack = s_ota_tx_notifications;
            ack_motor_ota(&frame);
            CHECK(s_ota_tx_notifications == before_ack + 1U);
            if (frame.data[0] == CANFD_CMD_OTA_ACTIVATE)
            {
                CHECK(offset[side] == size);
                motor_ota_slow_status((uint8_t)(side + 1U), version);
                activated |= (uint8_t)(1U << side);
            }
        }
        TuyaMotorOta_Service(s_ticks * 5U + 25100U);
        s_count = 0U;
        CANFD_AppProcessOTATx();
        if ((s_count == 0U) && TuyaMotorOta_IsForwarding())
        {
            CHECK(offset[0] == size && offset[1] == size);
            s_ticks += 2U;
            CANFD_AppProcessTx();
        }
    }
    CHECK(activated == CANFD_MOTOR_UPDATE_BOTH);
    CHECK(!TuyaMotorOta_IsForwarding() && MB_Owner() == MB_OWNER_LOCKED);
}

static bool read_rollback_image(uint32_t offset, uint8_t *data, uint32_t length, void *user)
{
    (void)user;
    return bsp_flash_read(OTA_UPDATE_BASE + offset, data, length) == BSP_FLASH_OK;
}

static void test_upgrade_reservation_with_standby_disable(void)
{
    init_app();
    s_ticks = 100U;
    CANFD_AppProcessTx();
    canfd_master_node_status_t left;
    canfd_master_node_status_t right;
    CHECK(CANFD_MasterGetNode(1U, &left) && left.transaction == CANFD_MASTER_WAITING &&
          MB_ControlOwnsTransaction(1U, left.last_command_sequence));
    CHECK(CANFD_MasterGetNode(2U, &right) && right.transaction == CANFD_MASTER_WAITING &&
          MB_ControlOwnsTransaction(2U, right.last_command_sequence));
    CHECK(CANFD_AppReserveMotorUpdate());
    CHECK(!CANFD_AppReserveMotorUpdate());
    CHECK(CANFD_MasterGetNode(1U, &left) && left.transaction == CANFD_MASTER_WAITING);
    CHECK(CANFD_MasterGetNode(2U, &right) && right.transaction == CANFD_MASTER_WAITING);
    acknowledge_standby_disable(0U);
    CANFD_AppReleaseMotorUpdate();

    bsp_canfd_frame_t request;
    CHECK(CANFD_MasterBuildParameterRead(3U, 1U, 0U, &request));
    CHECK(CANFD_MasterSubmit(&request, false, 0U, s_ticks * 5U));
    CHECK(!CANFD_AppReserveMotorUpdate());
}

static void test_reserved_motor_rollback_policy(void)
{
    const canfd_master_image_t older = {
        .session = 1U,
        .size = 256U,
        .version = 0x00010000U,
        .read = read_rollback_image,
    };
    init_app();
    ++s_ticks;
    refresh_motors(TEST_MOTOR_DISABLED);
    motor_ota_slow_status(1U, 0x00010004U);
    motor_ota_slow_status(2U, 0x00010004U);
    CHECK(CANFD_AppReserveMotorUpdate());

    const canfd_motor_update_result_t bluetooth =
        CANFD_AppStartReservedMotorUpdate(CANFD_MOTOR_UPDATE_BOTH, &older, false, false);
    CHECK(bluetooth.rejected == CANFD_MOTOR_UPDATE_BOTH && bluetooth.started == 0U);

    const canfd_motor_update_result_t swd =
        CANFD_AppStartReservedMotorUpdate(CANFD_MOTOR_UPDATE_BOTH, &older, false, true);
    CHECK(swd.started == CANFD_MOTOR_UPDATE_BOTH && swd.rejected == 0U);
    canfd_master_ota_status_t status = {0};
    CHECK(CANFD_AppGetMotorUpdateStatus(CANFD_MOTOR_UPDATE_LEFT, &status) &&
          status.command == CANFD_CMD_OTA_START && status.state == CANFD_OTA_RUNNING);
    CHECK(CANFD_AppGetMotorUpdateStatus(CANFD_MOTOR_UPDATE_RIGHT, &status) &&
          status.command == CANFD_CMD_OTA_START && status.state == CANFD_OTA_RUNNING);
}

static void test_tuya_motor_ota(void)
{
    enum { HEADER_BYTES = 32U, IMAGE_BYTES = 240U, FILE_BYTES = HEADER_BYTES + IMAGE_BYTES };
    const uint32_t version = 0x00010002U;
    const uint8_t start[] = {0U, 0U, (uint8_t)(FILE_BYTES >> 8U), (uint8_t)(FILE_BYTES & 0xFFU),
                             TUYA_MOTOR_OTA_LEFT_CHANNEL, 0U, 0U, 0U};
    uint8_t first[TUYA_MOTOR_OTA_OFFSET_BYTES + TUYA_MOTOR_OTA_CHUNK] = {0};
    uint8_t last[TUYA_MOTOR_OTA_OFFSET_BYTES + FILE_BYTES - TUYA_MOTOR_OTA_CHUNK] = {0U, 0U, 1U, 0U};
    const uint8_t end[] = {0U, 0U, (uint8_t)(FILE_BYTES >> 8U), (uint8_t)(FILE_BYTES & 0xFFU)};
    uint8_t image[IMAGE_BYTES];
    uint8_t *const header = &first[TUYA_MOTOR_OTA_OFFSET_BYTES];
    const bsp_canfd_frame_t local_update = received(CANFD_LOCAL_UPDATE_REQUEST_ID, 32U);
    init_app();
    CHECK(!TuyaMotorOta_Handle(TUYA_MOTOR_OTA_START, start, sizeof(end), 0U));
    CHECK(CANFD_AppPublishBattery(true, 47U, false, 0));

    memset(image, 0x31U, sizeof(image));
    put_word(&image[0], OTA_SRAM_END);
    put_word(&image[4], 0x8009U);
    memcpy(header, "S2MO", 4U);
    header[4] = 1U;
    header[5] = 3U;
    put_word(&header[8], IMAGE_BYTES);
    put_word(&header[12], version);
    put_word(&header[16], OTA_CRC32(image, sizeof(image)));
    put_word(&header[28], OTA_CRC32(header, 28U));
    memcpy(&header[HEADER_BYTES], image, TUYA_MOTOR_OTA_CHUNK - HEADER_BYTES);
    memcpy(&last[TUYA_MOTOR_OTA_OFFSET_BYTES], &image[TUYA_MOTOR_OTA_CHUNK - HEADER_BYTES],
           FILE_BYTES - TUYA_MOTOR_OTA_CHUNK);

    CHECK(TuyaMotorOta_Handle(TUYA_MOTOR_OTA_START, start, sizeof(start), 0U));
    CHECK(!TuyaMotorOta_Handle(TUYA_MOTOR_OTA_DATA, first, sizeof(first), 1U));
    ++s_ticks;
    refresh_motors(TEST_MOTOR_DISABLED);
    CHECK(!TuyaMotorOta_Handle(TUYA_MOTOR_OTA_DATA, first, sizeof(first), 1U));
    CHECK(TuyaMotorOta_Handle(TUYA_MOTOR_OTA_START, start, sizeof(end), 2U));
    s_local_update_may_start = true;
    inject(&local_update);
    CHECK(!s_local_update_may_start && !CANFD_AppLocalAlgorithmEnabled() && !CANFD_AppModeZeroJoints());
    TuyaMotorOta_Service(25000U);
    CHECK(MB_Owner() == MB_OWNER_LOCKED);

    CHECK(TuyaMotorOta_Handle(TUYA_MOTOR_OTA_START, start, sizeof(end), 25010U));
    const uint32_t before_confirm = s_update_erase_count;
    CHECK(!TuyaMotorOta_Handle(TUYA_MOTOR_OTA_DATA, first, sizeof(first), 25011U));
    CHECK(s_update_erase_count == before_confirm);
    ++s_ticks;
    refresh_motors(TEST_MOTOR_DISABLED);
    CHECK(TuyaMotorOta_Handle(TUYA_MOTOR_OTA_DATA, first, sizeof(first), 25011U));
    last[TUYA_MOTOR_OTA_OFFSET_BYTES] ^= 1U;
    CHECK(TuyaMotorOta_Handle(TUYA_MOTOR_OTA_DATA, last, sizeof(last), 25012U));
    CHECK(!TuyaMotorOta_Handle(TUYA_MOTOR_OTA_DATA, end, sizeof(end), 25013U));
    CHECK(!TuyaMotorOta_IsForwarding() && MB_Owner() == MB_OWNER_LOCKED);
    last[TUYA_MOTOR_OTA_OFFSET_BYTES] ^= 1U;

    CHECK(TuyaMotorOta_Handle(TUYA_MOTOR_OTA_START, start, sizeof(end), 25020U));
    ++s_ticks;
    refresh_motors(TEST_MOTOR_DISABLED);
    CHECK(!TuyaMotorOta_Handle(TUYA_MOTOR_OTA_DATA, last, sizeof(last), 25021U));
    const uint32_t erase_before = s_update_erase_count;
    CHECK(TuyaMotorOta_Handle(TUYA_MOTOR_OTA_DATA, first, sizeof(first), 25022U));
    CHECK(TuyaMotorOta_Handle(TUYA_MOTOR_OTA_DATA, first, sizeof(first), 25023U));
    CHECK(s_update_erase_count == erase_before + 1U);
    CHECK(!TuyaMotorOta_Handle(TUYA_MOTOR_OTA_DATA, end, sizeof(end), 25024U));
    CHECK(TuyaMotorOta_Handle(TUYA_MOTOR_OTA_DATA, last, sizeof(last), 25025U));
    CHECK(TuyaMotorOta_Handle(TUYA_MOTOR_OTA_DATA, end, sizeof(end), 25026U));
    CHECK(TuyaMotorOta_Handle(TUYA_MOTOR_OTA_DATA, end, sizeof(end), 25027U));
    CHECK(TuyaMotorOta_IsForwarding());
    forward_motor_package(image, sizeof(image), version);
    inject(&local_update);
    CHECK(!s_local_update_may_start);
    CHECK(MB_Owner() == MB_OWNER_LOCKED);
}

static void test_panel_zero_starts_strong(void)
{
    canfd_posture_motor_feedback_t feedback;
    mode_control_config_t config;
    mode_control_input_t input;
    uint32_t generation;

    init_app();
    s_ticks = 100U;
    CANFD_AppProcessTx();
    CHECK(s_count == 2U);
    acknowledge(&s_sent[0], TEST_MOTOR_DISABLED, 0U, true);
    acknowledge(&s_sent[1], TEST_MOTOR_DISABLED, 0U, true);
    s_ticks += 2U;
    refresh_motors(TEST_MOTOR_DISABLED);
    CHECK(!CANFD_AppModeZeroAndStartStrong(3U));
    ++s_ticks;
    inject_feedback(TEST_MOTOR_DISABLED, 0, 460000, -120000);
    CHECK(CANFD_AppModeZeroAndStartStrong(3U));
    CHECK(read_register(MB_REG_POSTURE_VALID) == 0U);
    complete_joint_zero();

    s_ticks += 6U;
    inject_feedback(TEST_MOTOR_DISABLED, 0, 0, 0);
    CHECK(CANFD_AppGetPostureFeedback(s_ticks * 5U, &feedback));
    const canfd_mode_posture_t posture = {.sample_ms = s_ticks * 5U, .ai_mode = MODE_SOFT};
    CHECK(CANFD_AppPublishPosture(&posture, feedback.calibration_generation));
    const uint32_t enable = start_enable();
    acknowledge(&s_sent[enable], TEST_MOTOR_IDLE, 0U, true);
    acknowledge(&s_sent[enable + 1U], TEST_MOTOR_IDLE, 0U, true);
    s_ticks += 2U;
    inject_feedback(TEST_MOTOR_IDLE, 0, 0, 0);
    CANFD_AppProcessTx();
    CHECK(CANFD_AppGetModeSnapshot(&config, &input, &generation));
    CHECK(config.mode == MODE_STRONG && config.gear == 3U && input.imu_valid);
    CHECK(fabsf(input.position_deg[0]) < 0.01F && fabsf(input.position_deg[1]) < 0.01F);

    /* Native joint degrees are consumed directly, with the left/right orientation. */
    ++s_ticks;
    const bsp_canfd_frame_t left = motor_feedback(0U, TEST_MOTOR_MIT, 96000, 90000);
    const bsp_canfd_frame_t right = motor_feedback(1U, TEST_MOTOR_MIT, -96000, -90000);
    inject(&left);
    inject(&right);
    CANFD_AppProcessTx();
    CHECK(CANFD_AppGetModeSnapshot(&config, &input, &generation));
    CHECK(fabsf(input.position_deg[0] + 90.0F) < 0.01F && fabsf(input.position_deg[1] + 90.0F) < 0.01F);
    CHECK(fabsf(input.velocity_rpm[0] + 10.0F) < 0.01F && fabsf(input.velocity_rpm[1] + 10.0F) < 0.01F);
    const uint32_t left_bits = read_register(MB_FEEDBACK_LEFT_BASE + 10U);
    const uint32_t right_bits = read_register(MB_FEEDBACK_RIGHT_BASE + 10U);
    float left_joint_deg;
    float right_joint_deg;
    memcpy(&left_joint_deg, &left_bits, sizeof(left_joint_deg));
    memcpy(&right_joint_deg, &right_bits, sizeof(right_joint_deg));
    CHECK(fabsf(left_joint_deg + 90.0F) < 0.01F && fabsf(right_joint_deg + 90.0F) < 0.01F);
}

static void test_panel_zero_expires_without_posture(void)
{
    canfd_posture_motor_feedback_t feedback;
    canfd_panel_state_t panel;

    init_app();
    s_ticks = 100U;
    CANFD_AppProcessTx();
    CHECK(s_count == 2U);
    acknowledge(&s_sent[0], TEST_MOTOR_DISABLED, 0U, true);
    acknowledge(&s_sent[1], TEST_MOTOR_DISABLED, 0U, true);
    s_ticks += 2U;
    inject_feedback(TEST_MOTOR_DISABLED, 0, 460000, -120000);
    CHECK(CANFD_AppModeZeroAndStartStrong(3U));
    complete_joint_zero();

    s_ticks += 601U;
    inject_feedback(TEST_MOTOR_DISABLED, 0, 0, 0);
    CANFD_AppProcessTx();
    CHECK(CANFD_AppGetPostureFeedback(s_ticks * 5U, &feedback));
    const canfd_mode_posture_t posture = {.sample_ms = s_ticks * 5U, .ai_mode = MODE_SOFT};
    CHECK(CANFD_AppPublishPosture(&posture, feedback.calibration_generation));
    CANFD_AppProcessTx();
    CHECK(CANFD_AppGetPanelState(&panel) && !panel.mode_selected);
    CHECK(read_register(MB_REG_JOINT_ZERO_VALID) == 1U);
}

static void test_fused_assist(void)
{
    enum { SAMPLE_TICKS = IMU_ATTITUDE_PERIOD_MS * configTICK_RATE_HZ / 1000U };
    const imu_attitude_t attitude = {.roll_deg = 2.0F, .pitch_deg = 3.0F};
    x1_posture_state_t recognizer;
    x1_posture_result_t recognized = {0};
    canfd_posture_motor_feedback_t feedback = {0};
    canfd_mode_posture_t posture = {.roll_deg = 2.0F, .pitch_deg = 3.0F};
    mode_control_config_t config;
    mode_control_input_t input;
    wear_output_t wear = {0};
    uint32_t generation;
    bool produced_assist = false;

    init_app();
    s_ticks = 100U;
    CANFD_AppProcessTx();
    CHECK(s_count == 2U);
    acknowledge(&s_sent[0], TEST_MOTOR_DISABLED, 0U, true);
    acknowledge(&s_sent[1], TEST_MOTOR_DISABLED, 0U, true);
    s_ticks += 2U;
    inject_feedback(TEST_MOTOR_DISABLED, 0, 100000, 100000);
    CANFD_AppProcessTx();
    CHECK(CANFD_AppModeZeroJoints());
    complete_joint_zero();
    CHECK(!CANFD_AppModeSelect(MODE_AI, 3U));
    X1Posture_Reset(&recognizer);
    for (uint8_t sample = 1U; sample <= 78U; ++sample)
    {
        s_ticks += SAMPLE_TICKS;
        /* Replay both signed joint velocities (-35,+35) through rotor CAN frames. */
        inject_feedback(TEST_MOTOR_DISABLED, 336000, -37500, 22917);
        CHECK(CANFD_AppGetPostureFeedback(s_ticks * 5U, &feedback));
        CHECK(fabsf(feedback.velocity_rpm[0] + 35.0F) < 0.01F &&
              fabsf(feedback.velocity_rpm[1] - 35.0F) < 0.01F);
        bool ready = X1Posture_Step(&recognizer, &attitude, feedback.velocity_rpm, &recognized);
        CHECK(ready == (sample >= 39U));
        if (ready)
        {
            CHECK(recognized.posture == UPSTAIRS_POSTURE);
            CHECK(recognized.ai_mode == ((sample == 78U) ? MODE_STRONG : MODE_SOFT));
        }
    }
    posture.sample_ms = s_ticks * 5U;
    posture.posture = recognized.posture;
    posture.ai_mode = recognized.ai_mode;
    CHECK(CANFD_AppPublishPosture(&posture, feedback.calibration_generation));
    CHECK(read_register(MB_REG_POSTURE_VALID) == 1U);
    CHECK(read_register(MB_REG_POSTURE_CLASS) == UPSTAIRS_POSTURE);
    CHECK(read_register(MB_REG_POSTURE_AI_MODE) == MODE_STRONG);
    CHECK(CANFD_AppModeSelect(MODE_AI, 3U));
    uint32_t count = start_enable();
    acknowledge(&s_sent[count], TEST_MOTOR_IDLE, 0U, true);
    acknowledge(&s_sent[count + 1U], TEST_MOTOR_IDLE, 0U, true);
    s_ticks += 2U;
    inject_feedback(TEST_MOTOR_IDLE, 336000, -37500, 22917);
    CANFD_AppProcessTx();
    CHECK(CANFD_AppGetModeSnapshot(&config, &input, &generation));
    CHECK(config.mode == MODE_AI && input.imu_valid && input.motor_valid);
    CHECK(fabsf(input.position_deg[0] - 37.5F) < 0.01F);
    CHECK(fabsf(input.position_deg[1] - (220.0F / 9.6F)) < 0.01F);
    CHECK(input.posture == UPSTAIRS_POSTURE && input.roll_deg == 2.0F && input.pitch_deg == 3.0F);
    ModeControl_Reset();
    ModeActuator_Reset();
    for (uint8_t cycle = 0U; cycle < 48U; ++cycle)
    {
        mode_control_output_t output;
        bsp_canfd_frame_t frames[MODE_CONTROL_SIDE_COUNT];
        float torque[MODE_CONTROL_SIDE_COUNT];
        const uint32_t ms = s_ticks * 5U;

        if (cycle != 0U)
        {
            inject_feedback(TEST_MOTOR_MIT, 336000, -37500, 22917);
        }
        if (cycle % 3U == 0U)
        {
            CHECK(CANFD_AppGetPostureFeedback(ms, &feedback));
            CHECK(X1Posture_Step(&recognizer, &attitude, feedback.velocity_rpm, &recognized));
            posture.sample_ms = ms;
            CHECK(CANFD_AppPublishPosture(&posture, feedback.calibration_generation));
        }
        CHECK(CANFD_AppGetModeSnapshot(&config, &input, &generation));
        CHECK(ModeControl_Step(&config, &input, ms, &output));
        CHECK(output.effective_mode == MODE_STRONG);
        CHECK(ModeActuator_Build(&output, &wear, ms, frames));
        count = s_count;
        CHECK(CANFD_AppCommitModeOutput(generation, ms, frames));
        CHECK(s_count == count);
        ++s_ticks;
        CANFD_AppProcessTx();
        CHECK(s_count == count + MODE_CONTROL_SIDE_COUNT);
        ++s_ticks;
        CANFD_AppProcessTx();
        CHECK(s_count == count + (2U * MODE_CONTROL_SIDE_COUNT));
        memcpy(&torque[0], &s_sent[count].data[4], sizeof(torque[0]));
        memcpy(&torque[1], &s_sent[count + 1U].data[4], sizeof(torque[1]));
        CHECK(fabsf(torque[0]) <= S2_ASSIST_MAX_TORQUE_NM && fabsf(torque[1]) <= S2_ASSIST_MAX_TORQUE_NM);
        produced_assist = produced_assist || (fabsf(torque[0]) > 0.4F) || (fabsf(torque[1]) > 0.4F);
    }
    CHECK(produced_assist);
    CHECK(CANFD_AppPublishPosture(NULL, 0U));
    inject_feedback(TEST_MOTOR_MIT, 336000, -37500, 22917);
    CHECK(!CANFD_AppGetModeSnapshot(&config, &input, &generation));
    check_stop();
}

static void test_ownership(void)
{
    mode_control_config_t config;
    mode_control_input_t input;
    bsp_canfd_frame_t frames[MODE_CONTROL_SIDE_COUNT];
    bsp_canfd_frame_t heartbeat = received(MB_HEARTBEAT_ID, 8U);
    uint32_t generation;
    uint32_t count;
    init_app();
    CHECK(CANFD_AppModeConfigure(&s_demo));
    count = start_enable();
    acknowledge(&s_sent[count], TEST_MOTOR_IDLE, 0U, true);
    acknowledge(&s_sent[count + 1U], TEST_MOTOR_IDLE, 0U, true);
    s_ticks += 2U;
    refresh_motors(TEST_MOTOR_IDLE);
    CANFD_AppProcessTx();
    CHECK(CANFD_AppGetModeSnapshot(&config, &input, &generation));
    CHECK(CANFD_MasterBuildMIT(1U, 0.0F, 0.0F, 0.0F, 0.0F, 0.0F, &frames[0]));
    CHECK(CANFD_MasterBuildMIT(2U, 0.0F, 0.0F, 0.0F, 0.0F, 0.0F, &frames[1]));
    CHECK(CANFD_AppCommitModeOutput(generation, 20U, frames));
    ++s_ticks;
    CANFD_AppProcessTx();
    heartbeat.data[0] = 1U;
    heartbeat.data[1] = 1U;
    inject(&heartbeat);
    count = s_count;
    CHECK(!CANFD_AppCommitModeOutput(generation, 20U, frames));
    CHECK(s_count == count);
    ++s_ticks;
    CANFD_AppProcessTx();
    CHECK(s_count == count);
    CHECK(MB_Owner() == MB_OWNER_BRAIN);
    s_ticks += 102U;
    CANFD_AppProcessTx();
    CHECK(MB_Owner() == MB_OWNER_LOCAL);
    CHECK(s_count == count + 2U);
    CHECK(s_sent[count].data[0] == CANFD_CMD_ACTION && s_sent[count].data[4] == 0U);
    CHECK(!CANFD_AppGetModeSnapshot(&config, &input, &generation));
}

static void test_panel_shutdown(void)
{
    bsp_canfd_frame_t unlock = received(MB_REQUEST_ID, 8U);
    init_app();
    s_update = true;
    CHECK(!CANFD_AppRequestPowerOff());
    s_update = false;
    CHECK(CANFD_AppReserveMotorUpdate());
    CHECK(!CANFD_AppRequestPowerOff());
    CANFD_AppReleaseMotorUpdate();

    CHECK(CANFD_AppModeConfigure(&s_demo));
    CHECK(CANFD_AppRequestPowerOff());
    check_stop();
    CHECK(!CANFD_AppRequestPowerOff());
    CHECK(!CANFD_AppModeConfigure(&s_demo));
    CHECK(!CANFD_AppReserveMotorUpdate());

    unlock.data[0] = 2U;
    unlock.data[2] = 0x23U;
    unlock.data[4] = 1U;
    inject(&unlock);
    CHECK(s_sent[s_count - 1U].id == MB_RESPONSE_ID && s_sent[s_count - 1U].data[1] == 4U);
    CHECK(MB_Owner() == MB_OWNER_LOCKED);
}

static void test_incorrect_motor_state(void)
{
    mode_control_config_t config;
    mode_control_input_t input;
    uint32_t generation;
    uint32_t count;
    init_app();
    CHECK(CANFD_AppModeConfigure(&s_demo));
    count = start_enable();
    acknowledge(&s_sent[count], TEST_MOTOR_IDLE, 0U, true);
    acknowledge(&s_sent[count + 1U], TEST_MOTOR_IDLE, 0U, true);
    s_ticks += 2U;
    refresh_motors(TEST_MOTOR_IDLE);
    CANFD_AppProcessTx();
    CHECK(CANFD_AppGetModeSnapshot(&config, &input, &generation));
    s_ticks += 2U;
    refresh_motors(TEST_MOTOR_TORQUE);
    CHECK(!CANFD_AppGetModeSnapshot(&config, &input, &generation));
    check_stop();
}

#if S2_LOCAL_MODE_ENABLED
static void test_headless_startup(void)
{
    mode_control_config_t config;
    mode_control_input_t input;
    uint32_t generation;
    uint32_t count;
    init_app();
    s_ticks = 500U * configTICK_RATE_HZ / 1000U;
    count = s_count;
    CANFD_AppProcessTx();
    CHECK(s_count == count + 2U);
    acknowledge(&s_sent[count], TEST_MOTOR_DISABLED, 0U, true);
    acknowledge(&s_sent[count + 1U], TEST_MOTOR_DISABLED, 0U, true);
    s_ticks = S2_LOCAL_START_DELAY_MS * configTICK_RATE_HZ / 1000U;
    inject_feedback(TEST_MOTOR_DISABLED, 0, 0, 0);
    count = s_count;
    CANFD_AppProcessTx();
    CHECK(s_count == count + 2U);
    acknowledge(&s_sent[count], TEST_MOTOR_DISABLED, 0U, true);
    acknowledge(&s_sent[count + 1U], TEST_MOTOR_DISABLED, 0U, true);
    s_ticks += 2U;
    inject_feedback(TEST_MOTOR_DISABLED, 0, 0, 0);
    count = s_count;
    CANFD_AppProcessTx();
    if ((S2_LOCAL_MODE == MODE_SINE_TEST) && (S2_LOCAL_STANDING_CAN_CHECK == 0U))
    {
        count = finish_sine_preparation(count);
    }
    CHECK(s_count == count + 2U && s_sent[count].data[4] == 1U && s_sent[count + 1U].data[4] == 1U);
    acknowledge(&s_sent[count], TEST_MOTOR_IDLE, 0U, true);
    acknowledge(&s_sent[count + 1U], TEST_MOTOR_IDLE, 0U, true);
    s_ticks += 2U;
    inject_feedback(TEST_MOTOR_IDLE, 0, 0, 0);
    CANFD_AppProcessTx();
    CHECK(CANFD_AppGetModeSnapshot(&config, &input, &generation));
#if S2_LOCAL_STANDING_CAN_CHECK
    {
        mode_control_output_t output;
        bsp_canfd_frame_t frames[MODE_CONTROL_SIDE_COUNT];
        uint32_t now = s_ticks * 1000U / configTICK_RATE_HZ;
        uint8_t side;
        static const uint8_t neutral[20] = {0};
        CHECK(config.mode == MODE_STRONG && config.maximum_torque_nm == 0.0F);
        CHECK(input.posture == STAND_POSTURE && !input.imu_valid && input.standing_can_check);
        CHECK(ModeControl_Step(&config, &input, now, &output));
        CHECK(output.effective_mode == MODE_STRONG && output.torque_limit_nm == 0.0F);
        CHECK(CANFD_MasterBuildMIT(1U, 1.0F, 0.0F, 0.0F, 0.0F, 0.0F, &frames[0]));
        CHECK(CANFD_MasterBuildMIT(2U, 1.0F, 0.0F, 0.0F, 0.0F, 0.0F, &frames[1]));
        count = s_count;
        CHECK(CANFD_AppCommitModeOutput(generation, now, frames));
        ++s_ticks;
        CANFD_AppProcessTx();
        CHECK(s_count == count + MODE_CONTROL_SIDE_COUNT);
        for (side = 0U; side < MODE_CONTROL_SIDE_COUNT; side++)
        {
            CHECK(s_sent[count + side].data[0] == CANFD_CMD_MIT);
            CHECK(memcmp(&s_sent[count + side].data[4], neutral, sizeof(neutral)) == 0);
        }
    }
#else
    CHECK(config.mode == S2_LOCAL_MODE);
#endif
    if (S2_LOCAL_SESSION_MS != 0U)
    {
        s_ticks += S2_LOCAL_SESSION_MS * configTICK_RATE_HZ / 1000U;
        CANFD_AppProcessTx();
    }
    else
    {
        CHECK(CANFD_AppModeSelect(MODE_EMPTY, config.gear));
    }
    check_stop();
}
#endif

int32_t main(void)
{
    test_start_and_send();
    test_enable_nack();
    test_compute_stall_exhausts_two_slots();
    test_enable_timeout_and_stop_command();
    test_missing_imu();
    test_posture_feedback_and_zero();
    test_vin_registers();
    test_battery_source_priority();
    test_passive_gait_observation();
    test_gait_assist_can_cutoff();
    test_joint_zero_refusal_and_legacy_feedback();
    test_motor_load_registers();
    test_panel_zero_starts_strong();
    test_panel_zero_expires_without_posture();
    test_fused_assist();
    test_sine_mode_handoff();
    test_velocity_mode_handoff();
    test_velocity_switches_from_running_mode();
    test_manual_mit_neutral_and_exit();
    test_manual_mit_abort_standby();
    test_panel_restore_defaults_stops_output();
    test_manual_mit_abort_reason();
    test_priority_update_preempts_manual_mit();
    test_priority_local_can_update_waits_for_stop();
    test_ownership();
    test_panel_shutdown();
    test_incorrect_motor_state();
    test_tuya_motor_ota();
    test_upgrade_reservation_with_standby_disable();
    test_reserved_motor_rollback_policy();
#if S2_LOCAL_MODE_ENABLED
    test_headless_startup();
#endif
    printf("PASS: %u mode application checks\n", s_checks);
    return EXIT_SUCCESS;
}
