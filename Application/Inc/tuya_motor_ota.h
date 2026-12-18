#ifndef TUYA_MOTOR_OTA_H
#define TUYA_MOTOR_OTA_H

#include <stdbool.h>
#include <stdint.h>

enum
{
    TUYA_MOTOR_OTA_START = 0x0AU,
    TUYA_MOTOR_OTA_DATA = 0x0BU,
    TUYA_MOTOR_OTA_CHUNK = 256U,
    TUYA_MOTOR_OTA_OFFSET_BYTES = 4U,
    TUYA_MOTOR_OTA_LEFT_CHANNEL = 10U,
    TUYA_MOTOR_OTA_RIGHT_CHANNEL = 11U
};

/* Only the Tuya UART task calls these functions. The CAN task reads the
 * staged Flash image through the reserved CANFD application interface. */
bool TuyaMotorOta_Handle(uint8_t command, const uint8_t *payload, uint16_t length, uint32_t now_ms);
void TuyaMotorOta_Service(uint32_t now_ms);
bool TuyaMotorOta_IsForwarding(void);
bool TuyaMotorOta_IsBusy(void);

#endif
