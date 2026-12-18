#ifndef MODE_REGISTER_PORT_H
#define MODE_REGISTER_PORT_H

#include <stdint.h>
#include <stdbool.h>
#include "mode_control.h"
#include "wear_detection.h"

typedef struct
{
    float torque_nm;
    float position_rad;
    float velocity_rad_s;
    float kp;
    float kd;
} mode_command_registers_t;

bool ModeRegisters_Read(mode_control_config_t *config, mode_control_input_t *input, uint32_t *generation);
bool ModeRegisters_Write(uint32_t generation, uint32_t produced_ms,
                         const mode_command_registers_t commands[MODE_CONTROL_SIDE_COUNT]);
bool ModeRegisters_WriteControl(uint32_t generation, const mode_control_output_t *mode,
                                const mode_command_registers_t commands[MODE_CONTROL_SIDE_COUNT]);
void ModeRegisters_Abort(uint32_t generation);

void ModeActuator_Reset(void);
bool ModeActuator_BuildRegisters(const mode_control_output_t *mode, const wear_output_t *wear, uint32_t now_ms,
                                 mode_command_registers_t commands[MODE_CONTROL_SIDE_COUNT]);
#endif
