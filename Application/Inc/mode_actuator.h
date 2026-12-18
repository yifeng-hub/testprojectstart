#ifndef MODE_ACTUATOR_H
#define MODE_ACTUATOR_H
#include <stdint.h>
#include <stdbool.h>
#include "mode_control.h"
#include "wear_detection.h"
#include "canfd_protocol.h"

void ModeActuator_Reset(void);
/* Assist modes use torque. The wear probe sets velocity and KD.
 * The sine test supplies native motor position, velocity and gains. */
bool ModeActuator_Build(const mode_control_output_t *mode, const wear_output_t *wear, uint32_t now_ms,
                        bsp_canfd_frame_t frames[MODE_CONTROL_SIDE_COUNT]);
#endif
