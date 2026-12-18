#ifndef LOCAL_MODE_CONFIG_H
#define LOCAL_MODE_CONFIG_H

#include "mode_control.h"

/* Opt-in bench firmware. Start with both joints physically at the test midpoint. */
#ifndef S2_LOCAL_MODE_ENABLED
#define S2_LOCAL_MODE_ENABLED 0U
#endif
#ifndef S2_LOCAL_STANDING_CAN_CHECK
#define S2_LOCAL_STANDING_CAN_CHECK 0U
#endif
#ifndef S2_WEAR_DETECTION_ENABLED
#define S2_WEAR_DETECTION_ENABLED 0U
#endif

#ifndef S2_LOCAL_MODE
#define S2_LOCAL_MODE MODE_SINE_TEST
#endif
#define S2_LOCAL_GEAR 1U
#define S2_ASSIST_MAX_TORQUE_NM 12.0F
#define S2_GAIT_ASSIST_PEAK_NM 4.0F
#define S2_GAIT_ASSIST_MIN_RPM 0.6F
#define S2_GAIT_ASSIST_MAX_RPM 45.0F
#ifndef S2_LOCAL_LIMIT_NM
#define S2_LOCAL_LIMIT_NM S2_ASSIST_MAX_TORQUE_NM
#endif
#ifndef S2_LOCAL_LEFT_GEAR_RATIO
#define S2_LOCAL_LEFT_GEAR_RATIO 9.6F
#endif
#ifndef S2_LOCAL_RIGHT_GEAR_RATIO
#define S2_LOCAL_RIGHT_GEAR_RATIO 9.6F
#endif
/* Standing is zero. Hip flexion decreases both calibrated joint angles. */
#define S2_LOCAL_LEFT_JOINT_DIRECTION (-1.0F)
#define S2_LOCAL_RIGHT_JOINT_DIRECTION (1.0F)
/* For each X1 body axis, select the ICM-42688 package axis: +/-1 = X,
 * +/-2 = Y, +/-3 = Z. Zero leaves the mounting unconfirmed. */
#ifndef S2_IMU_X1_AXIS_X
#define S2_IMU_X1_AXIS_X 1
#endif
#ifndef S2_IMU_X1_AXIS_Y
#define S2_IMU_X1_AXIS_Y 2
#endif
#ifndef S2_IMU_X1_AXIS_Z
#define S2_IMU_X1_AXIS_Z 3
#endif
#define S2_LOCAL_STEP_PERIOD_S 1.2F
#define S2_LOCAL_LEFT_INCREMENT 1.0F
#define S2_LOCAL_RIGHT_INCREMENT 1.0F
#ifndef S2_LOCAL_START_DELAY_MS
#define S2_LOCAL_START_DELAY_MS 1800U
#endif
#ifndef S2_LOCAL_SESSION_MS
/* Zero runs the selected bench mode until an explicit stop or a protection trips. */
#define S2_LOCAL_SESSION_MS 0U
#endif

#endif
