#ifndef MODE_CONTROL_H
#define MODE_CONTROL_H
#include <stdint.h>
#include <stdbool.h>

#define MODE_CONTROL_PERIOD_MS 10U
#define MODE_CONTROL_MAX_AGE_MS 30U
/* A 30 ms attitude producer may run after the 10 ms control cycle at a shared wake tick. */
#define MODE_CONTROL_IMU_MAX_AGE_MS 40U
#define MODE_CONTROL_SIDE_COUNT 2U

typedef enum
{
    MODE_STRONG = 0,
    MODE_SOFT = 1,
    MODE_EXERCISE = 2,
    MODE_ADJUST = 3,
    MODE_LEFTWEAK = 4,
    MODE_RIGHTWEAK = 5,
    MODE_AI = 6,
    MODE_SMALL = 7,
    MODE_DEMO = 8,
    MODE_SINE_TEST = 9,
    MODE_VELOCITY_TEST = 10,
    MODE_GAIT_ASSIST = 11,
    MODE_MANUAL_MIT = 12,
    MODE_EMPTY = 20
} control_mode_t;

typedef enum
{
    STAND_POSTURE = 0,
    TAKE_POSTURE = 1,
    WALK_POSTURE = 2,
    UPSTAIRS_POSTURE = 3,
    SLOW_UPSTAIRS_POSTURE = 4,
    DOWNSTAIRS_POSTURE = 5,
    CYCLING_POSTURE = 6
} control_posture_t;

typedef struct
{
    control_mode_t mode;
    uint8_t gear;            /* 1..8 */
    float maximum_torque_nm; /* Explicit physical limit, including demo/probe. Zero allows a neutral CAN check. */
    float step_period_s;     /* 0.1..5 s */
    float left_increment;
    float right_increment;
    bool wear_detection_enabled;
} mode_control_config_t;

typedef struct
{
    float center_rad[MODE_CONTROL_SIDE_COUNT];
    float radians_per_joint_deg[MODE_CONTROL_SIDE_COUNT];
    bool valid;
} mode_sine_reference_t;

/* X1 algorithm coordinates: degrees and rpm at the same shaft as old feedback.
 * Producer must resolve encoder zero, gearing and mounting before publication.
 * Each timestamp is host monotonic milliseconds, not the motor uptime. */
typedef struct
{
    uint32_t received_ms[MODE_CONTROL_SIDE_COUNT];
    float position_deg[MODE_CONTROL_SIDE_COUNT];
    float velocity_rpm[MODE_CONTROL_SIDE_COUNT];
    float torque_nm[MODE_CONTROL_SIDE_COUNT];
    uint32_t torque_received_ms[MODE_CONTROL_SIDE_COUNT];
    bool motor_valid;
    bool torque_valid;
    uint32_t imu_ms;
    float roll_deg;
    float pitch_deg;
    float yaw_deg;
    float world_gyro_x_rad_s;
    float world_gyro_z_average_rad_s;
    float world_y_velocity_abs;
    control_posture_t posture;
    control_mode_t ai_mode; /* Recognizer selects STRONG or SOFT. */
    bool imu_valid;
    bool probe_active;
    bool standing_can_check;
    mode_sine_reference_t sine_reference;
} mode_control_input_t;

typedef struct
{
    float torque_nm[MODE_CONTROL_SIDE_COUNT];
    float mit_position_rad[MODE_CONTROL_SIDE_COUNT];
    float mit_velocity_rad_s[MODE_CONTROL_SIDE_COUNT];
    float mit_kp;
    float mit_kd;
    float torque_limit_nm;
    float slew_nm_per_cycle;
    float gait_envelope;
    float filtered_velocity_rpm[MODE_CONTROL_SIDE_COUNT];
    control_mode_t effective_mode;
    uint32_t produced_ms;
    bool valid;
} mode_control_output_t;

/* Single control-task owner. Reset on authority loss and mode change. */
void ModeControl_Reset(void);
bool ModeControl_ConfigValid(const mode_control_config_t *config);
bool ModeControl_SensorInputValid(const mode_control_config_t *config, const mode_control_input_t *input,
                                  uint32_t now_ms);
bool ModeControl_InputValid(const mode_control_config_t *config, const mode_control_input_t *input, uint32_t now_ms);
bool ModeControl_Step(const mode_control_config_t *config, const mode_control_input_t *input, uint32_t now_ms,
                      mode_control_output_t *output);
uint32_t ModeControl_GetStepNumber(void);
#endif
