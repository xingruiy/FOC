#pragma once
#include <stdbool.h>
#include <stdint.h>

typedef enum {
    ARM_POS_IDLE = 0,
    ARM_POS_ACTIVE,
    ARM_POS_REACHED,
    ARM_POS_ENCODER_ERROR,
    ARM_POS_LIMIT_ERROR,
    ARM_POS_FAULT,
    ARM_POS_DRIVE_ERROR,
} ArmPosStatus;

void arm_pos_init(void);
/* Drive to target_deg (encoder total degrees, measured from the zero mark)
 * with the PID's speed demand capped at max_rpm MOTOR RPM — raw shaft speed,
 * not arm speed, since the total reduction is still unmeasured. max_rpm <= 0
 * selects ARM_POS_DEF_RPM and anything larger is clamped to ARM_POS_MAX_RPM.
 * Returns false if the target was rejected — see arm_pos_get_status() for why.
 * On reaching the target the loop latches ARM_POS_REACHED and releases the
 * drive, so the arm free-wheels. */
bool arm_pos_set_target(float target_deg, float max_rpm);
bool arm_pos_set_target_deg(float target_deg);   /* default speed cap */
void arm_pos_stop(void);
void arm_pos_poll(void);

bool arm_pos_is_active(void);
ArmPosStatus arm_pos_get_status(void);
const char *arm_pos_status_str(ArmPosStatus st);

float arm_pos_get_target_deg(void);
float arm_pos_get_error_deg(void);
float arm_pos_get_output_rpm(void);   /* commanded motor speed, RPM */
float arm_pos_get_max_rpm(void);
float arm_pos_get_kp(void);
float arm_pos_get_ki(void);
float arm_pos_get_kd(void);
void  arm_pos_set_kp(float kp);
void  arm_pos_set_ki(float ki);
void  arm_pos_set_kd(float kd);
