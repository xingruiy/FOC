#pragma once
#include <stdint.h>
#include <stdbool.h>

typedef struct {
    uint8_t  scl_high;
    uint8_t  sda_high;
    uint8_t  ready_status;       /* HAL_StatusTypeDef value */
    uint32_t ready_error;        /* HAL_I2C_GetError after address probe */
    uint8_t  id_status;          /* manufacturer-ID read status */
    uint32_t id_error;
    uint8_t  manufacturer[2];
    uint8_t  device_status;      /* DEVICE_ID read status */
    uint32_t device_error;
    uint8_t  device_id;
} encoder_diag_t;

/* TMAG5273 I2C magnetic angle encoder (datasheets/tmag5273.pdf) monitoring an
 * EXTERNAL rotating object — independent of the motor/FOC loops.
 * Blocking I2C1 access from the main loop only (encoder_poll); never in ISRs. */

void     encoder_init(void);          /* probe + configure; safe if absent   */
void     encoder_poll(void);          /* call from while(1); self-paced      */
bool     encoder_is_ok(void);
/* All three are measured from the zero mark (see encoder_zero below) and
 * satisfy turns*360 + angle == total, so a caller that ships angle and turns
 * separately (the CAN frame) can reassemble the position exactly. */
float    encoder_get_angle_deg(void); /* wrapped [0, 360)                    */
float    encoder_get_total_deg(void); /* unwrapped, signed                   */
int32_t  encoder_get_turns(void);     /* floor(total/360), may be negative   */
float    encoder_get_speed_dps(void); /* LPF-filtered deg/s, signed          */
uint8_t  encoder_get_magnitude(void); /* raw MAGNITUDE_RESULT (field check)  */
uint8_t  encoder_get_variant(void);   /* DEVICE_ID VER: 1=A1, 2=A2, 0=unknown */
uint32_t encoder_get_err_count(void);
float    encoder_get_zero_deg(void);  /* raw position currently called 0     */
/* Declare the present position to be 0. Angle, turns and total all read
 * relative to it from here on; encoder_set_absolute() drops the mark. */
void     encoder_zero(void);
void     encoder_set_absolute(void);
void     encoder_diagnose(encoder_diag_t *diag);
