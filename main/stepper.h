#pragma once

#include <stdint.h>
#include <stdbool.h>
#include "esp_err.h"

#ifdef __cplusplus
extern "C" {
#endif

typedef struct {
    int gpio[4];                /* IN1..IN4 */
    uint32_t halfsteps_per_rev;
    uint32_t rpm;               /* cruise speed, output shaft RPM */
    uint32_t accel_steps;
    uint32_t max_pps;           /* hard cap on half steps per second */       /* half steps used to ramp up/down (0 = off) */
    int32_t limit_min;          /* soft limit, inclusive */
    int32_t limit_max;          /* soft limit, inclusive */
    bool demo;
    bool persist;               /* store position/speed in NVS */
} stepper_config_t;

esp_err_t stepper_init(const stepper_config_t *cfg);

/* Relative move. Returns ESP_ERR_INVALID_ARG if it would cross a soft limit. */
esp_err_t stepper_move(int32_t halfsteps);

/* Absolute move (soft-limit checked). */
esp_err_t stepper_goto(int32_t position);

/* Decelerate and stop, keeping the current position. */
void stepper_stop(void);

/* Immediate stop: stop stepping and release the coils. */
void stepper_abort(void);

/* De-energize coils. */
void stepper_release(void);

void stepper_set_rpm(uint32_t rpm);
uint32_t stepper_get_rpm(void);

void stepper_set_limits(int32_t min, int32_t max);
void stepper_get_limits(int32_t *min, int32_t *max);

/* Define the current position as zero (and store it). */
void stepper_zero(void);

int32_t stepper_position(void);
bool stepper_is_moving(void);
bool stepper_is_demo(void);
void stepper_set_demo(bool on);

/* Continuous jog: +1 = forward, -1 = reverse, 0 = stop. Any move/stop/abort
 * command clears it. */
void stepper_jog(int8_t dir);
int8_t stepper_jog_dir(void);

void stepper_print_status(void);

#ifdef __cplusplus
}
#endif
