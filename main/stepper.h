#pragma once

#include <stdint.h>
#include <stdbool.h>
#include "esp_err.h"

#ifdef __cplusplus
extern "C" {
#endif

typedef struct {
    int gpio[4];            /* IN1..IN4 */
    uint32_t halfsteps_per_rev;
    uint32_t rpm;           /* output shaft RPM */
    bool demo;
} stepper_config_t;

esp_err_t stepper_init(const stepper_config_t *cfg);
esp_err_t stepper_move(int32_t halfsteps);
esp_err_t stepper_goto(int64_t position);
void stepper_stop(void);
void stepper_release(void);
void stepper_set_rpm(uint32_t rpm);
uint32_t stepper_get_rpm(void);
int32_t stepper_position(void);
bool stepper_is_moving(void);
bool stepper_is_demo(void);
void stepper_set_demo(bool on);
void stepper_print_status(void);

#ifdef __cplusplus
}
#endif
