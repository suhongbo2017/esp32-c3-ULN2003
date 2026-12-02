#include "stepper.h"

#include <stdbool.h>
#include <string.h>
#include "driver/gpio.h"
#include "esp_log.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "freertos/queue.h"

static const char *TAG = "stepper";

/* Half-step excitation sequence: A, AB, B, BC, C, CD, D, DA */
static const uint8_t k_sequence[8][4] = {
    {1, 0, 0, 0},
    {1, 1, 0, 0},
    {0, 1, 0, 0},
    {0, 1, 1, 0},
    {0, 0, 1, 0},
    {0, 0, 1, 1},
    {0, 0, 0, 1},
    {1, 0, 0, 1},
};

typedef struct {
    int32_t delta;      /* relative half steps */
    bool    absolute;   /* use target instead of delta */
    int64_t target;
} move_cmd_t;

static stepper_config_t s_cfg;
static QueueHandle_t s_queue;
static volatile bool s_moving;
static volatile bool s_stop;
static volatile bool s_release_requested;
static volatile int64_t s_position;
static volatile uint8_t s_phase;   /* index into k_sequence */
static bool s_inited;

static inline void apply_phase(uint8_t phase)
{
    const uint8_t *p = k_sequence[phase & 7];
    for (int i = 0; i < 4; i++) {
        gpio_set_level(s_cfg.gpio[i], p[i]);
    }
}

static void coils_off(void)
{
    for (int i = 0; i < 4; i++) {
        gpio_set_level(s_cfg.gpio[i], 0);
    }
}

static void step_delay(void)
{
    /* rpm is the output shaft speed; one rev = halfsteps_per_rev phases.
     * delay per half step = 60 s / (rpm * halfsteps_per_rev) */
    uint32_t hpsec = s_cfg.rpm * s_cfg.halfsteps_per_rev;   /* phases per minute */
    if (hpsec == 0) {
        hpsec = 1;
    }
    uint64_t us = 60000000ULL / hpsec;
    if (us > 20000) us = 20000;     /* never slower than 50 Hz */
    if (us < 600)   us = 600;       /* ~1600 half steps/s upper bound */
    vTaskDelay(pdMS_TO_TICKS(us / 1000) ?: 1);
    if (us % 1000) {
        esp_rom_delay_us(us % 1000);
    }
}

static void do_move(int64_t from, int64_t to)
{
    int dir = (to > from) ? 1 : -1;
    int64_t remaining = (to > from) ? (to - from) : (from - to);

    s_moving = true;
    while (remaining > 0 && !s_stop) {
        s_phase = (uint8_t)((s_phase + (dir > 0 ? 1 : 7)) & 7);
        apply_phase(s_phase);
        s_position += dir;
        remaining--;
        step_delay();
    }
    s_moving = false;
}

static void stepper_task(void *arg)
{
    move_cmd_t cmd;
    while (true) {
        if (s_release_requested) {
            s_release_requested = false;
            coils_off();
        }

        if (xQueueReceive(s_queue, &cmd, pdMS_TO_TICKS(50)) == pdPASS) {
            int64_t from = s_position;
            int64_t to = cmd.absolute ? cmd.target : (from + cmd.delta);
            s_stop = false;
            do_move(from, to);
            if (s_stop) {
                ESP_LOGW(TAG, "move stopped at %lld", (long long)s_position);
            } else {
                ESP_LOGI(TAG, "position %lld (%d.%02d rev)",
                         (long long)s_position,
                         (int)(s_position / (int64_t)s_cfg.halfsteps_per_rev),
                         (int)((s_position % (int64_t)s_cfg.halfsteps_per_rev) * 100 /
                               (int64_t)s_cfg.halfsteps_per_rev));
            }
            if (!s_cfg.demo) {
                coils_off();    /* no holding current in manual mode */
            }
        } else if (s_cfg.demo && !s_moving && !s_stop) {
            /* demo: +90 degrees, wait, -90 degrees, wait */
            int32_t quarter = (int32_t)(s_cfg.halfsteps_per_rev / 4);
            move_cmd_t demo = {.delta = quarter, .absolute = false};
            s_stop = false;
            do_move(s_position, s_position + quarter);
            vTaskDelay(pdMS_TO_TICKS(1500));
            do_move(s_position, s_position - quarter);
            vTaskDelay(pdMS_TO_TICKS(1500));
        }
    }
}

esp_err_t stepper_init(const stepper_config_t *cfg)
{
    if (cfg == NULL || cfg->halfsteps_per_rev == 0 || cfg->rpm == 0) {
        return ESP_ERR_INVALID_ARG;
    }
    if (s_inited) {
        return ESP_OK;
    }
    s_cfg = *cfg;

    uint64_t mask = 0;
    for (int i = 0; i < 4; i++) {
        gpio_config_t io = {
            .pin_bit_mask = 1ULL << cfg->gpio[i],
            .mode = GPIO_MODE_OUTPUT,
            .pull_up_en = GPIO_PULLUP_DISABLE,
            .pull_down_en = GPIO_PULLDOWN_DISABLE,
            .intr_type = GPIO_INTR_DISABLE,
        };
        esp_err_t err = gpio_config(&io);
        if (err != ESP_OK) {
            return err;
        }
        gpio_set_level(cfg->gpio[i], 0);
        mask |= 1ULL << cfg->gpio[i];
    }
    (void)mask;

    s_queue = xQueueCreate(4, sizeof(move_cmd_t));
    if (s_queue == NULL) {
        return ESP_ERR_NO_MEM;
    }

    BaseType_t ok = xTaskCreate(stepper_task, "stepper", 3072, NULL, 5, NULL);
    if (ok != pdPASS) {
        return ESP_ERR_NO_MEM;
    }
    s_inited = true;
    ESP_LOGI(TAG, "ready: IN=%d,%d,%d,%d halfsteps/rev=%u rpm=%u demo=%d",
             cfg->gpio[0], cfg->gpio[1], cfg->gpio[2], cfg->gpio[3],
             (unsigned)cfg->halfsteps_per_rev, (unsigned)cfg->rpm,
             (int)cfg->demo);
    return ESP_OK;
}

esp_err_t stepper_move(int32_t halfsteps)
{
    if (!s_inited) return ESP_ERR_INVALID_STATE;
    move_cmd_t cmd = {.delta = halfsteps, .absolute = false};
    return xQueueSend(s_queue, &cmd, 0) == pdPASS ? ESP_OK : ESP_ERR_INVALID_STATE;
}

esp_err_t stepper_goto(int64_t target)
{
    if (!s_inited) return ESP_ERR_INVALID_STATE;
    move_cmd_t cmd = {.absolute = true, .target = target};
    return xQueueSend(s_queue, &cmd, 0) == pdPASS ? ESP_OK : ESP_ERR_INVALID_STATE;
}

void stepper_stop(void)
{
    s_stop = true;
    s_release_requested = true;
}

void stepper_release(void)
{
    s_stop = true;
    s_release_requested = true;
}

void stepper_set_rpm(uint32_t rpm)
{
    if (rpm == 0) rpm = 1;
    s_cfg.rpm = rpm;
}

uint32_t stepper_get_rpm(void)
{
    return s_cfg.rpm;
}

int32_t stepper_position(void)
{
    return (int32_t)s_position;
}

bool stepper_is_moving(void)
{
    return s_moving;
}

bool stepper_is_demo(void)
{
    return s_cfg.demo;
}

void stepper_set_demo(bool on)
{
    s_cfg.demo = on;
    if (!on) {
        s_stop = true;
    }
}

void stepper_print_status(void)
{
    int64_t rev = s_position / (int64_t)s_cfg.halfsteps_per_rev;
    int64_t rem = s_position % (int64_t)s_cfg.halfsteps_per_rev;
    printf("position=%lld halfsteps (%lld rev %lld) moving=%d demo=%d rpm=%u\n",
           (long long)s_position, (long long)rev, (long long)rem,
           (int)s_moving, (int)s_cfg.demo, (unsigned)s_cfg.rpm);
}
