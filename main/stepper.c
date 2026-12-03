#include "stepper.h"

#include <stdbool.h>
#include <string.h>
#include "driver/gpio.h"
#include "esp_log.h"
#include "esp_timer.h"
#include "nvs.h"
#include "nvs_flash.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "freertos/queue.h"

static const char *TAG = "stepper";
static const char *NVS_NS = "stepper";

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
    int32_t delta;
    bool    absolute;
    int32_t target;
} move_cmd_t;

static stepper_config_t s_cfg;
static QueueHandle_t s_queue;
static volatile bool s_moving;
static volatile bool s_stop;      /* decelerate and stop */
static volatile bool s_abort;     /* stop now, release coils */
static volatile bool s_release_requested;
static volatile int32_t s_position;
static volatile uint8_t s_phase;
static volatile int8_t s_jog;      /* +1 forward, -1 reverse, 0 idle */
static int32_t s_jog_counter;
static bool s_inited;
static nvs_handle_t s_nvs;
static bool s_nvs_ok;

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

static void store_state(void)
{
    if (!s_nvs_ok) {
        return;
    }
    nvs_set_i32(s_nvs, "pos", s_position);
    nvs_set_u32(s_nvs, "rpm", s_cfg.rpm);
    nvs_commit(s_nvs);
}

/* Effective speed (rpm) at step index i of a move with `total` steps:
 * linear ramp up over accel_steps, cruise in the middle, ramp down at the end. */
static uint32_t speed_at(int32_t done, int32_t total)
{
    uint32_t cruise = s_cfg.rpm;
    uint32_t ramp = s_cfg.accel_steps;
    if (ramp == 0 || total <= 2 * (int32_t)ramp) {
        /* short move: use half of cruise in the middle if accelerating otherwise */
        if (ramp == 0) {
            return cruise;
        }
        uint32_t half = cruise / 2 ?: 1;
        int32_t mid = total / 2;
        int32_t d = (done < mid) ? done : (total - done);
        uint32_t span = mid ? (uint32_t)mid : 1;
        uint32_t v = half + (uint32_t)((cruise - half) * d / span);
        return v ?: 1;
    }
    uint32_t v;
    if (done < (int32_t)ramp) {
        uint32_t start = cruise / 4 ?: 1;
        v = start + (uint32_t)((cruise - start) * done / ramp);
    } else if (done > total - (int32_t)ramp) {
        uint32_t start = cruise / 4 ?: 1;
        v = start + (uint32_t)((cruise - start) * (total - done) / ramp);
    } else {
        v = cruise;
    }
    return v ?: 1;
}

/* Delay for one half step at `rpm`, in microseconds. */
static uint32_t step_delay_us(uint32_t rpm)
{
    uint32_t hpsec = rpm * s_cfg.halfsteps_per_rev;   /* half steps per minute */
    if (hpsec == 0) {
        hpsec = 1;
    }
    uint32_t us = (uint32_t)(60000000ULL / hpsec);
    if (us > 40000) us = 40000;
    if (us < 500)  us = 500;
    /* 28BYJ-48 on 5 V stalls above a few hundred half steps/s: never go
     * faster than max_pps regardless of the requested RPM. */
    if (s_cfg.max_pps) {
        uint32_t min_us = 1000000U / s_cfg.max_pps;
        if (us < min_us) us = min_us;
    }
    return us;
}

static void sleep_us(uint32_t us)
{
    int64_t start = esp_timer_get_time();
    if (us >= 2000) {
        vTaskDelay(pdMS_TO_TICKS(us / 1000));
        us %= 1000;
        if (us) {
            esp_rom_delay_us(us);
        }
    } else {
        esp_rom_delay_us(us);
    }
    (void)start;
}

static bool within_limits(int32_t pos)
{
    return pos >= s_cfg.limit_min && pos <= s_cfg.limit_max;
}

static void do_move(int32_t from, int32_t to)
{
    int dir = (to > from) ? 1 : -1;
    int32_t total = (to > from) ? (to - from) : (from - to);
    if (total == 0) {
        return;
    }

    s_moving = true;
    uint32_t factor = 1000;   /* 1000 = full speed, used while decelerating */
    int32_t since_yield = 0;
    for (int32_t done = 0; done < total; done++) {
        if (s_abort) {
            break;
        }
        uint32_t rpm = speed_at(done, total);
        if (s_stop) {
            factor = (factor * 85) / 100;
            rpm = (s_cfg.rpm * factor) / 1000;
            if (rpm <= (s_cfg.rpm / 5 ?: 1)) {
                rpm = 0;
            }
        }
        s_phase = (uint8_t)((s_phase + (dir > 0 ? 1 : 7)) & 7);
        apply_phase(s_phase);
        s_position += dir;
        if (rpm == 0) {
            break;
        }
        sleep_us(step_delay_us(rpm));
        /* The stepping loop is a hard real-time busy wait; without this the
         * idle task never runs at high speeds and the task watchdog fires. */
        if (++since_yield >= 40) {
            since_yield = 0;
            vTaskDelay(1);
        }
    }
    s_moving = false;
    store_state();
}

/* One half step in `dir` (+1/-1). Returns false at a soft limit. */
static bool step_once(int dir)
{
    int32_t next = s_position + dir;
    if (!within_limits(next)) {
        return false;
    }
    s_phase = (uint8_t)((s_phase + (dir > 0 ? 1 : 7)) & 7);
    apply_phase(s_phase);
    s_position = next;
    sleep_us(step_delay_us(s_cfg.rpm));
    if (++s_jog_counter >= 40) {
        s_jog_counter = 0;
        vTaskDelay(1);
    }
    return true;
}

static void stepper_task(void *arg)
{
    move_cmd_t cmd;
    int32_t demo_dir = 1;
    int32_t demo_done = 0;
    int64_t demo_resume = 0;

    while (true) {
        if (s_release_requested) {
            s_release_requested = false;
            coils_off();
        }

        bool busy = (s_jog != 0) || (s_cfg.demo && !s_moving);
        TickType_t wait = busy ? 0 : pdMS_TO_TICKS(50);

        if (xQueueReceive(s_queue, &cmd, wait) == pdPASS) {
            int32_t to = cmd.absolute ? cmd.target : (s_position + cmd.delta);
            s_abort = false;
            s_stop = false;
            demo_done = 0;          /* restart the demo sweep after a manual move */
            if (!within_limits(to)) {
                ESP_LOGW(TAG, "move rejected: outside soft limits");
                continue;
            }
            do_move(s_position, to);
            if (s_abort) {
                coils_off();
            } else if (s_stop) {
                ESP_LOGI(TAG, "move stopped");
            } else {
                ESP_LOGI(TAG, "move done");
            }
            if (!s_cfg.demo && !s_moving) {
                coils_off();
            }
        } else if (s_jog != 0 && !s_moving) {
            if (!step_once(s_jog)) {
                s_jog = 0;
                coils_off();
            }
        } else if (s_cfg.demo && !s_moving) {
            int64_t now = esp_timer_get_time();
            if (now < demo_resume) {
                vTaskDelay(pdMS_TO_TICKS(5));
                continue;
            }
            int32_t quarter = (int32_t)(s_cfg.halfsteps_per_rev / 4);
            if (!step_once(demo_dir)) {
                demo_dir = -demo_dir;
                demo_done = 0;
                demo_resume = now + 1200000;
                continue;
            }
            if (++demo_done >= quarter) {
                demo_done = 0;
                demo_dir = -demo_dir;
                demo_resume = now + 1200000;   /* 1.2 s pause at each end */
            }
        } else if (!s_moving) {
            /* idle: nothing to do, keep the coils cold */
            if (!s_cfg.demo && s_jog == 0) {
                coils_off();
            }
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
    if (s_cfg.limit_min > s_cfg.limit_max) {
        int32_t t = s_cfg.limit_min;
        s_cfg.limit_min = s_cfg.limit_max;
        s_cfg.limit_max = t;
    }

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
    }

    if (cfg->persist) {
        esp_err_t err = nvs_flash_init();
        if (err == ESP_ERR_NVS_NO_FREE_PAGES || err == ESP_ERR_NVS_NEW_VERSION_FOUND) {
            nvs_flash_erase();
            err = nvs_flash_init();
        }
        if (err == ESP_OK && nvs_open(NVS_NS, NVS_READWRITE, &s_nvs) == ESP_OK) {
            s_nvs_ok = true;
            int32_t pos = 0;
            uint32_t rpm = 0;
            if (nvs_get_i32(s_nvs, "pos", &pos) == ESP_OK && within_limits(pos)) {
                s_position = pos;
            }
            if (nvs_get_u32(s_nvs, "rpm", &rpm) == ESP_OK && rpm > 0) {
                s_cfg.rpm = rpm;
            }
        }
    }

    s_queue = xQueueCreate(4, sizeof(move_cmd_t));
    if (s_queue == NULL) {
        return ESP_ERR_NO_MEM;
    }
    if (xTaskCreate(stepper_task, "stepper", 4096, NULL, 5, NULL) != pdPASS) {
        return ESP_ERR_NO_MEM;
    }
    s_inited = true;
    ESP_LOGI(TAG, "driver ready");
    return ESP_OK;
}

esp_err_t stepper_move(int32_t halfsteps)
{
    if (!s_inited) return ESP_ERR_INVALID_STATE;
    if (!within_limits(s_position + halfsteps)) return ESP_ERR_INVALID_ARG;
    s_jog = 0;
    move_cmd_t cmd = {.delta = halfsteps, .absolute = false};
    return xQueueSend(s_queue, &cmd, 0) == pdPASS ? ESP_OK : ESP_ERR_INVALID_STATE;
}

esp_err_t stepper_goto(int32_t target)
{
    if (!s_inited) return ESP_ERR_INVALID_STATE;
    if (!within_limits(target)) return ESP_ERR_INVALID_ARG;
    s_jog = 0;
    move_cmd_t cmd = {.absolute = true, .target = target};
    return xQueueSend(s_queue, &cmd, 0) == pdPASS ? ESP_OK : ESP_ERR_INVALID_STATE;
}

void stepper_stop(void)
{
    s_jog = 0;
    s_stop = true;
}

void stepper_abort(void)
{
    s_jog = 0;
    s_abort = true;
    s_release_requested = true;
}

void stepper_release(void)
{
    s_jog = 0;
    s_abort = true;
    s_release_requested = true;
}

void stepper_set_rpm(uint32_t rpm)
{
    if (rpm == 0) rpm = 1;
    s_cfg.rpm = rpm;
    store_state();
}

uint32_t stepper_get_rpm(void)
{
    return s_cfg.rpm;
}

void stepper_set_limits(int32_t min, int32_t max)
{
    if (min > max) {
        int32_t t = min;
        min = max;
        max = t;
    }
    s_cfg.limit_min = min;
    s_cfg.limit_max = max;
}

void stepper_get_limits(int32_t *min, int32_t *max)
{
    if (min) *min = s_cfg.limit_min;
    if (max) *max = s_cfg.limit_max;
}

void stepper_zero(void)
{
    s_position = 0;
    store_state();
}

int32_t stepper_position(void)
{
    return s_position;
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
    if (on) {
        s_jog = 0;
    } else {
        s_stop = true;
    }
}

void stepper_jog(int8_t dir)
{
    if (dir > 0) {
        s_jog = 1;
    } else if (dir < 0) {
        s_jog = -1;
    } else {
        s_jog = 0;
        s_release_requested = true;
    }
    if (s_jog != 0) {
        s_cfg.demo = false;
    }
}

int8_t stepper_jog_dir(void)
{
    return s_jog;
}

void stepper_print_status(void)
{
    int32_t rev = s_position / (int32_t)s_cfg.halfsteps_per_rev;
    int32_t rem = s_position % (int32_t)s_cfg.halfsteps_per_rev;
    int32_t pct = (int32_t)((int64_t)rem * 100 / (int32_t)s_cfg.halfsteps_per_rev);
    printf("position=%ld halfsteps (%ld rev %ld%%) moving=%d demo=%d rpm=%lu limits=[%ld,%ld]\n",
           (long)s_position, (long)rev, (long)pct,
           (int)s_moving, (int)s_cfg.demo, (unsigned long)s_cfg.rpm,
           (long)s_cfg.limit_min, (long)s_cfg.limit_max);
}
