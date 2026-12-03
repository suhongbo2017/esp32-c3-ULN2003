#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "esp_log.h"
#include "driver/gpio.h"
#include "sdkconfig.h"

#include "stepper.h"

static const char *TAG = "app";

static void print_help(void)
{
    printf("\n"
           "commands:\n"
           "  step <n>        move n half steps (4096/rev, negative = reverse)\n"
           "  goto <n>        move to absolute half-step position\n"
           "  deg <d>         move d degrees\n"
           "  jog <+1|-1|0>   continuous run forward/reverse/stop\n"
           "  speed <rpm>     set cruise speed (output shaft)\n"
           "  stop            decelerate and hold position\n"
           "  abort           stop immediately and release coils\n"
           "  run / hold      enable / disable the demo sweep\n"
           "  release         de-energize coils\n"
           "  zero            set current position as 0\n"
           "  limit <a> <b>   set soft limits in half steps\n"
           "  cfg             print driver configuration\n"
           "  status          print position/speed/limits\n"
           "  help            this text\n");
}

/* Do NOT call usb_serial_jtag_vfs_use_driver() here: the console is already
 * routed with CONFIG_ESP_CONSOLE_USB_SERIAL_JTAG=y and switching stdout to the
 * VFS driver crashed inside _vfprintf_r (see docs/NOTES.md). */
static void handle_line(char *line);

static void console_task(void *arg)
{
    char line[96];
    size_t len = 0;

    print_help();
    printf("motor> ");
    fflush(stdout);

    while (true) {
        int c = fgetc(stdin);
        if (c == EOF) {
            vTaskDelay(pdMS_TO_TICKS(10));
            continue;
        }
        if (c == '\r' || c == '\n') {
            printf("\r\n");
            line[len] = 0;
            if (len > 0) {
                handle_line(line);
            }
            len = 0;
            printf("motor> ");
            fflush(stdout);
            continue;
        }
        if (c == 8 || c == 127) {          /* backspace */
            if (len > 0) {
                len--;
                printf("\b \b");
                fflush(stdout);
            }
            continue;
        }
        if (c >= 32 && c < 127 && len + 1 < sizeof(line)) {
            line[len++] = (char)c;
            fputc(c, stdout);              /* echo, some terminals do not */
            fflush(stdout);
        }
    }
}

static void handle_line(char *line)
{
    char *cmd = strtok(line, " ");
    char *a1 = strtok(NULL, " ");
    char *a2 = strtok(NULL, " ");
    if (cmd == NULL || cmd[0] == 0) {
        return;
    }
        if (!strcmp(cmd, "help")) {
            print_help();
        } else if (!strcmp(cmd, "step") && a1) {
            long n = strtol(a1, NULL, 0);
            printf("step %ld -> %s\n", n, esp_err_to_name(stepper_move((int32_t)n)));
        } else if (!strcmp(cmd, "goto") && a1) {
            long long n = strtoll(a1, NULL, 0);
            printf("goto %lld -> %s\n", n, esp_err_to_name(stepper_goto((int32_t)n)));
        } else if (!strcmp(cmd, "deg") && a1) {
            double d = strtod(a1, NULL);
            int32_t hs = (int32_t)(d * 4096.0 / 360.0);
            printf("deg %g (%ld half steps) -> %s\n", d, (long)hs,
                   esp_err_to_name(stepper_move(hs)));
        } else if (!strcmp(cmd, "jog") && a1) {
            int dir = atoi(a1);
            stepper_jog(dir > 0 ? 1 : (dir < 0 ? -1 : 0));
            printf("jog %s\n", dir > 0 ? "forward" : (dir < 0 ? "reverse" : "stopped"));
        } else if (!strcmp(cmd, "speed") && a1) {
            stepper_set_rpm((uint32_t)strtoul(a1, NULL, 0));
            printf("speed %u rpm\n", (unsigned)stepper_get_rpm());
        } else if (!strcmp(cmd, "stop")) {
            stepper_stop();
            stepper_set_demo(false);
            printf("stopping\n");
        } else if (!strcmp(cmd, "abort")) {
            stepper_abort();
            stepper_set_demo(false);
            printf("aborted, coils released\n");
        } else if (!strcmp(cmd, "run")) {
            stepper_set_demo(true);
            printf("demo sweep on\n");
        } else if (!strcmp(cmd, "hold")) {
            stepper_set_demo(false);
            printf("demo sweep off\n");
        } else if (!strcmp(cmd, "release")) {
            stepper_release();
            printf("coils released\n");
        } else if (!strcmp(cmd, "zero")) {
            stepper_zero();
            printf("position zeroed\n");
        } else if (!strcmp(cmd, "limit") && a1 && a2) {
            int32_t lo = (int32_t)strtol(a1, NULL, 0);
            int32_t hi = (int32_t)strtol(a2, NULL, 0);
            stepper_set_limits(lo, hi);
            stepper_get_limits(&lo, &hi);
            printf("limits [%ld,%ld]\n", (long)lo, (long)hi);
        } else if (!strcmp(cmd, "cfg")) {
            printf("gpio=%d,%d,%d,%d halfsteps/rev=%ld accel=%ld max_pps=%d persist=%d\n",
                   CONFIG_STEPPER_IN1_GPIO, CONFIG_STEPPER_IN2_GPIO,
                   CONFIG_STEPPER_IN3_GPIO, CONFIG_STEPPER_IN4_GPIO,
                   (long)CONFIG_STEPPER_HALFSTEPS_PER_REV,
                   (long)CONFIG_STEPPER_ACCEL_STEPS,
                   CONFIG_STEPPER_MAX_PPS,
                   (int)CONFIG_STEPPER_PERSIST);
        } else if (!strcmp(cmd, "status")) {
            stepper_print_status();
        } else {
            printf("unknown command: %s (try help)\n", cmd);
        }
}

/* BOOT button (GPIO0, active low) as a physical "stop demo" fallback. */
static void boot_button_task(void *arg)
{
    gpio_config_t io = {
        .pin_bit_mask = 1ULL << 0,
        .mode = GPIO_MODE_INPUT,
        .pull_up_en = GPIO_PULLUP_ENABLE,
        .pull_down_en = GPIO_PULLDOWN_DISABLE,
        .intr_type = GPIO_INTR_DISABLE,
    };
    gpio_config(&io);
    while (true) {
        if (gpio_get_level(0) == 0) {
            stepper_set_demo(false);
            stepper_stop();
            while (gpio_get_level(0) == 0) {
                vTaskDelay(pdMS_TO_TICKS(20));
            }
        }
        vTaskDelay(pdMS_TO_TICKS(30));
    }
}

void app_main(void)
{
    ESP_LOGI(TAG, "boot");

    stepper_config_t cfg = {
        .gpio = {
            CONFIG_STEPPER_IN1_GPIO,
            CONFIG_STEPPER_IN2_GPIO,
            CONFIG_STEPPER_IN3_GPIO,
            CONFIG_STEPPER_IN4_GPIO,
        },
        .halfsteps_per_rev = CONFIG_STEPPER_HALFSTEPS_PER_REV,
        .rpm = CONFIG_STEPPER_DEFAULT_RPM,
        .accel_steps = CONFIG_STEPPER_ACCEL_STEPS,
        .max_pps = CONFIG_STEPPER_MAX_PPS,
        .limit_min = CONFIG_STEPPER_LIMIT_MIN,
        .limit_max = CONFIG_STEPPER_LIMIT_MAX,
        .demo = CONFIG_STEPPER_DEMO_ENABLE,
        .persist = CONFIG_STEPPER_PERSIST,
    };
    ESP_ERROR_CHECK(stepper_init(&cfg));

    xTaskCreate(console_task, "console", 6144, NULL, 4, NULL);
    xTaskCreate(boot_button_task, "bootbtn", 2048, NULL, 3, NULL);
}
