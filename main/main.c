#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "esp_log.h"
#include "driver/usb_serial_jtag_vfs.h"
#include "sdkconfig.h"

#include "stepper.h"

static const char *TAG = "app";

static void print_help(void)
{
    printf("\n"
           "commands:\n"
           "  step <n>      move n half steps (negative = reverse, 4096/rev)\n"
           "  goto <n>      move to absolute half-step position\n"
           "  deg <d>       move d degrees (4096 half steps per rev)\n"
           "  speed <rpm>   set output speed in RPM\n"
           "  stop          abort the current move and release coils\n"
           "  run           enable demo sweep\n"
           "  hold          disable demo sweep (keeps position)\n"
           "  release       de-energize coils\n"
           "  status        print position/speed/moving\n"
           "  help          this text\n");
}

/*
 * Console runs on its own task: printf()/vfprintf() needs well over 1 KB of
 * stack, and the main task only has 3584 bytes. Printing the help text from
 * app_main overflowed it (stack protection fault seen on hardware), so all
 * printing happens here.
 */
static void console_task(void *arg)
{
    char line[96];

    print_help();
    while (true) {
        printf("motor> ");
        fflush(stdout);
        if (fgets(line, sizeof(line), stdin) == NULL) {
            vTaskDelay(pdMS_TO_TICKS(100));
            continue;
        }
        line[strcspn(line, "\r\n")] = 0;
        if (line[0] == 0) {
            continue;
        }

        char *cmd = strtok(line, " ");
        char *arg = strtok(NULL, " ");
        if (cmd == NULL) continue;

        if (!strcmp(cmd, "help")) {
            print_help();
        } else if (!strcmp(cmd, "step") && arg) {
            long n = strtol(arg, NULL, 0);
            esp_err_t err = stepper_move((int32_t)n);
            printf("step %ld -> %s\n", n, esp_err_to_name(err));
        } else if (!strcmp(cmd, "goto") && arg) {
            long long n = strtoll(arg, NULL, 0);
            esp_err_t err = stepper_goto(n);
            printf("goto %lld -> %s\n", n, esp_err_to_name(err));
        } else if (!strcmp(cmd, "deg") && arg) {
            double d = strtod(arg, NULL);
            int32_t hs = (int32_t)(d * 4096.0 / 360.0);
            esp_err_t err = stepper_move(hs);
            printf("deg %g (%ld half steps) -> %s\n", d, (long)hs, esp_err_to_name(err));
        } else if (!strcmp(cmd, "speed") && arg) {
            uint32_t rpm = (uint32_t)strtoul(arg, NULL, 0);
            stepper_set_rpm(rpm);
            printf("speed %u rpm\n", (unsigned)stepper_get_rpm());
        } else if (!strcmp(cmd, "stop")) {
            stepper_stop();
            stepper_set_demo(false);
            printf("stopped, coils released\n");
        } else if (!strcmp(cmd, "run")) {
            stepper_set_demo(true);
            printf("demo sweep on\n");
        } else if (!strcmp(cmd, "hold")) {
            stepper_set_demo(false);
            printf("demo sweep off\n");
        } else if (!strcmp(cmd, "release")) {
            stepper_release();
            printf("coils released\n");
        } else if (!strcmp(cmd, "status")) {
            stepper_print_status();
        } else {
            printf("unknown command: %s (try help)\n", cmd);
        }
    }
}

void app_main(void)
{
    /* Route stdin/stdout through the USB Serial/JTAG driver so fgets() works. */
    usb_serial_jtag_vfs_use_driver();

    ESP_LOGI(TAG, "ESP32-C3 + ULN2003 + 28BYJ-48 stepper");

    stepper_config_t cfg = {
        .gpio = {
            CONFIG_STEPPER_IN1_GPIO,
            CONFIG_STEPPER_IN2_GPIO,
            CONFIG_STEPPER_IN3_GPIO,
            CONFIG_STEPPER_IN4_GPIO,
        },
        .halfsteps_per_rev = CONFIG_STEPPER_HALFSTEPS_PER_REV,
        .rpm = CONFIG_STEPPER_DEFAULT_RPM,
        .demo = CONFIG_STEPPER_DEMO_ENABLE,
    };
    ESP_ERROR_CHECK(stepper_init(&cfg));

    xTaskCreate(console_task, "console", 6144, NULL, 4, NULL);
}
