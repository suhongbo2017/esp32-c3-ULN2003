#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "esp_log.h"
#include "sdkconfig.h"

#include "stepper.h"

static const char *TAG = "app";

static void print_help(void)
{
    printf("\n"
           "commands:\n"
           "  step <n>      move n half steps (negative = reverse, 4096/rev)\n"
           "  goto <n>      move to absolute half-step position\n"
           "  deg <d>       move d degrees\n"
           "  speed <rpm>   set output speed in RPM\n"
           "  stop          abort the current move and release coils\n"
           "  run / hold    enable / disable the demo sweep\n"
           "  release       de-energize coils\n"
           "  status        print position/speed/moving\n"
           "  help          this text\n");
}

/*
 * Console task.
 *
 * Do NOT call usb_serial_jtag_vfs_use_driver() here: with
 * CONFIG_ESP_CONSOLE_USB_SERIAL_JTAG=y the console is already routed, and
 * switching stdout to the VFS driver made the first ESP_LOGI()/printf()
 * die with a stack protection fault inside _vfprintf_r (seen on hardware).
 * stdout/stdin via the default console work fine.
 */
static void console_task(void *arg)
{
    char line[96];

    print_help();
    printf("motor> ");
    fflush(stdout);

    while (true) {
        if (fgets(line, sizeof(line), stdin) == NULL) {
            vTaskDelay(pdMS_TO_TICKS(50));
            continue;
        }
        line[strcspn(line, "\r\n")] = 0;
        if (line[0] == 0) {
            printf("motor> ");
            fflush(stdout);
            continue;
        }

        char *cmd = strtok(line, " ");
        char *arg = strtok(NULL, " ");
        if (cmd == NULL) continue;

        if (!strcmp(cmd, "help")) {
            print_help();
        } else if (!strcmp(cmd, "step") && arg) {
            printf("step %ld -> %s\n", strtol(arg, NULL, 0),
                   esp_err_to_name(stepper_move((int32_t)strtol(arg, NULL, 0))));
        } else if (!strcmp(cmd, "goto") && arg) {
            printf("goto %lld -> %s\n", strtoll(arg, NULL, 0),
                   esp_err_to_name(stepper_goto(strtoll(arg, NULL, 0))));
        } else if (!strcmp(cmd, "deg") && arg) {
            double d = strtod(arg, NULL);
            printf("deg %g (%ld half steps) -> %s\n", d, (long)(d * 4096.0 / 360.0),
                   esp_err_to_name(stepper_move((int32_t)(d * 4096.0 / 360.0))));
        } else if (!strcmp(cmd, "speed") && arg) {
            stepper_set_rpm((uint32_t)strtoul(arg, NULL, 0));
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
        printf("motor> ");
        fflush(stdout);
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
        .demo = CONFIG_STEPPER_DEMO_ENABLE,
    };
    ESP_ERROR_CHECK(stepper_init(&cfg));

    xTaskCreate(console_task, "console", 6144, NULL, 4, NULL);
}
