idf_component_register(SRCS "main.c" "stepper.c"
                       INCLUDE_DIRS "."
                       REQUIRES driver nvs_flash esp_timer)
