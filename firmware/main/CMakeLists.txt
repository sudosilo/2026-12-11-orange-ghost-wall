idf_component_register(SRCS "main.c" "sense.c" "screen.c"
                       INCLUDE_DIRS "."
                       REQUIRES esp_wifi esp_lcd driver nvs_flash esp_timer)
