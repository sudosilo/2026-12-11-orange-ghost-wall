idf_component_register(SRCS "cam_main.c" "../../firmware/main/sense.c"
                       INCLUDE_DIRS "." "../../firmware/main"
                       REQUIRES esp_wifi nvs_flash esp_timer)
