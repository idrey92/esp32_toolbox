idf_component_register(SRCS "uart_manager.c" "config_manager.c" "main.c"
                    INCLUDE_DIRS "." "include"
                    REQUIRES driver nvs_flash lvgl)
