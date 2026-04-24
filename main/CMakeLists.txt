idf_component_register(SRCS "uart_manager.c" "config_manager.c" "main.c"
                    INCLUDE_DIRS "." "include"
                    REQUIRES driver nvs_flash lvgl fatfs sdmmc esp_wifi esp_netif esp_event)

target_link_libraries(${COMPONENT_LIB} INTERFACE "-Wl,--wrap=sdmmc_init_spi_crc")
