#pragma once

#include <stdbool.h>
#include <stdint.h>

#include "esp_err.h"

typedef struct {
    int baud;
    bool swap_rx_tx;
    uint8_t uart_font_idx;
} toolbox_uart_cfg_t;

typedef struct {
    int rotation_idx;
    uint8_t bg_color_idx;
    uint8_t text_color_idx;
    uint8_t ui_font_idx;
} toolbox_display_cfg_t;

typedef struct {
    uint8_t mode;          /* 0=OFF, 1=AP, 2=STA */
    char sta_ssid[33];
    char sta_pass[65];
} toolbox_wifi_cfg_t;

esp_err_t toolbox_cfg_init_storage(void);
void toolbox_cfg_load(toolbox_uart_cfg_t *cfg, int default_baud);
esp_err_t toolbox_cfg_save(const toolbox_uart_cfg_t *cfg);
void toolbox_cfg_load_display(
    toolbox_display_cfg_t *cfg,
    int default_rotation,
    uint8_t default_bg,
    uint8_t default_text,
    uint8_t default_ui_font
);
esp_err_t toolbox_cfg_save_display(const toolbox_display_cfg_t *cfg);
void toolbox_cfg_load_wifi(toolbox_wifi_cfg_t *cfg);
esp_err_t toolbox_cfg_save_wifi(const toolbox_wifi_cfg_t *cfg);

bool toolbox_cfg_baud_is_supported(int baud);
int toolbox_cfg_step_baud(int current_baud, int step);

int toolbox_cfg_map_tx_pin(const toolbox_uart_cfg_t *cfg, int pin_rx, int pin_tx);
int toolbox_cfg_map_rx_pin(const toolbox_uart_cfg_t *cfg, int pin_rx, int pin_tx);
