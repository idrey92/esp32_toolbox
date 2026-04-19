#pragma once

#include <stddef.h>

#include "driver/uart.h"
#include "esp_err.h"

#include "config_manager.h"

typedef void (*toolbox_uart_rx_cb_t)(char c, void *ctx);

esp_err_t toolbox_uart_init(uart_port_t port, const toolbox_uart_cfg_t *cfg, int pin_rx, int pin_tx);
esp_err_t toolbox_uart_apply(uart_port_t port, const toolbox_uart_cfg_t *cfg, int pin_rx, int pin_tx);
void toolbox_uart_poll(uart_port_t port, toolbox_uart_rx_cb_t cb, void *ctx);
