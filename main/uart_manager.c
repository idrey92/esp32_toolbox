#include "uart_manager.h"

esp_err_t toolbox_uart_init(uart_port_t port, const toolbox_uart_cfg_t *cfg, int pin_rx, int pin_tx)
{
    esp_err_t err;
    uart_config_t uart_cfg = {
        .baud_rate = cfg->baud,
        .data_bits = UART_DATA_8_BITS,
        .parity = UART_PARITY_DISABLE,
        .stop_bits = UART_STOP_BITS_1,
        .flow_ctrl = UART_HW_FLOWCTRL_DISABLE,
    };

    if (!uart_is_driver_installed(port)) {
        err = uart_driver_install(port, 2048, 0, 0, NULL, 0);
        if (err != ESP_OK) {
            return err;
        }
    }
    err = uart_param_config(port, &uart_cfg);
    if (err != ESP_OK) {
        return err;
    }
    return uart_set_pin(
        port,
        toolbox_cfg_map_tx_pin(cfg, pin_rx, pin_tx),
        toolbox_cfg_map_rx_pin(cfg, pin_rx, pin_tx),
        UART_PIN_NO_CHANGE,
        UART_PIN_NO_CHANGE
    );
}

esp_err_t toolbox_uart_apply(uart_port_t port, const toolbox_uart_cfg_t *cfg, int pin_rx, int pin_tx)
{
    esp_err_t err = uart_set_baudrate(port, (uint32_t)cfg->baud);
    if (err != ESP_OK) {
        return err;
    }
    err = uart_set_pin(
        port,
        toolbox_cfg_map_tx_pin(cfg, pin_rx, pin_tx),
        toolbox_cfg_map_rx_pin(cfg, pin_rx, pin_tx),
        UART_PIN_NO_CHANGE,
        UART_PIN_NO_CHANGE
    );
    if (err != ESP_OK) {
        return err;
    }
    return uart_flush_input(port);
}

void toolbox_uart_poll(uart_port_t port, toolbox_uart_rx_cb_t cb, void *ctx)
{
    uint8_t data[128];
    int len = uart_read_bytes(port, data, sizeof(data), 0);
    if (len <= 0 || cb == NULL) {
        return;
    }

    for (int i = 0; i < len; ++i) {
        cb((char)data[i], ctx);
    }
}
