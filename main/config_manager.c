#include "config_manager.h"

#include <stddef.h>

#include "nvs.h"
#include "nvs_flash.h"

#define NVS_NAMESPACE           "toolbox"
#define NVS_KEY_BAUD            "uart_baud"
#define NVS_KEY_SWAP            "uart_swap"
#define NVS_KEY_UART_FONT       "uart_font"
#define NVS_KEY_ROT             "disp_rot"
#define NVS_KEY_BG              "disp_bg"
#define NVS_KEY_TEXT            "disp_txt"
#define NVS_KEY_UI_FONT         "disp_font"
#define NVS_KEY_WIFI_MODE       "wifi_mode"
#define NVS_KEY_WIFI_SSID       "wifi_ssid"
#define NVS_KEY_WIFI_PASS       "wifi_pass"

static const int s_baud_options[] = {
    1200, 2400, 4800, 9600, 19200, 38400, 57600,
    115200, 230400, 460800, 921600
};

static int clampi(int v, int lo, int hi)
{
    if (v < lo) {
        return lo;
    }
    if (v > hi) {
        return hi;
    }
    return v;
}

bool toolbox_cfg_baud_is_supported(int baud)
{
    for (size_t i = 0; i < sizeof(s_baud_options) / sizeof(s_baud_options[0]); ++i) {
        if (s_baud_options[i] == baud) {
            return true;
        }
    }
    return false;
}

static int baud_find_index(int baud)
{
    for (size_t i = 0; i < sizeof(s_baud_options) / sizeof(s_baud_options[0]); ++i) {
        if (s_baud_options[i] == baud) {
            return (int)i;
        }
    }
    return 7; /* 115200 */
}

int toolbox_cfg_step_baud(int current_baud, int step)
{
    int idx = baud_find_index(current_baud);
    int max_idx = (int)(sizeof(s_baud_options) / sizeof(s_baud_options[0])) - 1;
    idx = clampi(idx + step, 0, max_idx);
    return s_baud_options[idx];
}

int toolbox_cfg_map_tx_pin(const toolbox_uart_cfg_t *cfg, int pin_rx, int pin_tx)
{
    return cfg->swap_rx_tx ? pin_rx : pin_tx;
}

int toolbox_cfg_map_rx_pin(const toolbox_uart_cfg_t *cfg, int pin_rx, int pin_tx)
{
    return cfg->swap_rx_tx ? pin_tx : pin_rx;
}

static bool display_rotation_supported(int rotation)
{
    return rotation == 0 || rotation == 2 || rotation == 5 || rotation == 6;
}

esp_err_t toolbox_cfg_init_storage(void)
{
    esp_err_t err = nvs_flash_init();
    if (err == ESP_ERR_NVS_NO_FREE_PAGES || err == ESP_ERR_NVS_NEW_VERSION_FOUND) {
        ESP_ERROR_CHECK(nvs_flash_erase());
        err = nvs_flash_init();
    }
    return err;
}

void toolbox_cfg_load(toolbox_uart_cfg_t *cfg, int default_baud)
{
    nvs_handle_t h = 0;
    int32_t baud = default_baud;
    uint8_t swap = 0;
    uint8_t uart_font = cfg->uart_font_idx;
    esp_err_t err = nvs_open(NVS_NAMESPACE, NVS_READWRITE, &h);
    if (err != ESP_OK) {
        return;
    }

    err = nvs_get_i32(h, NVS_KEY_BAUD, &baud);
    if (err == ESP_OK && toolbox_cfg_baud_is_supported((int)baud)) {
        cfg->baud = (int)baud;
    }

    err = nvs_get_u8(h, NVS_KEY_SWAP, &swap);
    if (err == ESP_OK) {
        cfg->swap_rx_tx = (swap != 0);
    }

    err = nvs_get_u8(h, NVS_KEY_UART_FONT, &uart_font);
    if (err == ESP_OK) {
        cfg->uart_font_idx = uart_font;
    }

    nvs_close(h);
}

esp_err_t toolbox_cfg_save(const toolbox_uart_cfg_t *cfg)
{
    nvs_handle_t h = 0;
    esp_err_t err = nvs_open(NVS_NAMESPACE, NVS_READWRITE, &h);
    if (err != ESP_OK) {
        return err;
    }

    err = nvs_set_i32(h, NVS_KEY_BAUD, cfg->baud);
    if (err == ESP_OK) {
        err = nvs_set_u8(h, NVS_KEY_SWAP, cfg->swap_rx_tx ? 1 : 0);
    }
    if (err == ESP_OK) {
        err = nvs_set_u8(h, NVS_KEY_UART_FONT, cfg->uart_font_idx);
    }
    if (err == ESP_OK) {
        err = nvs_commit(h);
    }

    nvs_close(h);
    return err;
}

void toolbox_cfg_load_display(
    toolbox_display_cfg_t *cfg,
    int default_rotation,
    uint8_t default_bg,
    uint8_t default_text,
    uint8_t default_ui_font
)
{
    nvs_handle_t h = 0;
    int32_t rot = default_rotation;
    uint8_t bg = default_bg;
    uint8_t txt = default_text;
    uint8_t ui_font = default_ui_font;
    esp_err_t err = nvs_open(NVS_NAMESPACE, NVS_READWRITE, &h);
    if (err != ESP_OK) {
        return;
    }

    err = nvs_get_i32(h, NVS_KEY_ROT, &rot);
    if (err == ESP_OK && display_rotation_supported((int)rot)) {
        cfg->rotation_idx = (int)rot;
    }

    err = nvs_get_u8(h, NVS_KEY_BG, &bg);
    if (err == ESP_OK) {
        cfg->bg_color_idx = bg;
    }

    err = nvs_get_u8(h, NVS_KEY_TEXT, &txt);
    if (err == ESP_OK) {
        cfg->text_color_idx = txt;
    }

    err = nvs_get_u8(h, NVS_KEY_UI_FONT, &ui_font);
    if (err == ESP_OK) {
        cfg->ui_font_idx = ui_font;
    }

    nvs_close(h);
}

esp_err_t toolbox_cfg_save_display(const toolbox_display_cfg_t *cfg)
{
    nvs_handle_t h = 0;
    esp_err_t err = nvs_open(NVS_NAMESPACE, NVS_READWRITE, &h);
    if (err != ESP_OK) {
        return err;
    }

    err = nvs_set_i32(h, NVS_KEY_ROT, cfg->rotation_idx);
    if (err == ESP_OK) {
        err = nvs_set_u8(h, NVS_KEY_BG, cfg->bg_color_idx);
    }
    if (err == ESP_OK) {
        err = nvs_set_u8(h, NVS_KEY_TEXT, cfg->text_color_idx);
    }
    if (err == ESP_OK) {
        err = nvs_set_u8(h, NVS_KEY_UI_FONT, cfg->ui_font_idx);
    }
    if (err == ESP_OK) {
        err = nvs_commit(h);
    }

    nvs_close(h);
    return err;
}

void toolbox_cfg_load_wifi(toolbox_wifi_cfg_t *cfg)
{
    nvs_handle_t h = 0;
    uint8_t mode = 0;
    size_t ssid_len = sizeof(cfg->sta_ssid);
    size_t pass_len = sizeof(cfg->sta_pass);
    esp_err_t err = nvs_open(NVS_NAMESPACE, NVS_READWRITE, &h);
    if (err != ESP_OK) {
        return;
    }

    err = nvs_get_u8(h, NVS_KEY_WIFI_MODE, &mode);
    if (err == ESP_OK && mode <= 2) {
        cfg->mode = mode;
    }

    err = nvs_get_str(h, NVS_KEY_WIFI_SSID, cfg->sta_ssid, &ssid_len);
    if (err != ESP_OK) {
        cfg->sta_ssid[0] = '\0';
    }

    err = nvs_get_str(h, NVS_KEY_WIFI_PASS, cfg->sta_pass, &pass_len);
    if (err != ESP_OK) {
        cfg->sta_pass[0] = '\0';
    }

    nvs_close(h);
}

esp_err_t toolbox_cfg_save_wifi(const toolbox_wifi_cfg_t *cfg)
{
    nvs_handle_t h = 0;
    esp_err_t err = nvs_open(NVS_NAMESPACE, NVS_READWRITE, &h);
    if (err != ESP_OK) {
        return err;
    }

    err = nvs_set_u8(h, NVS_KEY_WIFI_MODE, cfg->mode);
    if (err == ESP_OK) {
        err = nvs_set_str(h, NVS_KEY_WIFI_SSID, cfg->sta_ssid);
    }
    if (err == ESP_OK) {
        err = nvs_set_str(h, NVS_KEY_WIFI_PASS, cfg->sta_pass);
    }
    if (err == ESP_OK) {
        err = nvs_commit(h);
    }

    nvs_close(h);
    return err;
}
