#include <stdbool.h>
#include <stdint.h>
#include <stdlib.h>
#include <stdio.h>
#include <string.h>
#include <sys/stat.h>

#include "driver/gpio.h"
#include "driver/spi_master.h"
#include "esp_err.h"
#include "esp_event.h"
#include "esp_log.h"
#include "esp_netif.h"
#include "esp_http_server.h"
#include "esp_vfs_fat.h"
#include "esp_wifi.h"
#include "freertos/FreeRTOS.h"
#include "freertos/queue.h"
#include "freertos/semphr.h"
#include "freertos/task.h"
#include "lvgl.h"
#include "sdmmc_cmd.h"
#include "driver/sdspi_host.h"
#include "rom/ets_sys.h"

#include "config_manager.h"
#include "uart_manager.h"

/*
 * ESP32-2432S028R common pins:
 * LCD: MOSI=13, SCLK=14, CS=15, DC=2, RST=12, BL=21
 * TOUCH (XPT2046): CLK=25, CS=33, DIN=32, DOUT=39, IRQ=36
 */
#define LCD_HOST                SPI2_HOST
#define LCD_PIN_MOSI            13
#define LCD_PIN_CLK             14
#define LCD_PIN_CS              15
#define LCD_PIN_DC              2
#define LCD_PIN_RST             12
#define LCD_PIN_BCKL            21

#define TOUCH_ENABLED           1
#define TOUCH_PIN_MOSI          32
#define TOUCH_PIN_MISO          39
#define TOUCH_PIN_CLK           25
#define TOUCH_PIN_CS            33
#define TOUCH_PIN_IRQ           36

#define SD_HOST                 SPI3_HOST
#define SD_PIN_MOSI             23
#define SD_PIN_MISO             19
#define SD_PIN_CLK              18
#define SD_PIN_CS               5
#define SD_PIN_CD               34
#define SD_MOUNT_POINT          "/sdcard"

/* Touch calibration for ESP32-2432S028R */
#define TOUCH_RAW_X_MIN         260
#define TOUCH_RAW_X_MAX         3850
#define TOUCH_RAW_Y_MIN         260
#define TOUCH_RAW_Y_MAX         3850
#define TOUCH_SWAP_XY           1
#define TOUCH_INVERT_X          1
#define TOUCH_INVERT_Y          1

#define LCD_SIZE_LONG           320
#define LCD_SIZE_SHORT          240
/*
 * Orientation/color calibration:
 * DEFAULT_ROTATION_IDX: use 5 or 6 (landscape for this UI)
 * LCD_COLOR_BGR: 0 for RGB panels, 1 for BGR panels
 */
#define DEFAULT_ROTATION_IDX    6
#define LCD_COLOR_BGR           0

#define UART_DEFAULT_BAUD       115200
#define UART_PORT               UART_NUM_2
#define UART_PIN_RX             16
#define UART_PIN_TX             17
#define UART_RX_ONLY            1

#define LVGL_DRAW_BUF_LINES     40
#define UI_TOP_BAR_H            32
#define UI_PAD                  8
#define UART_TEXT_MAX_CHARS     6000
#define UI_TOUCH_LOCKOUT_MS     300
#define DISP_BG_COLOR_COUNT     4
#define DISP_TEXT_COLOR_COUNT   4
#define FONT_SIZE_COUNT         4
#define UART_DEFAULT_FONT_IDX   1
#define DISP_DEFAULT_FONT_IDX   1
#define TB_WIFI_MODE_OFF        0
#define TB_WIFI_MODE_AP         1
#define TB_WIFI_MODE_STA        2
#define WIFI_AP_SSID            "ESP32-TOOLBOX"
#define WIFI_AP_PASS            "12345678"
#define WEB_UART_RING_SIZE      8192
#define WEB_UART_CHUNK_MAX      512

static const char *TAG = "toolbox_lvgl";

#define TB_DBGI(...) do { } while (0)

/* Workaround for some TF cards on SDSPI: CMD59 (CRC_ON_OFF) may return
 * "not supported" even though card works normally afterwards. */
esp_err_t __real_sdmmc_init_spi_crc(sdmmc_card_t *card);
esp_err_t __wrap_sdmmc_init_spi_crc(sdmmc_card_t *card)
{
    esp_err_t err = __real_sdmmc_init_spi_crc(card);
    if (err == ESP_ERR_NOT_SUPPORTED) {
        ESP_LOGW(TAG, "SDSPI CRC_ON_OFF not supported; continue without CMD59");
        return ESP_OK;
    }
    return err;
}

static spi_device_handle_t s_lcd_spi;
static bool s_touch_ok;
static bool s_sd_mounted;
static bool s_uart_log_enabled;
static bool s_uart_log_busy;
static sdmmc_card_t *s_sd_card;
static FILE *s_uart_log_fp;
static uint32_t s_uart_log_flush_counter;
static QueueHandle_t s_uart_log_cmd_queue;
static QueueHandle_t s_uart_log_result_queue;
static SemaphoreHandle_t s_uart_log_mutex;
static uint32_t s_uart_log_op_started_ms;
static uint32_t s_sd_retry_after_ms;
typedef enum {
    UART_LOG_CMD_NONE = 0,
    UART_LOG_CMD_START,
    UART_LOG_CMD_STOP,
} uart_log_cmd_t;
typedef enum {
    UART_LOG_RES_NONE = 0,
    UART_LOG_RES_STARTED,
    UART_LOG_RES_STOPPED,
    UART_LOG_RES_START_TIMEOUT,
    UART_LOG_RES_START_FAILED,
    UART_LOG_RES_STOP_FAILED,
} uart_log_result_t;

static int s_lcd_w;
static int s_lcd_h;
static int s_active_rotation_idx;
static bool s_wifi_inited;

static toolbox_uart_cfg_t s_cfg = {
    .baud = UART_DEFAULT_BAUD,
    .swap_rx_tx = false,
    .uart_font_idx = UART_DEFAULT_FONT_IDX,
};
static toolbox_display_cfg_t s_disp_cfg = {
    .rotation_idx = DEFAULT_ROTATION_IDX,
    .bg_color_idx = 0,
    .text_color_idx = 0,
    .ui_font_idx = DISP_DEFAULT_FONT_IDX,
};
static toolbox_wifi_cfg_t s_wifi_cfg = {
    .mode = TB_WIFI_MODE_OFF,
    .sta_ssid = "",
    .sta_pass = "",
};
static bool s_cfg_dirty;
static const char *s_cfg_status = "Loaded";
static bool s_disp_dirty;
static const char *s_disp_status = "Loaded";
static bool s_wifi_dirty;
static const char *s_wifi_cfg_status = "Loaded";
static const char *s_wifi_runtime_status = "OFF";
static httpd_handle_t s_web_server;
static char s_web_uart_ring[WEB_UART_RING_SIZE];
static uint32_t s_web_uart_total;

static lv_color_t s_lvgl_draw_buf[LCD_SIZE_LONG * LVGL_DRAW_BUF_LINES];

static lv_obj_t *s_screen_main;
static lv_obj_t *s_screen_uart;
static lv_obj_t *s_screen_settings;
static lv_obj_t *s_screen_global_settings;
static lv_obj_t *s_screen_display_settings;
static lv_obj_t *s_screen_wifi_settings;

static lv_obj_t *s_uart_info_label;
static lv_obj_t *s_uart_textarea;
static uint32_t s_uart_chars;

static lv_obj_t *s_settings_uart_label;
static lv_obj_t *s_settings_baud_label;
static lv_obj_t *s_settings_font_label;
static lv_obj_t *s_settings_status_label;
static lv_obj_t *s_settings_log_label;
static lv_obj_t *s_disp_rot_label;
static lv_obj_t *s_disp_bg_label;
static lv_obj_t *s_disp_txt_label;
static lv_obj_t *s_disp_font_label;
static lv_obj_t *s_disp_status_label;
static lv_obj_t *s_wifi_mode_label;
static lv_obj_t *s_wifi_sta_ssid_label;
static lv_obj_t *s_wifi_status_label;
static uint32_t s_touch_ignore_until_ms;
static bool s_touch_wait_release;
static uint16_t s_spi_line_buf[LCD_SIZE_LONG];

#if LVGL_VERSION_MAJOR >= 9
#define UI_SCREEN_LOAD(scr) lv_screen_load(scr)
#else
#define UI_SCREEN_LOAD(scr) lv_scr_load(scr)
#endif

static inline uint16_t be16(uint16_t v)
{
    return (uint16_t)((v << 8) | (v >> 8));
}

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

static uint32_t ui_now_ms(void)
{
    return (uint32_t)(xTaskGetTickCount() * portTICK_PERIOD_MS);
}

static void ui_touch_lockout(void)
{
    s_touch_ignore_until_ms = ui_now_ms() + UI_TOUCH_LOCKOUT_MS;
    s_touch_wait_release = true;
}

static lv_color_t ui_bg_color_by_idx(uint8_t idx)
{
    switch (idx % DISP_BG_COLOR_COUNT) {
        case 1: return lv_color_hex(0x0A1A2A);
        case 2: return lv_color_hex(0x1B1B1B);
        case 3: return lv_color_hex(0x102214);
        default: return lv_color_black();
    }
}

static lv_color_t ui_text_color_by_idx(uint8_t idx)
{
    switch (idx % DISP_TEXT_COLOR_COUNT) {
        case 1: return lv_palette_main(LV_PALETTE_GREEN);
        case 2: return lv_palette_main(LV_PALETTE_YELLOW);
        case 3: return lv_palette_main(LV_PALETTE_CYAN);
        default: return lv_color_white();
    }
}

static const char *ui_color_name_bg(uint8_t idx)
{
    static const char *names[DISP_BG_COLOR_COUNT] = {"Black", "Blue", "Gray", "Green"};
    return names[idx % DISP_BG_COLOR_COUNT];
}

static const char *ui_color_name_text(uint8_t idx)
{
    static const char *names[DISP_TEXT_COLOR_COUNT] = {"White", "Green", "Yellow", "Cyan"};
    return names[idx % DISP_TEXT_COLOR_COUNT];
}

static const lv_font_t *ui_font_by_idx(uint8_t idx)
{
    switch (idx % FONT_SIZE_COUNT) {
        case 0: return &lv_font_montserrat_12;
        case 2: return &lv_font_montserrat_16;
        case 3: return &lv_font_montserrat_18;
        default: return &lv_font_montserrat_14;
    }
}

static const char *ui_font_name(uint8_t idx)
{
    static const char *names[FONT_SIZE_COUNT] = {"12", "14", "16", "18"};
    return names[idx % FONT_SIZE_COUNT];
}

static int uart_tx_pin(void);
static int uart_rx_pin(void);
static void ui_update_info_labels(void);
static bool sdcard_is_present(void);
static esp_err_t wifi_apply_mode(void);
static void web_uart_push_char(char c);
static esp_err_t web_server_start(void);

static const char *wifi_mode_name(uint8_t mode)
{
    switch (mode) {
        case TB_WIFI_MODE_AP: return "AP";
        case TB_WIFI_MODE_STA: return "STA";
        default: return "OFF";
    }
}

static esp_err_t wifi_ensure_init(void)
{
    esp_err_t err;
    if (s_wifi_inited) {
        return ESP_OK;
    }

    err = esp_netif_init();
    if (err != ESP_OK && err != ESP_ERR_INVALID_STATE) {
        return err;
    }
    err = esp_event_loop_create_default();
    if (err != ESP_OK && err != ESP_ERR_INVALID_STATE) {
        return err;
    }

    wifi_init_config_t cfg = WIFI_INIT_CONFIG_DEFAULT();
    err = esp_wifi_init(&cfg);
    if (err != ESP_OK && err != ESP_ERR_INVALID_STATE) {
        return err;
    }

    esp_netif_create_default_wifi_ap();
    esp_netif_create_default_wifi_sta();
    ESP_ERROR_CHECK(esp_wifi_set_storage(WIFI_STORAGE_RAM));
    s_wifi_inited = true;
    return ESP_OK;
}

static esp_err_t wifi_apply_mode(void)
{
    esp_err_t err;
    wifi_config_t wifi_cfg;

    if (s_wifi_cfg.mode == TB_WIFI_MODE_OFF && !s_wifi_inited) {
        s_wifi_runtime_status = "WiFi OFF";
        return ESP_OK;
    }

    err = wifi_ensure_init();
    if (err != ESP_OK) {
        s_wifi_runtime_status = "Init failed";
        return err;
    }

    if (s_wifi_cfg.mode == TB_WIFI_MODE_OFF) {
        esp_wifi_stop();
        err = esp_wifi_set_mode(WIFI_MODE_NULL);
        if (err != ESP_OK) {
            s_wifi_runtime_status = "Mode NULL failed";
            return err;
        }
        s_wifi_runtime_status = "WiFi OFF";
        return ESP_OK;
    }

    memset(&wifi_cfg, 0, sizeof(wifi_cfg));
    esp_wifi_stop();

    if (s_wifi_cfg.mode == TB_WIFI_MODE_AP) {
        wifi_cfg.ap.channel = 1;
        wifi_cfg.ap.max_connection = 4;
        wifi_cfg.ap.authmode = WIFI_AUTH_WPA_WPA2_PSK;
        strncpy((char *)wifi_cfg.ap.ssid, WIFI_AP_SSID, sizeof(wifi_cfg.ap.ssid) - 1);
        strncpy((char *)wifi_cfg.ap.password, WIFI_AP_PASS, sizeof(wifi_cfg.ap.password) - 1);
        wifi_cfg.ap.ssid_len = (uint8_t)strlen((char *)wifi_cfg.ap.ssid);
        if (strlen(WIFI_AP_PASS) < 8) {
            wifi_cfg.ap.authmode = WIFI_AUTH_OPEN;
        }

        err = esp_wifi_set_mode(WIFI_MODE_AP);
        if (err != ESP_OK) {
            s_wifi_runtime_status = "AP mode failed";
            return err;
        }
        err = esp_wifi_set_config(WIFI_IF_AP, &wifi_cfg);
        if (err != ESP_OK) {
            s_wifi_runtime_status = "AP cfg failed";
            return err;
        }
        err = esp_wifi_start();
        if (err != ESP_OK) {
            s_wifi_runtime_status = "AP start failed";
            return err;
        }
        s_wifi_runtime_status = "AP started";
        return ESP_OK;
    }

    if (s_wifi_cfg.sta_ssid[0] == '\0') {
        s_wifi_runtime_status = "STA SSID empty";
        return ESP_ERR_INVALID_ARG;
    }

    strncpy((char *)wifi_cfg.sta.ssid, s_wifi_cfg.sta_ssid, sizeof(wifi_cfg.sta.ssid) - 1);
    strncpy((char *)wifi_cfg.sta.password, s_wifi_cfg.sta_pass, sizeof(wifi_cfg.sta.password) - 1);
    wifi_cfg.sta.scan_method = WIFI_ALL_CHANNEL_SCAN;
    wifi_cfg.sta.failure_retry_cnt = 3;

    err = esp_wifi_set_mode(WIFI_MODE_STA);
    if (err != ESP_OK) {
        s_wifi_runtime_status = "STA mode failed";
        return err;
    }
    err = esp_wifi_set_config(WIFI_IF_STA, &wifi_cfg);
    if (err != ESP_OK) {
        s_wifi_runtime_status = "STA cfg failed";
        return err;
    }
    err = esp_wifi_start();
    if (err != ESP_OK) {
        s_wifi_runtime_status = "STA start failed";
        return err;
    }
    err = esp_wifi_connect();
    if (err != ESP_OK) {
        s_wifi_runtime_status = "STA connect failed";
        return err;
    }
    s_wifi_runtime_status = "STA connecting";
    return ESP_OK;
}

static void web_uart_push_char(char c)
{
    s_web_uart_ring[s_web_uart_total % WEB_UART_RING_SIZE] = c;
    s_web_uart_total++;
}

static void web_json_escape(const char *src, char *dst, size_t dst_len)
{
    size_t j = 0;
    for (size_t i = 0; src[i] != '\0' && j + 2 < dst_len; ++i) {
        char c = src[i];
        if (c == '"' || c == '\\') {
            if (j + 3 >= dst_len) {
                break;
            }
            dst[j++] = '\\';
            dst[j++] = c;
        } else if ((unsigned char)c < 32) {
            dst[j++] = ' ';
        } else {
            dst[j++] = c;
        }
    }
    dst[j] = '\0';
}

static esp_err_t web_index_get(httpd_req_t *req)
{
    static const char page[] =
        "<!doctype html><html><head><meta charset='utf-8'/>"
        "<meta name='viewport' content='width=device-width,initial-scale=1'/>"
        "<title>ESP32 Toolbox</title><style>"
        "body{margin:0;font-family:system-ui;background:#0b1220;color:#e8eefc}"
        ".top{padding:12px 16px;background:#12213d;font-weight:700}"
        ".grid{display:grid;grid-template-columns:1fr 1fr;gap:12px;padding:12px}"
        ".tile{background:#182b4f;border-radius:14px;padding:14px;cursor:pointer;text-align:center}"
        ".tile:hover{background:#224071}.panel{display:none;padding:12px}"
        "textarea,input,select,button{width:100%;box-sizing:border-box;margin:6px 0;padding:10px;border-radius:8px;border:0}"
        "textarea{height:260px;background:#0d162b;color:#bde8bd;font-family:monospace}"
        "button{background:#2f6fed;color:#fff;font-weight:600}.hint{opacity:.8;font-size:13px}"
        ".row{display:grid;grid-template-columns:1fr 1fr;gap:8px}"
        "</style></head><body><div class='top'>ESP32 Toolbox Web</div>"
        "<div class='grid'><div class='tile' onclick='openPanel(\"uart\")'>UART Monitor</div>"
        "<div class='tile' onclick='openPanel(\"wifi\")'>WiFi Settings</div></div>"
        "<div id='uart' class='panel'><button onclick='openPanel(\"menu\")'>Back</button>"
        "<textarea id='log' readonly>UART monitor ready\\n</textarea><div class='hint'>Auto-poll every 250ms</div></div>"
        "<div id='wifi' class='panel'><button onclick='openPanel(\"menu\")'>Back</button>"
        "<label>Mode</label><select id='mode'><option value='0'>OFF</option><option value='1'>AP</option><option value='2'>STA</option></select>"
        "<label>STA SSID</label><input id='ssid' placeholder='WiFi name'/>"
        "<label>STA Password</label><input id='pass' type='password' placeholder='WiFi password'/>"
        "<div class='row'><button onclick='saveWifi()'>Save</button><button onclick='applyWifi()'>Apply</button></div>"
        "<div id='wstat' class='hint'></div></div>"
        "<script>"
        "let seq=0;let p='menu';"
        "function openPanel(n){p=n;document.getElementById('uart').style.display=n==='uart'?'block':'none';"
        "document.getElementById('wifi').style.display=n==='wifi'?'block':'none';"
        "document.querySelector('.grid').style.display=n==='menu'?'grid':'none';if(n==='wifi')loadWifi();}"
        "async function poll(){if(p==='uart'){try{let r=await fetch('/api/uart?from='+seq);let j=await r.json();"
        "seq=j.next||seq;if(j.data){let t=document.getElementById('log');t.value+=j.data;if(t.value.length>12000)t.value=t.value.slice(-8000);t.scrollTop=t.scrollHeight;}}catch(e){}}"
        "setTimeout(poll,250);} poll();"
        "async function loadWifi(){let r=await fetch('/api/wifi');let j=await r.json();"
        "document.getElementById('mode').value=''+j.mode;document.getElementById('ssid').value=j.ssid||'';"
        "document.getElementById('pass').value=j.pass||'';document.getElementById('wstat').textContent='Cfg: '+j.cfg_status+' | Run: '+j.run_status;}"
        "async function saveWifi(){const b='mode='+encodeURIComponent(document.getElementById('mode').value)+'&ssid='+encodeURIComponent(document.getElementById('ssid').value)+'&pass='+encodeURIComponent(document.getElementById('pass').value);"
        "await fetch('/api/wifi',{method:'POST',headers:{'Content-Type':'application/x-www-form-urlencoded'},body:b});loadWifi();}"
        "async function applyWifi(){await fetch('/api/wifi/apply',{method:'POST'});loadWifi();}"
        "</script></body></html>";
    httpd_resp_set_type(req, "text/html");
    return httpd_resp_send(req, page, HTTPD_RESP_USE_STRLEN);
}

static esp_err_t web_uart_get(httpd_req_t *req)
{
    char query[64];
    char from_s[16];
    uint32_t from = 0;
    uint32_t total = s_web_uart_total;
    char data[WEB_UART_CHUNK_MAX + 1];
    char resp[WEB_UART_CHUNK_MAX + 96];
    size_t out = 0;

    if (httpd_req_get_url_query_str(req, query, sizeof(query)) == ESP_OK &&
        httpd_query_key_value(query, "from", from_s, sizeof(from_s)) == ESP_OK) {
        from = (uint32_t)strtoul(from_s, NULL, 10);
    }

    if (from + WEB_UART_RING_SIZE < total) {
        from = total - WEB_UART_RING_SIZE;
    }
    uint32_t available = total - from;
    if (available > WEB_UART_CHUNK_MAX) {
        available = WEB_UART_CHUNK_MAX;
    }

    for (uint32_t i = 0; i < available && out + 2 < sizeof(data); ++i) {
        char c = s_web_uart_ring[(from + i) % WEB_UART_RING_SIZE];
        if (c == '"' || c == '\\') {
            data[out++] = '\\';
            data[out++] = c;
        } else if (c == '\n') {
            data[out++] = '\\';
            data[out++] = 'n';
        } else if (c == '\r') {
        } else if ((unsigned char)c < 32) {
            data[out++] = ' ';
        } else {
            data[out++] = c;
        }
    }
    data[out] = '\0';

    snprintf(resp, sizeof(resp), "{\"next\":%lu,\"data\":\"%s\"}",
             (unsigned long)(from + available), data);
    httpd_resp_set_type(req, "application/json");
    return httpd_resp_send(req, resp, HTTPD_RESP_USE_STRLEN);
}

static esp_err_t web_wifi_get(httpd_req_t *req)
{
    char ssid[96];
    char pass[160];
    char resp[512];
    web_json_escape(s_wifi_cfg.sta_ssid, ssid, sizeof(ssid));
    web_json_escape(s_wifi_cfg.sta_pass, pass, sizeof(pass));
    snprintf(resp, sizeof(resp),
             "{\"mode\":%u,\"ssid\":\"%s\",\"pass\":\"%s\",\"cfg_status\":\"%s\",\"run_status\":\"%s\"}",
             (unsigned)s_wifi_cfg.mode, ssid, pass, s_wifi_cfg_status, s_wifi_runtime_status);
    httpd_resp_set_type(req, "application/json");
    return httpd_resp_send(req, resp, HTTPD_RESP_USE_STRLEN);
}

static void web_url_decode(char *s)
{
    char *src = s;
    char *dst = s;
    while (*src) {
        if (src[0] == '%' && src[1] && src[2]) {
            int hi = src[1];
            int lo = src[2];
            hi = (hi >= 'A') ? ((hi & ~0x20) - 'A' + 10) : (hi - '0');
            lo = (lo >= 'A') ? ((lo & ~0x20) - 'A' + 10) : (lo - '0');
            *dst++ = (char)((hi << 4) | lo);
            src += 3;
        } else if (*src == '+') {
            *dst++ = ' ';
            src++;
        } else {
            *dst++ = *src++;
        }
    }
    *dst = '\0';
}

static esp_err_t web_wifi_post(httpd_req_t *req)
{
    char body[256] = {0};
    char mode_s[8] = {0};
    char ssid[96] = {0};
    char pass[128] = {0};
    int ret = httpd_req_recv(req, body, sizeof(body) - 1);
    if (ret <= 0) {
        return httpd_resp_send_500(req);
    }
    body[ret] = '\0';

    if (httpd_query_key_value(body, "mode", mode_s, sizeof(mode_s)) == ESP_OK) {
        uint32_t mode = (uint32_t)strtoul(mode_s, NULL, 10);
        if (mode <= 2) {
            s_wifi_cfg.mode = (uint8_t)mode;
        }
    }
    if (httpd_query_key_value(body, "ssid", ssid, sizeof(ssid)) == ESP_OK) {
        web_url_decode(ssid);
        strncpy(s_wifi_cfg.sta_ssid, ssid, sizeof(s_wifi_cfg.sta_ssid) - 1);
        s_wifi_cfg.sta_ssid[sizeof(s_wifi_cfg.sta_ssid) - 1] = '\0';
    }
    if (httpd_query_key_value(body, "pass", pass, sizeof(pass)) == ESP_OK) {
        web_url_decode(pass);
        strncpy(s_wifi_cfg.sta_pass, pass, sizeof(s_wifi_cfg.sta_pass) - 1);
        s_wifi_cfg.sta_pass[sizeof(s_wifi_cfg.sta_pass) - 1] = '\0';
    }

    if (toolbox_cfg_save_wifi(&s_wifi_cfg) == ESP_OK) {
        s_wifi_dirty = false;
        s_wifi_cfg_status = "Saved";
    } else {
        s_wifi_cfg_status = "Save failed";
    }
    ui_update_info_labels();
    return httpd_resp_sendstr(req, "ok");
}

static esp_err_t web_wifi_apply_post(httpd_req_t *req)
{
    esp_err_t err = wifi_apply_mode();
    s_wifi_cfg_status = (err == ESP_OK) ? "Applied" : "Apply failed";
    ui_update_info_labels();
    return httpd_resp_sendstr(req, (err == ESP_OK) ? "ok" : "fail");
}

static esp_err_t web_server_start(void)
{
    if (s_web_server != NULL) {
        return ESP_OK;
    }

    httpd_config_t cfg = HTTPD_DEFAULT_CONFIG();
    cfg.stack_size = 6144;
    cfg.max_uri_handlers = 12;

    if (httpd_start(&s_web_server, &cfg) != ESP_OK) {
        return ESP_FAIL;
    }

    httpd_uri_t uri_index = {.uri = "/", .method = HTTP_GET, .handler = web_index_get};
    httpd_uri_t uri_uart = {.uri = "/api/uart", .method = HTTP_GET, .handler = web_uart_get};
    httpd_uri_t uri_wifi_get = {.uri = "/api/wifi", .method = HTTP_GET, .handler = web_wifi_get};
    httpd_uri_t uri_wifi_post = {.uri = "/api/wifi", .method = HTTP_POST, .handler = web_wifi_post};
    httpd_uri_t uri_wifi_apply = {.uri = "/api/wifi/apply", .method = HTTP_POST, .handler = web_wifi_apply_post};
    httpd_register_uri_handler(s_web_server, &uri_index);
    httpd_register_uri_handler(s_web_server, &uri_uart);
    httpd_register_uri_handler(s_web_server, &uri_wifi_get);
    httpd_register_uri_handler(s_web_server, &uri_wifi_post);
    httpd_register_uri_handler(s_web_server, &uri_wifi_apply);
    ESP_LOGI(TAG, "Web UI started");
    return ESP_OK;
}

static bool sdcard_is_present(void)
{
    /* CYD socket routes CD to GPIO34 (active low on card insert). */
    int low_cnt = 0;
    for (int i = 0; i < 5; ++i) {
        if (gpio_get_level(SD_PIN_CD) == 0) {
            low_cnt++;
        }
        ets_delay_us(50);
    }
    return low_cnt >= 3;
}

static esp_err_t sdcard_mount(void)
{
    esp_err_t err;
    sdmmc_host_t host = SDSPI_HOST_DEFAULT();
    spi_bus_config_t bus_cfg = {
        .mosi_io_num = SD_PIN_MOSI,
        .miso_io_num = SD_PIN_MISO,
        .sclk_io_num = SD_PIN_CLK,
        .quadwp_io_num = -1,
        .quadhd_io_num = -1,
        .max_transfer_sz = 4096,
    };
    sdspi_device_config_t slot_cfg = SDSPI_DEVICE_CONFIG_DEFAULT();
    esp_vfs_fat_sdmmc_mount_config_t mount_cfg = {
        .format_if_mount_failed = false,
        .max_files = 5,
        .allocation_unit_size = 16 * 1024,
    };

    if (s_sd_mounted) {
        ESP_LOGI(TAG, "SD already mounted");
        return ESP_OK;
    }
    if (ui_now_ms() < s_sd_retry_after_ms) {
        ESP_LOGW(TAG, "SD mount: retry cooldown");
        return ESP_ERR_TIMEOUT;
    }
    if (!sdcard_is_present()) {
        ESP_LOGW(TAG, "SD card detect: not present");
        s_sd_retry_after_ms = ui_now_ms() + 1000U;
        return ESP_ERR_TIMEOUT;
    }

    host.slot = SD_HOST;
    host.max_freq_khz = SDMMC_FREQ_PROBING;
    host.command_timeout_ms = 120;
    ESP_LOGI(TAG, "SD mount: spi_bus_initialize host=%d", SD_HOST);
    err = spi_bus_initialize(SD_HOST, &bus_cfg, SPI_DMA_CH_AUTO);
    if (err != ESP_OK && err != ESP_ERR_INVALID_STATE) {
        ESP_LOGW(TAG, "SD spi_bus_initialize failed: %s", esp_err_to_name(err));
        return err;
    }

    slot_cfg.gpio_cs = SD_PIN_CS;
    slot_cfg.host_id = SD_HOST;

    ESP_LOGI(TAG, "SD mount: esp_vfs_fat_sdspi_mount at %s", SD_MOUNT_POINT);
    err = esp_vfs_fat_sdspi_mount(SD_MOUNT_POINT, &host, &slot_cfg, &mount_cfg, &s_sd_card);
    if (err != ESP_OK) {
        ESP_LOGW(TAG, "SD mount failed: %s", esp_err_to_name(err));
        spi_bus_free(SD_HOST);
        s_sd_retry_after_ms = ui_now_ms() + 1000U;
        return err;
    }

    s_sd_mounted = true;
    s_sd_retry_after_ms = 0;
    ESP_LOGI(TAG, "SD mounted successfully");
    return ESP_OK;
}

static void sdcard_unmount(void)
{
    if (!s_sd_mounted) {
        return;
    }
    if (s_uart_log_fp != NULL) {
        fclose(s_uart_log_fp);
        s_uart_log_fp = NULL;
    }
    s_uart_log_enabled = false;
    esp_vfs_fat_sdcard_unmount(SD_MOUNT_POINT, s_sd_card);
    s_sd_card = NULL;
    spi_bus_free(SD_HOST);
    s_sd_mounted = false;
}

static esp_err_t uart_log_start(void)
{
    char path[64];
    struct stat st;

    if (s_uart_log_enabled && s_uart_log_fp != NULL) {
        return ESP_OK;
    }

    esp_err_t mount_err = sdcard_mount();
    if (mount_err != ESP_OK) {
        ESP_LOGW(TAG, "UART log start: SD mount failed");
        return mount_err;
    }

    ESP_LOGI(TAG, "UART log start: searching log file");
    for (int i = 0; i < 1000; ++i) {
        snprintf(path, sizeof(path), SD_MOUNT_POINT "/uart_%03d.log", i);
        if (stat(path, &st) != 0) {
            s_uart_log_fp = fopen(path, "w");
            if (s_uart_log_fp != NULL) {
                ESP_LOGI(TAG, "UART log file created: %s", path);
            }
            break;
        }
    }
    if (s_uart_log_fp == NULL) {
        ESP_LOGW(TAG, "UART log start: fopen failed");
        return ESP_FAIL;
    }
    fprintf(s_uart_log_fp, "# UART log start baud=%d rx=%d tx=%d\n", s_cfg.baud, uart_rx_pin(), uart_tx_pin());
    fflush(s_uart_log_fp);
    s_uart_log_flush_counter = 0;
    s_uart_log_enabled = true;
    return ESP_OK;
}

static void uart_log_stop(void)
{
    if (s_uart_log_fp != NULL) {
        fprintf(s_uart_log_fp, "\n# UART log stop\n");
        fflush(s_uart_log_fp);
        fclose(s_uart_log_fp);
        s_uart_log_fp = NULL;
    }
    s_uart_log_enabled = false;
}

static void uart_log_worker_task(void *arg)
{
    uart_log_cmd_t cmd;
    (void)arg;
    ESP_LOGI(TAG, "UART log worker started");

    while (1) {
        uart_log_result_t result = UART_LOG_RES_NONE;
        if (xQueueReceive(s_uart_log_cmd_queue, &cmd, portMAX_DELAY) != pdTRUE) {
            continue;
        }
        ESP_LOGI(TAG, "UART log worker cmd=%d", (int)cmd);

        if (xSemaphoreTake(s_uart_log_mutex, pdMS_TO_TICKS(500)) != pdTRUE) {
            result = (cmd == UART_LOG_CMD_START) ? UART_LOG_RES_START_FAILED : UART_LOG_RES_STOP_FAILED;
        } else {
            if (cmd == UART_LOG_CMD_STOP) {
                uart_log_stop();
                result = UART_LOG_RES_STOPPED;
            } else if (cmd == UART_LOG_CMD_START) {
                esp_err_t err = uart_log_start();
                if (err == ESP_OK) {
                    result = UART_LOG_RES_STARTED;
                } else if (err == ESP_ERR_TIMEOUT) {
                    result = UART_LOG_RES_START_TIMEOUT;
                } else {
                    result = UART_LOG_RES_START_FAILED;
                }
            }
            xSemaphoreGive(s_uart_log_mutex);
        }

        if (s_uart_log_result_queue != NULL) {
            xQueueOverwrite(s_uart_log_result_queue, &result);
        }
    }
}

static void uart_log_poll_result(void)
{
    uart_log_result_t result;
    if (s_uart_log_result_queue == NULL) {
        return;
    }
    if (xQueueReceive(s_uart_log_result_queue, &result, 0) != pdTRUE) {
        if (s_uart_log_busy && (ui_now_ms() - s_uart_log_op_started_ms) > 1500U) {
            s_uart_log_busy = false;
            s_cfg_status = "SD log op timeout";
            ESP_LOGW(TAG, "UART log op timeout");
            ui_update_info_labels();
        }
        return;
    }

    s_uart_log_busy = false;
    if (result == UART_LOG_RES_STARTED) {
        s_cfg_status = "SD log started";
        ESP_LOGI(TAG, "UART log result: started");
    } else if (result == UART_LOG_RES_STOPPED) {
        s_cfg_status = "SD log stopped";
        ESP_LOGI(TAG, "UART log result: stopped");
    } else if (result == UART_LOG_RES_START_TIMEOUT) {
        s_cfg_status = "SD card not found";
        s_sd_retry_after_ms = ui_now_ms() + 10000U;
        ESP_LOGW(TAG, "UART log result: no SD card (timeout)");
    } else if (result == UART_LOG_RES_START_FAILED) {
        s_cfg_status = "SD log start failed";
        ESP_LOGW(TAG, "UART log result: start failed");
    } else if (result == UART_LOG_RES_STOP_FAILED) {
        s_cfg_status = "SD log stop failed";
        ESP_LOGW(TAG, "UART log result: stop failed");
    }
    ui_update_info_labels();
}

static int uart_tx_pin(void)
{
#if UART_RX_ONLY
    return UART_PIN_NO_CHANGE;
#else
    return toolbox_cfg_map_tx_pin(&s_cfg, UART_PIN_RX, UART_PIN_TX);
#endif
}

static int uart_rx_pin(void)
{
#if UART_RX_ONLY
    return UART_PIN_RX;
#else
    return toolbox_cfg_map_rx_pin(&s_cfg, UART_PIN_RX, UART_PIN_TX);
#endif
}

static uint8_t lcd_calc_madctl(void)
{
    static const uint8_t rot_table[8] = {
        0x00, 0x20, 0xC0, 0xE0,
        0x00, 0x60, 0xA0, 0xC0,
    };
    uint8_t madctl = rot_table[s_disp_cfg.rotation_idx & 0x7];
    if (LCD_COLOR_BGR) {
        madctl |= 0x08;
    }
    return madctl;
}

static void lcd_spi_pre_transfer_callback(spi_transaction_t *t)
{
    int dc = (int)(intptr_t)t->user;
    gpio_set_level(LCD_PIN_DC, dc);
}

static esp_err_t lcd_send_cmd(uint8_t cmd)
{
    spi_transaction_t t = {0};
    t.length = 8;
    t.tx_buffer = &cmd;
    t.user = (void *)(intptr_t)0;
    return spi_device_transmit(s_lcd_spi, &t);
}

static esp_err_t lcd_send_data(const void *data, size_t len_bytes)
{
    if (len_bytes == 0) {
        return ESP_OK;
    }

    spi_transaction_t t = {0};
    t.length = (int)(len_bytes * 8);
    t.tx_buffer = data;
    t.user = (void *)(intptr_t)1;
    return spi_device_transmit(s_lcd_spi, &t);
}

static esp_err_t lcd_set_window(int x0, int y0, int x1, int y1)
{
    uint8_t data[4];
    esp_err_t err;

    err = lcd_send_cmd(0x2A);
    if (err != ESP_OK) {
        return err;
    }
    data[0] = (uint8_t)(x0 >> 8);
    data[1] = (uint8_t)(x0 & 0xFF);
    data[2] = (uint8_t)(x1 >> 8);
    data[3] = (uint8_t)(x1 & 0xFF);
    err = lcd_send_data(data, sizeof(data));
    if (err != ESP_OK) {
        return err;
    }

    err = lcd_send_cmd(0x2B);
    if (err != ESP_OK) {
        return err;
    }
    data[0] = (uint8_t)(y0 >> 8);
    data[1] = (uint8_t)(y0 & 0xFF);
    data[2] = (uint8_t)(y1 >> 8);
    data[3] = (uint8_t)(y1 & 0xFF);
    err = lcd_send_data(data, sizeof(data));
    if (err != ESP_OK) {
        return err;
    }

    return lcd_send_cmd(0x2C);
}

static void lcd_fill_color(uint16_t color)
{
    uint16_t color_be = be16(color);

    for (int i = 0; i < s_lcd_w; ++i) {
        s_spi_line_buf[i] = color_be;
    }

    ESP_ERROR_CHECK(lcd_set_window(0, 0, s_lcd_w - 1, s_lcd_h - 1));
    for (int y = 0; y < s_lcd_h; ++y) {
        ESP_ERROR_CHECK(lcd_send_data(s_spi_line_buf, (size_t)s_lcd_w * sizeof(uint16_t)));
    }
}

static void lcd_init(void)
{
    uint8_t madctl;

    gpio_config_t io_cfg = {
        .pin_bit_mask = (1ULL << LCD_PIN_DC) | (1ULL << LCD_PIN_RST) | (1ULL << LCD_PIN_BCKL),
        .mode = GPIO_MODE_OUTPUT,
        .pull_up_en = GPIO_PULLUP_DISABLE,
        .pull_down_en = GPIO_PULLDOWN_DISABLE,
        .intr_type = GPIO_INTR_DISABLE,
    };
    ESP_ERROR_CHECK(gpio_config(&io_cfg));

    spi_bus_config_t buscfg = {
        .mosi_io_num = LCD_PIN_MOSI,
        .miso_io_num = -1,
        .sclk_io_num = LCD_PIN_CLK,
        .quadwp_io_num = -1,
        .quadhd_io_num = -1,
        .max_transfer_sz = LCD_SIZE_LONG * 2 + 8,
    };
    ESP_ERROR_CHECK(spi_bus_initialize(LCD_HOST, &buscfg, SPI_DMA_CH_AUTO));

    spi_device_interface_config_t devcfg = {
        .clock_speed_hz = 40 * 1000 * 1000,
        .mode = 0,
        .spics_io_num = LCD_PIN_CS,
        .queue_size = 7,
        .pre_cb = lcd_spi_pre_transfer_callback,
    };
    ESP_ERROR_CHECK(spi_bus_add_device(LCD_HOST, &devcfg, &s_lcd_spi));

    gpio_set_level(LCD_PIN_RST, 0);
    vTaskDelay(pdMS_TO_TICKS(20));
    gpio_set_level(LCD_PIN_RST, 1);
    vTaskDelay(pdMS_TO_TICKS(120));

    ESP_ERROR_CHECK(lcd_send_cmd(0x01));
    vTaskDelay(pdMS_TO_TICKS(120));

    {
        uint8_t data;

        madctl = lcd_calc_madctl();
        data = madctl;
        ESP_ERROR_CHECK(lcd_send_cmd(0x36));
        ESP_ERROR_CHECK(lcd_send_data(&data, 1));

        data = 0x55;
        ESP_ERROR_CHECK(lcd_send_cmd(0x3A));
        ESP_ERROR_CHECK(lcd_send_data(&data, 1));

        data = 0x00;
        ESP_ERROR_CHECK(lcd_send_cmd(0xB7));
        ESP_ERROR_CHECK(lcd_send_data(&data, 1));

        s_lcd_w = (madctl & 0x20) ? LCD_SIZE_LONG : LCD_SIZE_SHORT;
        s_lcd_h = (madctl & 0x20) ? LCD_SIZE_SHORT : LCD_SIZE_LONG;
    }

    ESP_ERROR_CHECK(lcd_send_cmd(0x11));
    vTaskDelay(pdMS_TO_TICKS(120));
    ESP_ERROR_CHECK(lcd_send_cmd(0x29));
    vTaskDelay(pdMS_TO_TICKS(20));

    gpio_set_level(LCD_PIN_BCKL, 1);
    lcd_fill_color(0x0000);
}

static uint16_t touch_read_channel(uint8_t cmd)
{
    uint8_t b1 = 0;
    uint8_t b2 = 0;

    gpio_set_level(TOUCH_PIN_CS, 0);
    ets_delay_us(1);

    for (int i = 0; i < 8; ++i) {
        gpio_set_level(TOUCH_PIN_MOSI, (cmd & 0x80) ? 1 : 0);
        cmd <<= 1;
        gpio_set_level(TOUCH_PIN_CLK, 1);
        ets_delay_us(1);
        gpio_set_level(TOUCH_PIN_CLK, 0);
        ets_delay_us(1);
    }

    for (int i = 0; i < 8; ++i) {
        gpio_set_level(TOUCH_PIN_CLK, 1);
        b1 = (uint8_t)((b1 << 1) | (gpio_get_level(TOUCH_PIN_MISO) ? 1 : 0));
        ets_delay_us(1);
        gpio_set_level(TOUCH_PIN_CLK, 0);
        ets_delay_us(1);
    }

    for (int i = 0; i < 8; ++i) {
        gpio_set_level(TOUCH_PIN_CLK, 1);
        b2 = (uint8_t)((b2 << 1) | (gpio_get_level(TOUCH_PIN_MISO) ? 1 : 0));
        ets_delay_us(1);
        gpio_set_level(TOUCH_PIN_CLK, 0);
        ets_delay_us(1);
    }

    gpio_set_level(TOUCH_PIN_CS, 1);
    return (uint16_t)(((b1 << 8) | b2) >> 3) & 0x0FFF;
}

static bool touch_read_raw(int *raw_x, int *raw_y)
{
#if TOUCH_ENABLED
    int sx = 0;
    int sy = 0;
    const int samples = 5;

    if (!s_touch_ok) {
        return false;
    }

    if (gpio_get_level(TOUCH_PIN_IRQ) != 0) {
        return false;
    }

    for (int i = 0; i < samples; ++i) {
        sx += touch_read_channel(0xD0);
        sy += touch_read_channel(0x90);
    }

    *raw_x = sx / samples;
    *raw_y = sy / samples;
    return true;
#else
    (void)raw_x;
    (void)raw_y;
    return false;
#endif
}

static bool touch_map_to_screen(int raw_x, int raw_y, int *x, int *y)
{
    int tx = raw_x;
    int ty = raw_y;
    int base_x;
    int base_y;
    int out_x;
    int out_y;
    const int base_w = LCD_SIZE_LONG;   /* rotation 6 width */
    const int base_h = LCD_SIZE_SHORT;  /* rotation 6 height */

    if (TOUCH_SWAP_XY) {
        int tmp = tx;
        tx = ty;
        ty = tmp;
    }

    tx = clampi(tx, TOUCH_RAW_X_MIN, TOUCH_RAW_X_MAX);
    ty = clampi(ty, TOUCH_RAW_Y_MIN, TOUCH_RAW_Y_MAX);

    base_x = (tx - TOUCH_RAW_X_MIN) * (base_w - 1) / (TOUCH_RAW_X_MAX - TOUCH_RAW_X_MIN);
    base_y = (ty - TOUCH_RAW_Y_MIN) * (base_h - 1) / (TOUCH_RAW_Y_MAX - TOUCH_RAW_Y_MIN);

    if (TOUCH_INVERT_X) {
        base_x = (base_w - 1) - base_x;
    }
    if (TOUCH_INVERT_Y) {
        base_y = (base_h - 1) - base_y;
    }

    /* Touch calibration is defined for rotation 6 (landscape 320x240). */
    switch (s_active_rotation_idx) {
        case 5: /* 180 deg from rotation 6 */
            out_x = (base_w - 1) - base_x;
            out_y = (base_h - 1) - base_y;
            break;
        case 0: /* portrait */
            out_x = base_y;
            out_y = (base_w - 1) - base_x;
            break;
        case 2: /* portrait inverted */
            out_x = (base_h - 1) - base_y;
            out_y = base_x;
            break;
        case 6:
        default:
            out_x = base_x;
            out_y = base_y;
            break;
    }

    *x = clampi(out_x, 0, s_lcd_w - 1);
    *y = clampi(out_y, 0, s_lcd_h - 1);
    return true;
}

static bool touch_get_point(int *x, int *y, bool *pressed)
{
    int raw_x;
    int raw_y;

    if (!touch_read_raw(&raw_x, &raw_y)) {
        *pressed = false;
        return false;
    }

    *pressed = true;
    return touch_map_to_screen(raw_x, raw_y, x, y);
}

static void touch_init(void)
{
#if TOUCH_ENABLED
    gpio_config_t in_cfg = {
        .pin_bit_mask = (1ULL << TOUCH_PIN_IRQ) | (1ULL << TOUCH_PIN_MISO),
        .mode = GPIO_MODE_INPUT,
        .pull_up_en = GPIO_PULLUP_DISABLE,
        .pull_down_en = GPIO_PULLDOWN_DISABLE,
        .intr_type = GPIO_INTR_DISABLE,
    };
    gpio_config_t out_cfg = {
        .pin_bit_mask = (1ULL << TOUCH_PIN_MOSI) | (1ULL << TOUCH_PIN_CLK) | (1ULL << TOUCH_PIN_CS),
        .mode = GPIO_MODE_OUTPUT,
        .pull_up_en = GPIO_PULLUP_DISABLE,
        .pull_down_en = GPIO_PULLDOWN_DISABLE,
        .intr_type = GPIO_INTR_DISABLE,
    };
    if (gpio_config(&in_cfg) != ESP_OK || gpio_config(&out_cfg) != ESP_OK) {
        s_touch_ok = false;
    } else {
        gpio_set_level(TOUCH_PIN_CS, 1);
        gpio_set_level(TOUCH_PIN_CLK, 0);
        gpio_set_level(TOUCH_PIN_MOSI, 0);
        s_touch_ok = true;
    }
#else
    s_touch_ok = false;
#endif
}

#if LVGL_VERSION_MAJOR >= 9
static void lvgl_flush_cb(lv_display_t *display, const lv_area_t *area, uint8_t *px_map)
#else
static void lvgl_flush_cb(lv_disp_drv_t *display, const lv_area_t *area, lv_color_t *px_map)
#endif
{
    int w = area->x2 - area->x1 + 1;
    int h = area->y2 - area->y1 + 1;
    const uint16_t *src = (const uint16_t *)px_map;

    ESP_ERROR_CHECK(lcd_set_window(area->x1, area->y1, area->x2, area->y2));

    for (int y = 0; y < h; ++y) {
        for (int x = 0; x < w; ++x) {
            s_spi_line_buf[x] = be16(src[y * w + x]);
        }
        ESP_ERROR_CHECK(lcd_send_data(s_spi_line_buf, (size_t)w * sizeof(uint16_t)));
    }

#if LVGL_VERSION_MAJOR >= 9
    lv_display_flush_ready(display);
#else
    lv_disp_flush_ready(display);
#endif
}

#if LVGL_VERSION_MAJOR >= 9
static void lvgl_touch_read_cb(lv_indev_t *indev, lv_indev_data_t *data)
#else
static void lvgl_touch_read_cb(lv_indev_drv_t *indev, lv_indev_data_t *data)
#endif
{
    static lv_point_t last = {0, 0};
    int x = 0;
    int y = 0;
    bool pressed = false;
    bool got_point = false;

    (void)indev;

    got_point = touch_get_point(&x, &y, &pressed);

    if (s_touch_wait_release) {
        if (!pressed) {
            s_touch_wait_release = false;
        }
        data->point = last;
        data->state = LV_INDEV_STATE_RELEASED;
        return;
    }

    if (ui_now_ms() < s_touch_ignore_until_ms) {
        data->point = last;
        data->state = LV_INDEV_STATE_RELEASED;
        return;
    }

    if (got_point && pressed) {
        last.x = x;
        last.y = y;
        data->point = last;
        data->state = LV_INDEV_STATE_PRESSED;
    } else {
        data->point = last;
        data->state = LV_INDEV_STATE_RELEASED;
    }
}

static void lvgl_port_init(void)
{
    lv_init();

#if LVGL_VERSION_MAJOR >= 9
    lv_display_t *disp = lv_display_create((uint32_t)s_lcd_w, (uint32_t)s_lcd_h);
    lv_display_set_flush_cb(disp, lvgl_flush_cb);
    lv_display_set_buffers(disp, s_lvgl_draw_buf, NULL, sizeof(s_lvgl_draw_buf), LV_DISPLAY_RENDER_MODE_PARTIAL);

    lv_indev_t *indev = lv_indev_create();
    lv_indev_set_type(indev, LV_INDEV_TYPE_POINTER);
    lv_indev_set_read_cb(indev, lvgl_touch_read_cb);
#else
    static lv_disp_draw_buf_t draw_buf;
    static lv_disp_drv_t disp_drv;
    static lv_indev_drv_t indev_drv;

    lv_disp_draw_buf_init(&draw_buf, s_lvgl_draw_buf, NULL, LCD_SIZE_LONG * LVGL_DRAW_BUF_LINES);

    lv_disp_drv_init(&disp_drv);
    disp_drv.hor_res = s_lcd_w;
    disp_drv.ver_res = s_lcd_h;
    disp_drv.flush_cb = lvgl_flush_cb;
    disp_drv.draw_buf = &draw_buf;
    lv_disp_drv_register(&disp_drv);

    lv_indev_drv_init(&indev_drv);
    indev_drv.type = LV_INDEV_TYPE_POINTER;
    indev_drv.read_cb = lvgl_touch_read_cb;
    lv_indev_drv_register(&indev_drv);
#endif
}

static lv_obj_t *ui_btn(lv_obj_t *parent, const char *txt, lv_event_cb_t cb, int x, int y, int w, int h)
{
    lv_obj_t *btn = lv_btn_create(parent);
    lv_obj_set_size(btn, w, h);
    lv_obj_set_pos(btn, x, y);
    if (cb != NULL) {
        lv_obj_add_event_cb(btn, cb, LV_EVENT_CLICKED, NULL);
    }

    lv_obj_t *lbl = lv_label_create(btn);
    lv_label_set_text(lbl, txt);
    lv_obj_center(lbl);
    return btn;
}

static void ui_prepare_screen(lv_obj_t *screen)
{
    lv_obj_set_style_pad_all(screen, 0, 0);
    lv_obj_set_style_bg_color(screen, ui_bg_color_by_idx(s_disp_cfg.bg_color_idx), 0);
    lv_obj_set_style_bg_opa(screen, LV_OPA_COVER, 0);
    lv_obj_set_style_border_width(screen, 0, 0);
    lv_obj_set_style_radius(screen, 0, 0);
    lv_obj_set_style_text_color(screen, ui_text_color_by_idx(s_disp_cfg.text_color_idx), 0);
}

static void ui_apply_display_theme(void)
{
    lv_obj_t *screens[] = {
        s_screen_main, s_screen_uart, s_screen_settings, s_screen_global_settings, s_screen_display_settings, s_screen_wifi_settings
    };
    lv_color_t bg = ui_bg_color_by_idx(s_disp_cfg.bg_color_idx);
    lv_color_t fg = ui_text_color_by_idx(s_disp_cfg.text_color_idx);
    const lv_font_t *ui_font = ui_font_by_idx(s_disp_cfg.ui_font_idx);
    const lv_font_t *uart_font = ui_font_by_idx(s_cfg.uart_font_idx);

    for (size_t i = 0; i < sizeof(screens) / sizeof(screens[0]); ++i) {
        if (screens[i] != NULL) {
            lv_obj_set_style_bg_color(screens[i], bg, 0);
            lv_obj_set_style_text_color(screens[i], fg, 0);
            lv_obj_set_style_text_font(screens[i], ui_font, 0);
        }
    }

    if (s_uart_textarea != NULL) {
        lv_obj_set_style_bg_color(s_uart_textarea, lv_color_hex(0x101010), 0);
        lv_obj_set_style_text_color(s_uart_textarea, fg, 0);
        lv_obj_set_style_border_color(s_uart_textarea, lv_palette_darken(LV_PALETTE_BLUE, 1), 0);
        lv_obj_set_style_text_font(s_uart_textarea, uart_font, 0);
    }
}

static void ui_update_info_labels(void)
{
    if (s_uart_info_label != NULL) {
#if UART_RX_ONLY
        lv_label_set_text_fmt(
            s_uart_info_label,
            "UART%d RX%d TX OFF BAUD %d",
            UART_PORT,
            uart_rx_pin(),
            s_cfg.baud
        );
#else
        lv_label_set_text_fmt(
            s_uart_info_label,
            "UART%d RX%d TX%d BAUD %d",
            UART_PORT,
            uart_rx_pin(),
            uart_tx_pin(),
            s_cfg.baud
        );
#endif
    }

    if (s_settings_uart_label != NULL) {
#if UART_RX_ONLY
        lv_label_set_text_fmt(s_settings_uart_label, "Pins: RX%d TX OFF", uart_rx_pin());
#else
        lv_label_set_text_fmt(s_settings_uart_label, "Pins: RX%d TX%d", uart_rx_pin(), uart_tx_pin());
#endif
    }

    if (s_settings_baud_label != NULL) {
        lv_label_set_text_fmt(s_settings_baud_label, "Baud: %d", s_cfg.baud);
    }

    if (s_settings_font_label != NULL) {
        lv_label_set_text_fmt(s_settings_font_label, "UART font: %s", ui_font_name(s_cfg.uart_font_idx));
    }

    if (s_settings_status_label != NULL) {
        lv_label_set_text_fmt(s_settings_status_label, "Status: %s", s_cfg_status);
        lv_obj_set_style_text_color(
            s_settings_status_label,
            s_cfg_dirty ? lv_palette_main(LV_PALETTE_YELLOW) : lv_palette_main(LV_PALETTE_GREEN),
            0
        );
    }

    if (s_settings_log_label != NULL) {
        lv_label_set_text_fmt(
            s_settings_log_label,
            "SD:%s LOG:%s",
            s_sd_mounted ? "ON" : "OFF",
            s_uart_log_enabled ? "ON" : "OFF"
        );
    }

    if (s_disp_rot_label != NULL) {
        lv_label_set_text_fmt(
            s_disp_rot_label,
            "Orientation: %d (apply after reboot)",
            s_disp_cfg.rotation_idx
        );
    }

    if (s_disp_bg_label != NULL) {
        lv_label_set_text_fmt(s_disp_bg_label, "Background: %s", ui_color_name_bg(s_disp_cfg.bg_color_idx));
    }

    if (s_disp_txt_label != NULL) {
        lv_label_set_text_fmt(s_disp_txt_label, "Text color: %s", ui_color_name_text(s_disp_cfg.text_color_idx));
    }

    if (s_disp_font_label != NULL) {
        lv_label_set_text_fmt(s_disp_font_label, "UI font: %s", ui_font_name(s_disp_cfg.ui_font_idx));
    }

    if (s_disp_status_label != NULL) {
        lv_label_set_text_fmt(s_disp_status_label, "Status: %s", s_disp_status);
        lv_obj_set_style_text_color(
            s_disp_status_label,
            s_disp_dirty ? lv_palette_main(LV_PALETTE_YELLOW) : lv_palette_main(LV_PALETTE_GREEN),
            0
        );
    }

    if (s_wifi_mode_label != NULL) {
        lv_label_set_text_fmt(s_wifi_mode_label, "Mode: %s", wifi_mode_name(s_wifi_cfg.mode));
    }
    if (s_wifi_sta_ssid_label != NULL) {
        lv_label_set_text_fmt(s_wifi_sta_ssid_label, "STA SSID: %s", s_wifi_cfg.sta_ssid[0] ? s_wifi_cfg.sta_ssid : "(empty)");
    }
    if (s_wifi_status_label != NULL) {
        lv_label_set_text_fmt(s_wifi_status_label, "Cfg:%s | Run:%s", s_wifi_cfg_status, s_wifi_runtime_status);
        lv_obj_set_style_text_color(
            s_wifi_status_label,
            s_wifi_dirty ? lv_palette_main(LV_PALETTE_YELLOW) : lv_palette_main(LV_PALETTE_GREEN),
            0
        );
    }
}

static void ui_show_main(void)
{
    TB_DBGI("UI -> Main");
    ui_touch_lockout();
    UI_SCREEN_LOAD(s_screen_main);
}

static void ui_show_uart(void)
{
    TB_DBGI("UI -> UART Monitor");
    ui_touch_lockout();
    UI_SCREEN_LOAD(s_screen_uart);
    if (s_uart_textarea != NULL) {
        lv_obj_scroll_to_y(s_uart_textarea, LV_COORD_MAX, LV_ANIM_OFF);
    }
}

static void ui_show_settings(void)
{
    TB_DBGI("UI -> UART Settings");
    ui_touch_lockout();
    ui_update_info_labels();
    UI_SCREEN_LOAD(s_screen_settings);
}

static void ui_show_global_settings(void)
{
    TB_DBGI("UI -> Global Settings");
    ui_touch_lockout();
    UI_SCREEN_LOAD(s_screen_global_settings);
}

static void ui_show_display_settings(void)
{
    TB_DBGI("UI -> Display Settings");
    ui_touch_lockout();
    ui_update_info_labels();
    ui_apply_display_theme();
    UI_SCREEN_LOAD(s_screen_display_settings);
}

static void ui_show_wifi_settings(void)
{
    TB_DBGI("UI -> WiFi Settings");
    ui_touch_lockout();
    ui_update_info_labels();
    UI_SCREEN_LOAD(s_screen_wifi_settings);
}

static void ui_evt_open_uart(lv_event_t *e)
{
    (void)e;
    ui_show_uart();
}

static void ui_evt_open_main(lv_event_t *e)
{
    (void)e;
    ui_show_main();
}

static void ui_evt_open_settings(lv_event_t *e)
{
    (void)e;
    ui_show_settings();
}

static void ui_evt_open_global_settings(lv_event_t *e)
{
    (void)e;
    ui_show_global_settings();
}

static void ui_evt_open_display_settings(lv_event_t *e)
{
    (void)e;
    ui_show_display_settings();
}

static void ui_evt_open_wifi_settings(lv_event_t *e)
{
    (void)e;
    ui_show_wifi_settings();
}

static void ui_evt_uart_scroll_up(lv_event_t *e)
{
    (void)e;
    if (s_uart_textarea != NULL) {
        lv_obj_scroll_by(s_uart_textarea, 0, -(s_lcd_h / 3), LV_ANIM_OFF);
    }
}

static void ui_evt_uart_scroll_down(lv_event_t *e)
{
    (void)e;
    if (s_uart_textarea != NULL) {
        lv_obj_scroll_by(s_uart_textarea, 0, (s_lcd_h / 3), LV_ANIM_OFF);
    }
}

static void ui_evt_baud_minus(lv_event_t *e)
{
    esp_err_t err;
    int prev_baud;
    (void)e;
    prev_baud = s_cfg.baud;
    s_cfg.baud = toolbox_cfg_step_baud(s_cfg.baud, -1);
    err = toolbox_uart_apply(UART_PORT, &s_cfg, UART_PIN_RX, UART_PIN_TX);
    if (err != ESP_OK) {
        s_cfg.baud = prev_baud;
        s_cfg_status = "UART apply failed";
        TB_DBGI("UART apply failed: %s", esp_err_to_name(err));
        ui_update_info_labels();
        return;
    }
    TB_DBGI("UART baud changed: %d", s_cfg.baud);
    s_cfg_dirty = true;
    s_cfg_status = "Unsaved changes";
    ui_update_info_labels();
}

static void ui_evt_baud_plus(lv_event_t *e)
{
    esp_err_t err;
    int prev_baud;
    (void)e;
    prev_baud = s_cfg.baud;
    s_cfg.baud = toolbox_cfg_step_baud(s_cfg.baud, 1);
    err = toolbox_uart_apply(UART_PORT, &s_cfg, UART_PIN_RX, UART_PIN_TX);
    if (err != ESP_OK) {
        s_cfg.baud = prev_baud;
        s_cfg_status = "UART apply failed";
        TB_DBGI("UART apply failed: %s", esp_err_to_name(err));
        ui_update_info_labels();
        return;
    }
    TB_DBGI("UART baud changed: %d", s_cfg.baud);
    s_cfg_dirty = true;
    s_cfg_status = "Unsaved changes";
    ui_update_info_labels();
}

static void ui_evt_uart_font_prev(lv_event_t *e)
{
    (void)e;
    s_cfg.uart_font_idx = (uint8_t)((s_cfg.uart_font_idx + FONT_SIZE_COUNT - 1) % FONT_SIZE_COUNT);
    s_cfg_dirty = true;
    s_cfg_status = "Unsaved changes";
    ui_apply_display_theme();
    ui_update_info_labels();
}

static void ui_evt_uart_font_next(lv_event_t *e)
{
    (void)e;
    s_cfg.uart_font_idx = (uint8_t)((s_cfg.uart_font_idx + 1) % FONT_SIZE_COUNT);
    s_cfg_dirty = true;
    s_cfg_status = "Unsaved changes";
    ui_apply_display_theme();
    ui_update_info_labels();
}

static void ui_evt_log_toggle(lv_event_t *e)
{
    uart_log_cmd_t cmd;
    (void)e;
    if (!s_sd_mounted && ui_now_ms() < s_sd_retry_after_ms) {
        s_cfg_status = "SD card not found";
        ui_update_info_labels();
        return;
    }
    if (s_uart_log_busy) {
        s_cfg_status = "SD log busy...";
        ui_update_info_labels();
        return;
    }
    if (s_uart_log_cmd_queue == NULL) {
        s_cfg_status = "Log worker init failed";
        ui_update_info_labels();
        return;
    }

    cmd = s_uart_log_enabled ? UART_LOG_CMD_STOP : UART_LOG_CMD_START;
    if (xQueueSend(s_uart_log_cmd_queue, &cmd, 0) != pdTRUE) {
        s_cfg_status = "SD log queue busy";
    } else {
        s_uart_log_busy = true;
        s_uart_log_op_started_ms = ui_now_ms();
        s_cfg_status = s_uart_log_enabled ? "Stopping SD log..." : "Starting SD log...";
    }
    ui_update_info_labels();
}

static void ui_evt_save(lv_event_t *e)
{
    esp_err_t err;
    (void)e;

    err = toolbox_cfg_save(&s_cfg);
    if (err == ESP_OK) {
        s_cfg_dirty = false;
        s_cfg_status = "Saved to NVS";
        TB_DBGI("UART settings saved");
    } else {
        s_cfg_status = "Save failed";
        TB_DBGI("UART settings save failed: %s", esp_err_to_name(err));
    }
    ui_update_info_labels();
}

static void ui_evt_disp_rot_toggle(lv_event_t *e)
{
    (void)e;
    switch (s_disp_cfg.rotation_idx) {
        case 6: s_disp_cfg.rotation_idx = 5; break;
        case 5: s_disp_cfg.rotation_idx = 0; break;
        case 0: s_disp_cfg.rotation_idx = 2; break;
        default: s_disp_cfg.rotation_idx = 6; break;
    }
    TB_DBGI("Display rotation set: %d (apply after reboot)", s_disp_cfg.rotation_idx);
    s_disp_dirty = true;
    s_disp_status = "Unsaved (reboot to apply)";
    ui_update_info_labels();
}

static void ui_evt_disp_bg_prev(lv_event_t *e)
{
    (void)e;
    s_disp_cfg.bg_color_idx = (uint8_t)((s_disp_cfg.bg_color_idx + DISP_BG_COLOR_COUNT - 1) % DISP_BG_COLOR_COUNT);
    TB_DBGI("Display bg color idx: %u", s_disp_cfg.bg_color_idx);
    s_disp_dirty = true;
    s_disp_status = "Unsaved";
    ui_apply_display_theme();
    ui_update_info_labels();
}

static void ui_evt_disp_bg_next(lv_event_t *e)
{
    (void)e;
    s_disp_cfg.bg_color_idx = (uint8_t)((s_disp_cfg.bg_color_idx + 1) % DISP_BG_COLOR_COUNT);
    TB_DBGI("Display bg color idx: %u", s_disp_cfg.bg_color_idx);
    s_disp_dirty = true;
    s_disp_status = "Unsaved";
    ui_apply_display_theme();
    ui_update_info_labels();
}

static void ui_evt_disp_txt_prev(lv_event_t *e)
{
    (void)e;
    s_disp_cfg.text_color_idx = (uint8_t)((s_disp_cfg.text_color_idx + DISP_TEXT_COLOR_COUNT - 1) % DISP_TEXT_COLOR_COUNT);
    TB_DBGI("Display text color idx: %u", s_disp_cfg.text_color_idx);
    s_disp_dirty = true;
    s_disp_status = "Unsaved";
    ui_apply_display_theme();
    ui_update_info_labels();
}

static void ui_evt_disp_txt_next(lv_event_t *e)
{
    (void)e;
    s_disp_cfg.text_color_idx = (uint8_t)((s_disp_cfg.text_color_idx + 1) % DISP_TEXT_COLOR_COUNT);
    TB_DBGI("Display text color idx: %u", s_disp_cfg.text_color_idx);
    s_disp_dirty = true;
    s_disp_status = "Unsaved";
    ui_apply_display_theme();
    ui_update_info_labels();
}

static void ui_evt_disp_font_prev(lv_event_t *e)
{
    (void)e;
    s_disp_cfg.ui_font_idx = (uint8_t)((s_disp_cfg.ui_font_idx + FONT_SIZE_COUNT - 1) % FONT_SIZE_COUNT);
    s_disp_dirty = true;
    s_disp_status = "Unsaved";
    ui_apply_display_theme();
    ui_update_info_labels();
}

static void ui_evt_disp_font_next(lv_event_t *e)
{
    (void)e;
    s_disp_cfg.ui_font_idx = (uint8_t)((s_disp_cfg.ui_font_idx + 1) % FONT_SIZE_COUNT);
    s_disp_dirty = true;
    s_disp_status = "Unsaved";
    ui_apply_display_theme();
    ui_update_info_labels();
}

static void ui_evt_disp_save(lv_event_t *e)
{
    esp_err_t err;
    (void)e;

    err = toolbox_cfg_save_display(&s_disp_cfg);
    if (err == ESP_OK) {
        s_disp_dirty = false;
        s_disp_status = "Saved to NVS";
        TB_DBGI("Display settings saved");
    } else {
        s_disp_status = "Save failed";
        TB_DBGI("Display settings save failed: %s", esp_err_to_name(err));
    }
    ui_update_info_labels();
}

static void ui_evt_wifi_mode_prev(lv_event_t *e)
{
    (void)e;
    s_wifi_cfg.mode = (uint8_t)((s_wifi_cfg.mode + 2) % 3);
    s_wifi_dirty = true;
    s_wifi_cfg_status = "Unsaved";
    ui_update_info_labels();
}

static void ui_evt_wifi_mode_next(lv_event_t *e)
{
    (void)e;
    s_wifi_cfg.mode = (uint8_t)((s_wifi_cfg.mode + 1) % 3);
    s_wifi_dirty = true;
    s_wifi_cfg_status = "Unsaved";
    ui_update_info_labels();
}

static void ui_evt_wifi_save(lv_event_t *e)
{
    esp_err_t err;
    (void)e;
    err = toolbox_cfg_save_wifi(&s_wifi_cfg);
    if (err == ESP_OK) {
        s_wifi_dirty = false;
        s_wifi_cfg_status = "Saved";
    } else {
        s_wifi_cfg_status = "Save failed";
    }
    ui_update_info_labels();
}

static void ui_evt_wifi_apply(lv_event_t *e)
{
    esp_err_t err;
    (void)e;
    err = wifi_apply_mode();
    if (err == ESP_OK) {
        s_wifi_cfg_status = "Applied";
    } else {
        s_wifi_cfg_status = "Apply failed";
    }
    ui_update_info_labels();
}

static void ui_create_top_bar(lv_obj_t *screen, const char *title, bool home, lv_event_cb_t back_cb, bool settings)
{
    lv_obj_t *bar = lv_obj_create(screen);
    lv_obj_set_size(bar, s_lcd_w, UI_TOP_BAR_H);
    lv_obj_set_pos(bar, 0, 0);
    lv_obj_set_style_radius(bar, 0, 0);
    lv_obj_set_style_bg_color(bar, lv_palette_darken(LV_PALETTE_BLUE, 3), 0);
    lv_obj_set_style_border_width(bar, 0, 0);
    lv_obj_set_style_pad_all(bar, 0, 0);

    lv_obj_t *title_lbl = lv_label_create(bar);
    lv_label_set_text(title_lbl, title);
    lv_obj_align(title_lbl, LV_ALIGN_CENTER, 0, 0);

    if (home) {
        ui_btn(bar, LV_SYMBOL_HOME, ui_evt_open_main, 2, 2, 28, UI_TOP_BAR_H - 4);
    }
    if (back_cb != NULL) {
        ui_btn(bar, LV_SYMBOL_LEFT, back_cb, 34, 2, 28, UI_TOP_BAR_H - 4);
    }
    if (settings) {
        ui_btn(bar, LV_SYMBOL_SETTINGS, ui_evt_open_settings, s_lcd_w - 30, 2, 28, UI_TOP_BAR_H - 4);
    }
}

static void ui_create_main_screen(void)
{
    const int tile = 92;
    const int gap = 14;
    int start_x;
    int y;
    lv_obj_t *btn;
    lv_obj_t *icon;
    lv_obj_t *lbl;

    s_screen_main = lv_obj_create(NULL);
    ui_prepare_screen(s_screen_main);
    ui_create_top_bar(s_screen_main, "ESP32 TOOLBOX", false, NULL, false);

    start_x = (s_lcd_w - (tile * 2 + gap)) / 2;
    y = UI_TOP_BAR_H + 16;

    btn = lv_btn_create(s_screen_main);
    lv_obj_set_size(btn, tile, tile);
    lv_obj_set_pos(btn, start_x, y);
    lv_obj_set_style_radius(btn, 16, 0);
    lv_obj_set_style_pad_all(btn, 0, 0);
    lv_obj_add_event_cb(btn, ui_evt_open_uart, LV_EVENT_CLICKED, NULL);
    icon = lv_label_create(btn);
    lv_label_set_text(icon, LV_SYMBOL_LIST);
    lv_obj_align(icon, LV_ALIGN_TOP_MID, 0, 10);
    lbl = lv_label_create(btn);
    lv_label_set_text(lbl, "UART");
    lv_obj_align(lbl, LV_ALIGN_BOTTOM_MID, 0, -10);

    btn = lv_btn_create(s_screen_main);
    lv_obj_set_size(btn, tile, tile);
    lv_obj_set_pos(btn, start_x + tile + gap, y);
    lv_obj_set_style_radius(btn, 16, 0);
    lv_obj_set_style_pad_all(btn, 0, 0);
    lv_obj_add_event_cb(btn, ui_evt_open_global_settings, LV_EVENT_CLICKED, NULL);
    icon = lv_label_create(btn);
    lv_label_set_text(icon, LV_SYMBOL_SETTINGS);
    lv_obj_align(icon, LV_ALIGN_TOP_MID, 0, 10);
    lbl = lv_label_create(btn);
    lv_label_set_text(lbl, "Settings");
    lv_obj_align(lbl, LV_ALIGN_BOTTOM_MID, 0, -10);

    lbl = lv_label_create(s_screen_main);
    lv_label_set_text(lbl, "Tap tile to open module");
    lv_obj_align(lbl, LV_ALIGN_TOP_MID, 0, y + tile + 12);
}

static void ui_create_uart_screen(void)
{
    s_screen_uart = lv_obj_create(NULL);
    ui_prepare_screen(s_screen_uart);
    ui_create_top_bar(s_screen_uart, "UART MONITOR", true, NULL, true);
    ui_btn(s_screen_uart, LV_SYMBOL_UP, ui_evt_uart_scroll_up, s_lcd_w - 94, 2, 28, UI_TOP_BAR_H - 4);
    ui_btn(s_screen_uart, LV_SYMBOL_DOWN, ui_evt_uart_scroll_down, s_lcd_w - 62, 2, 28, UI_TOP_BAR_H - 4);

    s_uart_info_label = lv_label_create(s_screen_uart);
    lv_obj_set_pos(s_uart_info_label, UI_PAD, UI_TOP_BAR_H + 2);

    s_uart_textarea = lv_textarea_create(s_screen_uart);
    lv_obj_set_pos(s_uart_textarea, UI_PAD, UI_TOP_BAR_H + 20);
    lv_obj_set_size(s_uart_textarea, s_lcd_w - UI_PAD * 2, s_lcd_h - UI_TOP_BAR_H - 24 - UI_PAD);
    lv_textarea_set_one_line(s_uart_textarea, false);
    lv_textarea_set_text_selection(s_uart_textarea, false);
    lv_obj_add_flag(s_uart_textarea, LV_OBJ_FLAG_SCROLLABLE);
    lv_obj_set_scrollbar_mode(s_uart_textarea, LV_SCROLLBAR_MODE_ACTIVE);
    lv_textarea_set_placeholder_text(s_uart_textarea, "Waiting UART data...");
    lv_textarea_set_text(s_uart_textarea, "UART monitor ready\n");
    s_uart_chars = 19;
}

static void ui_create_settings_screen(void)
{
    int y;

    s_screen_settings = lv_obj_create(NULL);
    ui_prepare_screen(s_screen_settings);
    ui_create_top_bar(s_screen_settings, "UART SETTINGS", true, ui_evt_open_uart, false);

    y = UI_TOP_BAR_H + 8;
    s_settings_uart_label = lv_label_create(s_screen_settings);
    lv_obj_set_pos(s_settings_uart_label, UI_PAD, y);

    y += 18;
    s_settings_baud_label = lv_label_create(s_screen_settings);
    lv_obj_set_pos(s_settings_baud_label, UI_PAD, y);

    ui_btn(s_screen_settings, "-", ui_evt_baud_minus, 160, y - 4, 34, 18);
    ui_btn(s_screen_settings, "+", ui_evt_baud_plus, 200, y - 4, 34, 18);

    y += 22;
    s_settings_font_label = lv_label_create(s_screen_settings);
    lv_obj_set_pos(s_settings_font_label, UI_PAD, y);
    ui_btn(s_screen_settings, "-", ui_evt_uart_font_prev, 200, y - 4, 34, 18);
    ui_btn(s_screen_settings, "+", ui_evt_uart_font_next, 240, y - 4, 34, 18);

    y += 26;
    lv_obj_t *swap_hint = lv_label_create(s_screen_settings);
    lv_label_set_text(swap_hint, "RX-only mode");
    lv_obj_set_pos(swap_hint, UI_PAD, y);

    y += 24;
    ui_btn(s_screen_settings, "SAVE", ui_evt_save, UI_PAD, y, 80, 22);

    s_settings_status_label = lv_label_create(s_screen_settings);
    lv_obj_set_pos(s_settings_status_label, 96, y + 6);

    y += 28;
    ui_btn(s_screen_settings, "LOG START/STOP", ui_evt_log_toggle, UI_PAD, y, 140, 22);
    s_settings_log_label = lv_label_create(s_screen_settings);
    lv_obj_set_pos(s_settings_log_label, 152, y + 6);

    y += 30;
    lv_obj_t *hint = lv_label_create(s_screen_settings);
    lv_label_set_text(hint, "BACK to monitor, HOME to menu");
    lv_obj_set_pos(hint, UI_PAD, y);
}

static void ui_create_global_settings_screen(void)
{
    lv_obj_t *btn;
    lv_obj_t *icon;
    lv_obj_t *lbl;
    const int tile = 92;
    const int gap = 14;
    int start_x;

    s_screen_global_settings = lv_obj_create(NULL);
    ui_prepare_screen(s_screen_global_settings);
    ui_create_top_bar(s_screen_global_settings, "GLOBAL SETTINGS", true, ui_evt_open_main, false);

    start_x = (s_lcd_w - (tile * 2 + gap)) / 2;
    btn = lv_btn_create(s_screen_global_settings);
    lv_obj_set_size(btn, tile, tile);
    lv_obj_set_pos(btn, start_x, UI_TOP_BAR_H + 18);
    lv_obj_set_style_radius(btn, 16, 0);
    lv_obj_set_style_pad_all(btn, 0, 0);
    lv_obj_add_event_cb(btn, ui_evt_open_display_settings, LV_EVENT_CLICKED, NULL);
    icon = lv_label_create(btn);
    lv_label_set_text(icon, LV_SYMBOL_SETTINGS);
    lv_obj_align(icon, LV_ALIGN_TOP_MID, 0, 10);
    lbl = lv_label_create(btn);
    lv_label_set_text(lbl, "Display");
    lv_obj_align(lbl, LV_ALIGN_BOTTOM_MID, 0, -10);

    btn = lv_btn_create(s_screen_global_settings);
    lv_obj_set_size(btn, tile, tile);
    lv_obj_set_pos(btn, start_x + tile + gap, UI_TOP_BAR_H + 18);
    lv_obj_set_style_radius(btn, 16, 0);
    lv_obj_set_style_pad_all(btn, 0, 0);
    lv_obj_add_event_cb(btn, ui_evt_open_wifi_settings, LV_EVENT_CLICKED, NULL);
    icon = lv_label_create(btn);
    lv_label_set_text(icon, LV_SYMBOL_WIFI);
    lv_obj_align(icon, LV_ALIGN_TOP_MID, 0, 10);
    lbl = lv_label_create(btn);
    lv_label_set_text(lbl, "WiFi");
    lv_obj_align(lbl, LV_ALIGN_BOTTOM_MID, 0, -10);

    lbl = lv_label_create(s_screen_global_settings);
    lv_label_set_text(lbl, "System settings: Display and WiFi");
    lv_obj_align(lbl, LV_ALIGN_TOP_MID, 0, UI_TOP_BAR_H + 118);
}

static void ui_create_display_settings_screen(void)
{
    int y;
    int x_toggle;
    int x_btn_l;
    int x_btn_r;

    s_screen_display_settings = lv_obj_create(NULL);
    ui_prepare_screen(s_screen_display_settings);
    ui_create_top_bar(s_screen_display_settings, "DISPLAY SETTINGS", true, ui_evt_open_global_settings, false);

    x_toggle = s_lcd_w - UI_PAD - 86;
    x_btn_r = s_lcd_w - UI_PAD - 40;
    x_btn_l = x_btn_r - 46;

    y = UI_TOP_BAR_H + 8;
    s_disp_rot_label = lv_label_create(s_screen_display_settings);
    lv_obj_set_pos(s_disp_rot_label, UI_PAD, y);
    ui_btn(s_screen_display_settings, "TOGGLE", ui_evt_disp_rot_toggle, x_toggle, y - 4, 86, 20);

    y += 24;
    s_disp_bg_label = lv_label_create(s_screen_display_settings);
    lv_obj_set_pos(s_disp_bg_label, UI_PAD, y);
    ui_btn(s_screen_display_settings, "-", ui_evt_disp_bg_prev, x_btn_l, y - 4, 40, 20);
    ui_btn(s_screen_display_settings, "+", ui_evt_disp_bg_next, x_btn_r, y - 4, 40, 20);

    y += 24;
    s_disp_txt_label = lv_label_create(s_screen_display_settings);
    lv_obj_set_pos(s_disp_txt_label, UI_PAD, y);
    ui_btn(s_screen_display_settings, "-", ui_evt_disp_txt_prev, x_btn_l, y - 4, 40, 20);
    ui_btn(s_screen_display_settings, "+", ui_evt_disp_txt_next, x_btn_r, y - 4, 40, 20);

    y += 24;
    s_disp_font_label = lv_label_create(s_screen_display_settings);
    lv_obj_set_pos(s_disp_font_label, UI_PAD, y);
    ui_btn(s_screen_display_settings, "-", ui_evt_disp_font_prev, x_btn_l, y - 4, 40, 20);
    ui_btn(s_screen_display_settings, "+", ui_evt_disp_font_next, x_btn_r, y - 4, 40, 20);

    y += 30;
    ui_btn(s_screen_display_settings, "SAVE", ui_evt_disp_save, UI_PAD, y, 80, 24);

    s_disp_status_label = lv_label_create(s_screen_display_settings);
    lv_obj_set_pos(s_disp_status_label, 96, y + 6);

    y += 30;
    lv_obj_t *hint = lv_label_create(s_screen_display_settings);
    lv_label_set_text(hint, "Orientation cycle: 6->5->0->2 (reboot)");
    lv_obj_set_pos(hint, UI_PAD, y);
}

static void ui_create_wifi_settings_screen(void)
{
    int y = UI_TOP_BAR_H + 10;
    s_screen_wifi_settings = lv_obj_create(NULL);
    ui_prepare_screen(s_screen_wifi_settings);
    ui_create_top_bar(s_screen_wifi_settings, "WIFI SETTINGS", true, ui_evt_open_global_settings, false);

    s_wifi_mode_label = lv_label_create(s_screen_wifi_settings);
    lv_obj_set_pos(s_wifi_mode_label, UI_PAD, y);
    ui_btn(s_screen_wifi_settings, "-", ui_evt_wifi_mode_prev, s_lcd_w - 88, y - 4, 36, 20);
    ui_btn(s_screen_wifi_settings, "+", ui_evt_wifi_mode_next, s_lcd_w - 46, y - 4, 36, 20);

    y += 24;
    s_wifi_sta_ssid_label = lv_label_create(s_screen_wifi_settings);
    lv_obj_set_pos(s_wifi_sta_ssid_label, UI_PAD, y);

    y += 26;
    ui_btn(s_screen_wifi_settings, "APPLY", ui_evt_wifi_apply, UI_PAD, y, 80, 22);
    ui_btn(s_screen_wifi_settings, "SAVE", ui_evt_wifi_save, UI_PAD + 90, y, 80, 22);

    y += 28;
    s_wifi_status_label = lv_label_create(s_screen_wifi_settings);
    lv_obj_set_pos(s_wifi_status_label, UI_PAD, y);

    y += 28;
    lv_obj_t *hint = lv_label_create(s_screen_wifi_settings);
    lv_label_set_text(hint, "AP uses ESP32-TOOLBOX / 12345678");
    lv_obj_set_pos(hint, UI_PAD, y);
}

static void ui_init(void)
{
    ui_create_main_screen();
    ui_create_uart_screen();
    ui_create_settings_screen();
    ui_create_global_settings_screen();
    ui_create_display_settings_screen();
    ui_create_wifi_settings_screen();
    ui_apply_display_theme();
    ui_update_info_labels();
    ui_show_main();
}

static void uart_rx_to_ui(char c, void *ctx)
{
    char s[2] = {0};
    char out_c;
    bool keep_bottom = true;
    (void)ctx;

    if (s_uart_textarea == NULL) {
        return;
    }

    if (c == '\r') {
        return;
    }
    if ((uint8_t)c < 32 && c != '\n' && c != '\t') {
        c = '.';
    }
    if (c == '\t') {
        c = ' ';
    }

    out_c = c;
    web_uart_push_char(out_c);
    keep_bottom = lv_obj_get_scroll_bottom(s_uart_textarea) < 24;

    s[0] = c;
    lv_textarea_add_text(s_uart_textarea, s);

    if (!s_uart_log_busy && s_uart_log_mutex != NULL && xSemaphoreTake(s_uart_log_mutex, 0) == pdTRUE) {
        if (s_uart_log_enabled && s_uart_log_fp != NULL) {
            fputc((int)out_c, s_uart_log_fp);
            s_uart_log_flush_counter++;
            if (out_c == '\n' || s_uart_log_flush_counter >= 128) {
                fflush(s_uart_log_fp);
                s_uart_log_flush_counter = 0;
            }
        }
        xSemaphoreGive(s_uart_log_mutex);
    }

    s_uart_chars++;
    if (s_uart_chars > UART_TEXT_MAX_CHARS) {
        static const char *trim_msg = "[trim]\n";
        lv_textarea_set_text(s_uart_textarea, trim_msg);
        s_uart_chars = (uint32_t)strlen(trim_msg);
        keep_bottom = true;
    }

    if (keep_bottom) {
        lv_textarea_set_cursor_pos(s_uart_textarea, LV_TEXTAREA_CURSOR_LAST);
        lv_obj_scroll_to_y(s_uart_textarea, LV_COORD_MAX, LV_ANIM_OFF);
    }
}

void app_main(void)
{
    esp_err_t uart_init_err;

    ESP_ERROR_CHECK(toolbox_cfg_init_storage());
    toolbox_cfg_load(&s_cfg, UART_DEFAULT_BAUD);
    /* Keep UART monitor wiring deterministic in RX-only mode. */
    s_cfg.swap_rx_tx = false;
    toolbox_cfg_load_display(&s_disp_cfg, DEFAULT_ROTATION_IDX, 0, 0, DISP_DEFAULT_FONT_IDX);
    toolbox_cfg_load_wifi(&s_wifi_cfg);
    s_cfg.uart_font_idx %= FONT_SIZE_COUNT;
    s_disp_cfg.ui_font_idx %= FONT_SIZE_COUNT;
    s_wifi_cfg.mode %= 3;
    s_active_rotation_idx = s_disp_cfg.rotation_idx;
    s_cfg_dirty = false;
    s_cfg_status = "Loaded from NVS";
    s_disp_dirty = false;
    s_disp_status = "Loaded from NVS";
    s_wifi_dirty = false;
    s_wifi_cfg_status = "Loaded from NVS";
    TB_DBGI("Loaded config: baud=%d swap=%d rot=%d bg=%u txt=%u uf=%u df=%u",
            s_cfg.baud,
            s_cfg.swap_rx_tx ? 1 : 0,
            s_disp_cfg.rotation_idx,
            s_disp_cfg.bg_color_idx,
            s_disp_cfg.text_color_idx,
            s_cfg.uart_font_idx,
            s_disp_cfg.ui_font_idx);

    lcd_init();
    touch_init();
    {
        gpio_config_t sd_cd_cfg = {
            .pin_bit_mask = (1ULL << SD_PIN_CD),
            .mode = GPIO_MODE_INPUT,
            .pull_up_en = GPIO_PULLUP_DISABLE,   /* GPIO34 has no internal pull-up */
            .pull_down_en = GPIO_PULLDOWN_DISABLE,
            .intr_type = GPIO_INTR_DISABLE,
        };
        ESP_ERROR_CHECK(gpio_config(&sd_cd_cfg));
    }
    lvgl_port_init();

    uart_init_err = toolbox_uart_init(UART_PORT, &s_cfg, UART_PIN_RX, UART_PIN_TX);

    ui_init();
    ui_touch_lockout();

    s_uart_log_mutex = xSemaphoreCreateMutex();
    s_uart_log_cmd_queue = xQueueCreate(2, sizeof(uart_log_cmd_t));
    s_uart_log_result_queue = xQueueCreate(1, sizeof(uart_log_result_t));
    if (s_uart_log_mutex == NULL || s_uart_log_cmd_queue == NULL || s_uart_log_result_queue == NULL ||
        xTaskCreatePinnedToCore(uart_log_worker_task, "uart_log_worker", 8192, NULL, 2, NULL, 1) != pdPASS) {
        s_cfg_status = "Log worker init failed";
        ESP_LOGE(TAG, "Failed to init log worker");
        ui_update_info_labels();
    }

    if (uart_init_err != ESP_OK) {
        s_cfg_status = "UART init failed";
        ESP_LOGE(TAG, "UART init failed: %s", esp_err_to_name(uart_init_err));
        TB_DBGI("UART init failed: %s", esp_err_to_name(uart_init_err));
        ui_update_info_labels();
    }

    if (!s_touch_ok) {
        ui_show_uart();
        s_cfg_status = "Touch not detected";
        ui_update_info_labels();
    }

    if (wifi_apply_mode() != ESP_OK) {
        s_wifi_cfg_status = "Auto apply failed";
        ui_update_info_labels();
    }
    if (web_server_start() != ESP_OK) {
        ESP_LOGW(TAG, "Web UI start failed");
    }

    ESP_LOGI(TAG, "Ready LCD=%dx%d rot=%d bgr=%d touch=%s baud=%d rx=%d tx=%d",
             s_lcd_w,
             s_lcd_h,
             s_disp_cfg.rotation_idx,
             LCD_COLOR_BGR,
             s_touch_ok ? "ok" : "off",
             s_cfg.baud,
             uart_rx_pin(),
             uart_tx_pin());

    while (1) {
        toolbox_uart_poll(UART_PORT, uart_rx_to_ui, NULL);
        uart_log_poll_result();

        lv_tick_inc(20);
        lv_timer_handler();

        vTaskDelay(pdMS_TO_TICKS(20));
    }
}
