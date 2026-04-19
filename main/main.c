#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>

#include "driver/gpio.h"
#include "driver/spi_master.h"
#include "esp_err.h"
#include "esp_log.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "lvgl.h"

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
#define TOUCH_HOST              SPI3_HOST
#define TOUCH_PIN_MOSI          32
#define TOUCH_PIN_MISO          39
#define TOUCH_PIN_CLK           25
#define TOUCH_PIN_CS            33
#define TOUCH_PIN_IRQ           36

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
#define UART_PIN_RX             22  /* Custom RX for toolbox UART */
#define UART_PIN_TX             27  /* Custom TX for toolbox UART */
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

static const char *TAG = "toolbox_lvgl";

#define TB_DBGI(...) do { } while (0)

static spi_device_handle_t s_lcd_spi;
static spi_device_handle_t s_touch_spi;
static bool s_touch_ok;

static int s_lcd_w;
static int s_lcd_h;
static int s_active_rotation_idx;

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
static bool s_cfg_dirty;
static const char *s_cfg_status = "Loaded";
static bool s_disp_dirty;
static const char *s_disp_status = "Loaded";

static lv_color_t s_lvgl_draw_buf[LCD_SIZE_LONG * LVGL_DRAW_BUF_LINES];

static lv_obj_t *s_screen_main;
static lv_obj_t *s_screen_uart;
static lv_obj_t *s_screen_settings;
static lv_obj_t *s_screen_global_settings;
static lv_obj_t *s_screen_display_settings;

static lv_obj_t *s_uart_info_label;
static lv_obj_t *s_uart_textarea;
static uint32_t s_uart_chars;

static lv_obj_t *s_settings_uart_label;
static lv_obj_t *s_settings_baud_label;
static lv_obj_t *s_settings_font_label;
static lv_obj_t *s_settings_status_label;
static lv_obj_t *s_disp_rot_label;
static lv_obj_t *s_disp_bg_label;
static lv_obj_t *s_disp_txt_label;
static lv_obj_t *s_disp_font_label;
static lv_obj_t *s_disp_status_label;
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
    uint8_t tx[3] = {cmd, 0, 0};
    uint8_t rx[3] = {0};
    spi_transaction_t t = {0};

    t.length = 24;
    t.tx_buffer = tx;
    t.rx_buffer = rx;

    if (spi_device_transmit(s_touch_spi, &t) != ESP_OK) {
        return 0;
    }

    return (uint16_t)(((rx[1] << 8) | rx[2]) >> 3) & 0x0FFF;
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
    esp_err_t err;

    gpio_config_t irq_cfg = {
        .pin_bit_mask = (1ULL << TOUCH_PIN_IRQ),
        .mode = GPIO_MODE_INPUT,
        .pull_up_en = GPIO_PULLUP_DISABLE,
        .pull_down_en = GPIO_PULLDOWN_DISABLE,
        .intr_type = GPIO_INTR_DISABLE,
    };
    ESP_ERROR_CHECK(gpio_config(&irq_cfg));

    spi_bus_config_t buscfg = {
        .mosi_io_num = TOUCH_PIN_MOSI,
        .miso_io_num = TOUCH_PIN_MISO,
        .sclk_io_num = TOUCH_PIN_CLK,
        .quadwp_io_num = -1,
        .quadhd_io_num = -1,
        .max_transfer_sz = 8,
    };

    err = spi_bus_initialize(TOUCH_HOST, &buscfg, SPI_DMA_CH_AUTO);
    if (err != ESP_OK) {
        ESP_LOGW(TAG, "Touch bus init failed: %s", esp_err_to_name(err));
        s_touch_ok = false;
        return;
    }

    spi_device_interface_config_t devcfg = {
        .clock_speed_hz = 2 * 1000 * 1000,
        .mode = 0,
        .spics_io_num = TOUCH_PIN_CS,
        .queue_size = 1,
    };

    err = spi_bus_add_device(TOUCH_HOST, &devcfg, &s_touch_spi);
    if (err != ESP_OK) {
        ESP_LOGW(TAG, "Touch device init failed: %s", esp_err_to_name(err));
        s_touch_ok = false;
        return;
    }

    s_touch_ok = true;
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
        s_screen_main, s_screen_uart, s_screen_settings, s_screen_global_settings, s_screen_display_settings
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

    s_uart_info_label = lv_label_create(s_screen_uart);
    lv_obj_set_pos(s_uart_info_label, UI_PAD, UI_TOP_BAR_H + 2);

    s_uart_textarea = lv_textarea_create(s_screen_uart);
    lv_obj_set_pos(s_uart_textarea, UI_PAD, UI_TOP_BAR_H + 20);
    lv_obj_set_size(s_uart_textarea, s_lcd_w - UI_PAD * 2, s_lcd_h - UI_TOP_BAR_H - 24 - UI_PAD);
    lv_textarea_set_one_line(s_uart_textarea, false);
    lv_textarea_set_placeholder_text(s_uart_textarea, "Waiting UART data...");
    lv_obj_clear_flag(s_uart_textarea, LV_OBJ_FLAG_CLICKABLE);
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

    s_screen_global_settings = lv_obj_create(NULL);
    ui_prepare_screen(s_screen_global_settings);
    ui_create_top_bar(s_screen_global_settings, "GLOBAL SETTINGS", true, ui_evt_open_main, false);

    btn = lv_btn_create(s_screen_global_settings);
    lv_obj_set_size(btn, tile, tile);
    lv_obj_set_pos(btn, (s_lcd_w - tile) / 2, UI_TOP_BAR_H + 18);
    lv_obj_set_style_radius(btn, 16, 0);
    lv_obj_set_style_pad_all(btn, 0, 0);
    lv_obj_add_event_cb(btn, ui_evt_open_display_settings, LV_EVENT_CLICKED, NULL);
    icon = lv_label_create(btn);
    lv_label_set_text(icon, LV_SYMBOL_SETTINGS);
    lv_obj_align(icon, LV_ALIGN_TOP_MID, 0, 10);
    lbl = lv_label_create(btn);
    lv_label_set_text(lbl, "Display");
    lv_obj_align(lbl, LV_ALIGN_BOTTOM_MID, 0, -10);

    lbl = lv_label_create(s_screen_global_settings);
    lv_label_set_text(lbl, "System-wide visual settings");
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

static void ui_init(void)
{
    ui_create_main_screen();
    ui_create_uart_screen();
    ui_create_settings_screen();
    ui_create_global_settings_screen();
    ui_create_display_settings_screen();
    ui_apply_display_theme();
    ui_update_info_labels();
    ui_show_main();
}

static void uart_rx_to_ui(char c, void *ctx)
{
    char s[2] = {0};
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

    s[0] = c;
    lv_textarea_add_text(s_uart_textarea, s);

    s_uart_chars++;
    if (s_uart_chars > UART_TEXT_MAX_CHARS) {
        lv_textarea_set_text(s_uart_textarea, "[trim]\n");
        s_uart_chars = 7;
    }

    lv_textarea_set_cursor_pos(s_uart_textarea, LV_TEXTAREA_CURSOR_LAST);
    lv_obj_scroll_to_y(s_uart_textarea, LV_COORD_MAX, LV_ANIM_OFF);
}

void app_main(void)
{
    esp_err_t uart_init_err;

    ESP_ERROR_CHECK(toolbox_cfg_init_storage());
    toolbox_cfg_load(&s_cfg, UART_DEFAULT_BAUD);
    /* Keep UART monitor wiring deterministic in RX-only mode. */
    s_cfg.swap_rx_tx = false;
    toolbox_cfg_load_display(&s_disp_cfg, DEFAULT_ROTATION_IDX, 0, 0, DISP_DEFAULT_FONT_IDX);
    s_cfg.uart_font_idx %= FONT_SIZE_COUNT;
    s_disp_cfg.ui_font_idx %= FONT_SIZE_COUNT;
    s_active_rotation_idx = s_disp_cfg.rotation_idx;
    s_cfg_dirty = false;
    s_cfg_status = "Loaded from NVS";
    s_disp_dirty = false;
    s_disp_status = "Loaded from NVS";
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
    lvgl_port_init();

    uart_init_err = toolbox_uart_init(UART_PORT, &s_cfg, UART_PIN_RX, UART_PIN_TX);

    ui_init();
    ui_touch_lockout();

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

        lv_tick_inc(20);
        lv_timer_handler();

        vTaskDelay(pdMS_TO_TICKS(20));
    }
}
