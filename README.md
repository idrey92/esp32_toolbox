# ESP32 Toolbox UI (ESP-IDF)

Project for ESP32-2432S028R:
- LVGL-based UI
- main menu with smartphone-style square tiles
- UART monitor module
- UART settings page
- global settings module
- display settings page (orientation/colors)
- touch navigation with Home/Back/Gear buttons

## Project structure
- `main/main.c`: UI/screens, touch handling, drawing, app flow
- `main/config_manager.c` + `main/include/config_manager.h`: UART config model, baud helpers, NVS load/save
- `main/uart_manager.c` + `main/include/uart_manager.h`: UART init/apply/poll runtime service
- `main/idf_component.yml`: managed dependency for LVGL (`lvgl/lvgl`)

## Current screens
- `Main Menu`
  - tiles: `UART`, `Settings`
- `UART Monitor`
  - top bar buttons: `Home` + `Gear`
  - UART stream terminal area
- `UART Settings`
  - top bar buttons: `Home` + `Back`
  - `BAUD -/+`, `UART font -/+`, `SAVE` to NVS
- `Global Settings`
  - tiles: `Display`, `WiFi`
- `Display Settings`
  - `Orientation` toggle (saved, display+touch apply after reboot)
  - `Background` color (`-`/`+`)
  - `Text` color (`-`/`+`)
  - `UI font` (`-`/`+`)
  - `SAVE` to NVS
- `WiFi Settings`
  - mode select: `OFF` / `AP` / `STA`
  - `APPLY` mode immediately
  - `SAVE` mode + STA credentials to NVS

## Default pins (`main/main.c`)
LCD:
- MOSI: `GPIO13`
- SCLK: `GPIO14`
- CS: `GPIO15`
- DC: `GPIO2`
- RST: `GPIO12`
- BL: `GPIO21`

Touch (XPT2046):
- MOSI: `GPIO32`
- MISO: `GPIO39`
- SCLK: `GPIO25`
- CS: `GPIO33`
- IRQ: `GPIO36`

UART:
- RX: `GPIO16`
- TX: `GPIO17` (reserved, monitor runs in RX-only mode)
- default baud: `115200` (change in UI)
- `UART0` (`GPIO1/3`) can stay dedicated to USB/CH340 console

SD card (SDSPI):
- CS: `GPIO5`
- MOSI: `GPIO23`
- CLK: `GPIO18`
- MISO: `GPIO19`

## Runtime UART settings
In `UART Settings` screen:
- tap `-` / `+` to change baud rate
- tap `-` / `+` to change UART monitor font size
- `RX-only mode` is always enabled (no TX/swap controls)
- tap `SAVE` to store settings in NVS
- tap `LOG START/STOP` to write incoming UART stream to SD card (`/sdcard/uart_XXX.log`)

Saved values are loaded automatically on boot.

## WiFi settings
In `Global Settings -> WiFi`:
- `OFF`: disable WiFi (`WIFI_MODE_NULL`)
- `AP`: starts AP `ESP32-TOOLBOX` with password `12345678`
- `STA`: starts client mode using stored STA credentials from NVS

Saved WiFi mode and STA credentials are loaded and applied on boot.

## Orientation and color
Recommended for this board:
- `rotation_idx = 6` (stored in NVS via `Display Settings`)
- available rotation cycle: `6 -> 5 -> 0 -> 2`
- `LCD_COLOR_BGR = 0`
- orientation and touch mapping are both applied after reboot

## Touch calibration
If taps do not match buttons, tune:
- `TOUCH_RAW_X_MIN`, `TOUCH_RAW_X_MAX`
- `TOUCH_RAW_Y_MIN`, `TOUCH_RAW_Y_MAX`
- `TOUCH_SWAP_XY`, `TOUCH_INVERT_X`, `TOUCH_INVERT_Y`

Working values for your board:
- `TOUCH_RAW_X_MIN = 260`
- `TOUCH_RAW_X_MAX = 3850`
- `TOUCH_RAW_Y_MIN = 260`
- `TOUCH_RAW_Y_MAX = 3850`
- `TOUCH_SWAP_XY = 1`
- `TOUCH_INVERT_X = 1`
- `TOUCH_INVERT_Y = 1`

## UART source wiring
- external device `TX` -> ESP32 `RX` (`UART_PIN_RX`)
- external device `GND` -> ESP32 `GND`
- logic levels must be `3.3V TTL`

## Build and flash
```bash
idf.py set-target esp32
idf.py build
idf.py -p COMx flash monitor
```

Note:
- project uses `UART2` in RX-only mode (`GPIO16`)
- if you need serial debug logs, temporarily re-enable console output in `menuconfig`

## Quick input test
- connect external `TX` to `UART_PIN_RX` (`GPIO16`)
- send bytes from terminal/generator
- bytes should appear in `UART Monitor`
