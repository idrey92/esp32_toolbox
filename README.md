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
  - `BAUD -/+`, `SWAP RX/TX`, `SAVE` to NVS
- `Global Settings`
  - tile: `Display`
- `Display Settings`
  - `Orientation` toggle (saved, applies after reboot)
  - `Background` color (`-`/`+`)
  - `Text` color (`-`/`+`)
  - `SAVE` to NVS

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
- RX: `GPIO3` (`RXD0`)
- TX: `GPIO1` (`TXD0`)
- default baud: `115200` (change in UI)
- ESP-IDF console is disabled in `sdkconfig` to keep UART0 data clean

## Runtime UART settings
In `UART Settings` screen:
- tap `-` / `+` to change baud rate
- tap `TOGGLE` to swap RX/TX mapping
- tap `SAVE` to store settings in NVS

Saved values are loaded automatically on boot.

## Orientation and color
Recommended for this board:
- `rotation_idx = 6` (stored in NVS via `Display Settings`)
- `LCD_COLOR_BGR = 0`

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
- if `SWAP RX/TX` is ON, RX/TX roles are swapped in software

## Build and flash
```bash
idf.py set-target esp32
idf.py build
idf.py -p COMx flash monitor
```

## Debug flag
Compile-time debug flag is available:
- `menuconfig -> Toolbox Options -> Enable toolbox debug logs` (`CONFIG_TOOLBOX_DEBUG`)

Note:
- project currently disables ESP-IDF console on UART0 to keep UART monitor data clean
- if you need serial debug logs, temporarily re-enable console output in `menuconfig`

## Quick loopback test
- short `UART_PIN_TX` and `UART_PIN_RX`
- send bytes from terminal
- bytes should appear in `UART Monitor`
