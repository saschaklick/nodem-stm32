# nodem-stm32
STM32 implementation for nodem-rs, for the STM32F411 "Black Pill". Everything
talks over the USB serial port (the nodem-rs command protocol, `#...` admin
commands). The nodem framebuffer is shown by up to three output drivers.

## Pins
| Pin | Function |
|---|---|
| PA11 / PA12 | USB D- / D+ |
| PB6 / PB7 | I2C1 SCL / SDA: the OLED (the VM's i2c port 0 shares the bus) |
| PA7 | SPI1 MOSI: iLED (WS2812) data |
| PB13 / PB15 | SPI2 SCK / MOSI: the TFT |
| PB12 / PB14 / PA8 | TFT CS / DC / RST |
| PA9 | TFT backlight (BL/BLK), PWM from TIM1 CH2 |
| PA2 / PA3 | USART2 TX / RX: VM uart port 1 |
| PB4 / PB5 / PB0 / PB1 | TIM3 CH1-4: VM pwm |

The other pins are available to the VM's gpio.

## Output drivers
Each is configured over serial and applies at once; the setting is stored in
flash. A driver only shows nodem's framebuffer if it is mapped as a device in
`#nodem`, e.g. `#nodem,128:64:1,oled:0:0:1:1,tft:0:0:2:2`.

* `#oled,<chip>:<w>:<h>:<x>:<y>[:<rotation>]`: monochrome I2C OLED
  (`ssd1306`, `sh1106`).
* `#iled,...`: WS2812 chain on SPI1 + DMA.
* `#tft,<chip>:<w>:<h>:<x>:<y>[:<rotation>[:<flags>[:<brightness>]]]`: colour
  SPI TFT. Chips: `st7735` (128x160, 128x128, 80x160), `st7789` (240x240,
  240x320, 135x240, 170x320), `ili9341` (240x320), `st7796` (320x480). The
  size is the panel's own (portrait) size, `rotation` 0/90/180/270, and
  `brightness` the backlight in percent. Flags: `i` toggles the inversion,
  `b` red/blue order, `x` / `y` mirroring, `t` shows a test pattern (colour
  bars, a border and a red square in the top left corner) instead of nodem's
  output. An empty `#tft,` disables the display, which is the default.

`#cfg` shows the stored settings and `#stat` the live state. The `tft` line of
`#stat` is `tft,1,<w>x<h>,<frame_ms>,<period_ms>`: how long the last refresh
that drew anything took, and the time between the starts of the last two. The
TFT only sends the rows of the framebuffer that changed, so on a static screen
these stay at the last values.

## Debugging
With a debug probe attached (`probe-rs run`) a `#reset` leaves the chip halted
under the probe's control; power-cycle the board to test it.
