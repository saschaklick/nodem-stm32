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
  SPI TFT, see below. An empty `#tft,` disables it, which is the default.

### The `#tft` line
| Field | Meaning |
|---|---|
| `chip` | `st7735`, `st7789`, `ili9341` or `st7796` |
| `w`:`h` | the panel's own (portrait) size: st7735 128x160, 128x128, 80x160; st7789 240x240, 240x320, 135x240, 170x320; ili9341 240x320; st7796 320x480 |
| `x`:`y` | shift of the picture in the controller's RAM, on top of the chip's usual offset for that size (e.g. `2:1` for a green tab ST7735) |
| `rotation` | 0, 90, 180 or 270 degrees clockwise (default 0); 90/270 give landscape |
| `flags` | any of `i` toggle inversion, `b` toggle red/blue order, `x` / `y` mirror, `f` smooth (bilinear) scaling, `t` test pattern; empty for none |
| `brightness` | backlight 0-100 percent (default 100) |

`f` blends the framebuffer pixels where the `#nodem` mapping scales it up
(`tft:0:0:2:2`) instead of repeating them; text gets softer, and it is slower
than the default. Off by default.

Examples: `#tft,st7789:240:320:0:0:90`, `#tft,st7735:128:160:0:0:90:b:60`. Wrong
colours are nearly always `i` and/or `b`.

`#cfg` shows the stored settings and `#stat` the live state. The `tft` line of
`#stat` is `tft,1,<w>x<h>,<frame_ms>,<period_ms>`: how long the last refresh
that drew anything took, and the time between the starts of the last two. The
TFT only sends the rows of the framebuffer that changed, so on a static screen
these stay at the last values.

## Debugging
With a debug probe attached (`probe-rs run`) a `#reset` leaves the chip halted
under the probe's control; power-cycle the board to test it.

## Memory
The heap is small (72 KB), so the buffers are orchestrated. At boot the
drivers' fixed buffers are allocated first, then the nodem framebuffer takes
the best fit of what is left, keeping 16 KB for the runtime. If the requested
`#nodem` size does not fit it is halved (as often as needed) and every
device mapping is scaled up to match, so the picture keeps its size; `#stat`
shows the size in use and the number of halvings in its `nodem` line, and
`#cfg` the size asked for. A driver that cannot get its buffers makes the
framebuffer give up half its resolution and tries again (the TFT also falls
back to smaller render bands). With no heap at all a tiny static framebuffer is
used, so the command port always stays reachable. After a panic the board
boots in safe mode: smallest framebuffer, no pkg loaded; a normal `#reset`
then boots as usual.
