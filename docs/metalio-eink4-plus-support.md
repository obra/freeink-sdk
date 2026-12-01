# Metalio E-Ink4-Plus support

Build flag: `-DFREEINK_DEVICE_METALIO_EINK4_PLUS=1`. Profile: `METALIO_EINK4_PLUS`
in `BoardConfig.h`. Pin roles and power sequences come from the vendor firmware
([CloudZao/Metalio-E-INK4-Plus](https://github.com/CloudZao/Metalio-E-INK4-Plus),
board directory `main/boards/metalio-e-ink4-plus`, hardware rev 1.3/1.4). None of
the original board support was validated on hardware when this line was
written; the ported interactive stack (refresh policy, buffered touch,
keyboard timing) has since been measured on a physical unit with CrossPoint.

## Toolchain

The board is an ESP32-S31 (RISC-V), which needs Arduino-ESP32 4 on ESP-IDF 6.1.
Build with the pioarduino `61.04.00-RC1` platform (board `esp32-s31-coreboard-1`),
which in turn needs PlatformIO Core 6.2 or newer. See the `metalio_eink4_plus` env
in `platformio.sample.ini`. The S31 is its own MCU family (`FREEINK_MCU_S31`) and
does not share a binary with other boards.

## Hardware

| Block | Wiring |
|---|---|
| Panel | E0470A14-AF, 4.7" 1216x684 raw parallel, 8-bit bus D0-D7 = GPIO8-15, XCL 16, XLE 17, XOE 18, XSTL 4, MODE 19, SPV 35, BORDER 37, CKV 40 |
| Panel power | TPS65185 at 0x68; WAKEUP/PWRUP/VCOM_CTRL on TCA9555 P0.2/P0.1/P0.0, PWR_GOOD on P0.7; VCOM 1200 mV |
| I2C | SDA 0, SCL 1: TCA9555 0x20 (INT GPIO2), FT6336U 0x38, PCF8563 0x51, BQ27220 0x55, CX25601N 0x6B, SC7A20H 0x19 |
| Touch | FT6336U, INT GPIO5, reset TCA9555 P1.2 |
| Keys | BOOT GPIO61 (confirm); volume up/down P1.0/P1.1 and power P1.7 on the TCA9555, active low; cover keys on the touch panel |
| SD | 4-bit SDMMC: CLK 24, CMD 25, D0-D3 20-23 |
| Frontlight | cool GPIO6, warm GPIO7 (YX6016N EN/PWM, 20 kHz, 10-bit) |
| Power off | pulse P1.3 (100 ms high, 100 ms low) until the power switch cuts power |

## Display

The panel is driven by `EpdiyDriver` over the EPDiy submodule at
`libs/display/epdiy` (LGPL-3.0; [Free-Ink/epdiy](https://github.com/Free-Ink/epdiy),
a fork of [vroland/epdiy](https://github.com/vroland/epdiy) 2.1.3 with ESP32-S31
support taken from the vendor port). Run `git submodule update --init
libs/display/epdiy` before building. The board library `BoardMetalioEInk4Plus`
supplies the EPDiy board definition (TPS65185 sequencing through the expander,
LCD bus pins and line timing) and the panel waveforms.

The host renders in the native 1216x684 frame. Full and Half refreshes use GC16,
Fast uses DU. Grayscale uses the overlay masks onto the displayed B/W page (dark
and light gray) with GL16, or GC16 after a Full or Half base. The panel rails are
powered only for each waveform.

Refresh policy in detail:

| Request | Waveform |
|---|---|
| Full | Black/white clear cycles, then GC16 on every pixel from white (the vendor's deep clean) |
| Half | GC16 on every pixel, unchanged ones included, which cleans the residue DU leaves |
| Fast | DU on the changed pixels; a change over a quarter of the screen runs the trimmed GC16 table instead, because DU leaves a ghost |

The first pass after `begin()` (and after any pass that failed, or after
`deepSleep()`, which forgets the optical baseline) clears the glass and draws
every pixel from white whatever the consumer requested: a differential first
frame never drives pixels that stay white, which left a ghost of the sleep
image. A Fast frame that changes nothing is skipped without powering the panel.
The TPS65185 rails are dropped after every frame; with
`FREEINK_METALIO_EINK4_PLUS_DU_BURST=1` a successful DU pass holds them for a
1.5 s interactive burst window instead (opt-in per build; measured 261 ms cold
DU pass, 174-188 ms inside a burst, and typing on it validated on glass with no
ghosting reported by the device owner).

`displayStart()`/`displayFinish()` hand the waveform pass to a pinned 4 KB
worker task so the caller keeps polling input while the panel scans; when the
worker cannot start, the pass runs inline on the caller as before.

### 16-level images

`supportsGray16Image()` is true. `displayGray16Image()` takes a 4-bpp image
(0 = white .. 15 = darkest in even steps, left pixel in the high nibble) and
maps each level to a waveform level through a table interpolated from a
flatbed scan of a 16-level ramp drawn with GC16 (`kInkLevel` in
`EpdiyDriver.cpp`; the panel's greys are not linear — the scan put level 3 at
about 22% of the way from black to the paper, level 5 at 40%, level 7 at 62%
and level 10 at 86%). A fast turn to the image already on the glass draws
nothing.

`displayGray16ImageWindowAsync()` refreshes one window of the last image: the
refresh scans only the window's rows. With a calibration table installed,
grey-heavy diffs drive the exact Tuned table on the window's rows, while diffs
that are mostly black/white (a few anti-aliasing grey bytes aside) keep the
short DU table; they suit small interactive edits rather than large regions.
On this panel the underlying row-windowed scan under-drives its window (changed
pixels rest short of their target), so window refreshes here are unverified:
keyboard key-clears were switched to whole-panel passes, and the window path
stays dormant until that scan is calibrated.

### Calibrating the 16 levels

`setGray16Levels()` replaces the table 16-level images are drawn with by one
built from three numbers per level (level 0 = white .. 15 = darkest):

| Number | Meaning |
|---|---|
| first | frames pushed toward black, starting from white |
| second | frames pushed back toward white after those |
| third | frames pushed toward white to clear a pixel at this level |

Level 0 (white) holds the top-up for unchanged pixels instead: its first number
is the black frames a pixel that stays black gets on every update, its second
the white frames one that stays white gets, and its third the timing: 0 draws
new ink only after old ink has cleared, nonzero draws a pixel that was white
while the others clear, the two ending together. With the table in use a
changed pixel is cleared to white and then driven to its level, and unchanged
greys are not driven. A clean (not fast) image is drawn from a cleared white
screen; so is the first image after an every-pixel frame of the built-in table
(the first frame after `begin()`, a Half or Full B/W frame): that ink is driven
deeper than the table's clearing reaches and would otherwise stay as a ghost.
A table longer than 64 frames is refused. `getGray16Levels()` returns the
numbers in use; `setGray16Levels(nullptr)` returns to the built-in table.

Two things the S31 needs from consumers:

- **CPU at 320 MHz while drawing.** Arduino boots the S31 at 240 MHz, where the
  two EPDiy line producers cannot keep the LCD stream fed. Consumers raise the
  clock before drawing (CrossPoint does it in its power manager).
- **A bootloader built by the same ESP-IDF as the application.** With a
  mismatched bootloader core 0 runs about 170 times slower and the panel stream
  fails.

## Input

The FT6336U reports the portrait 684x1216 frame. The profile maps it to the
native panel with `swapXY` and `flipY` (the vendor's `x = rawY, y = 683 - rawX`).
The cover-glass keys report as touch points at rawY about 1600: HOME at x 100,
PREV at x 200 (BTN_UP) and NEXT at x 300 (BTN_DOWN), each within 30 counts.

The expander keys (volume, power) are mirrored by a small SDK task that polls
the TCA9555 every 50 ms, so `update()` never reads I2C on the UI loop — single
expander reads episodically stall tens of milliseconds on this board, which
swallowed fast taps when they ran on the loop. When the poller task cannot
start, `update()` falls back to direct reads.

### Touch capture during UI stalls

After `begin()`, Metalio consumers can call `beginBufferedTouch()` and keep
calling `update()` and the existing gesture queries on their main thread: an
SDK task samples the touch controller every 10 ms through the shared I2C lock
into a queue, and only the main thread decodes gestures. Taps that begin and
end while the main thread is inside a frame compose or a panel refresh are
captured instead of missed. Capture timestamps, rather than replay time,
determine tap/hold/swipe duration; downstream gesture timers (such as HOME
double-tap classification) must use `touchFrameTime()` rather than `millis()`.
This mode is mutually exclusive with `beginAsync()`, whose task owns the whole
input state and exposes gesture queues.

The bounded queue holds 256 reports in PSRAM (5,120 bytes), covering at least
2.56 seconds at the nominal sample rate; the queue control structure and the
4,096-byte task stack stay in internal RAM. Failure returns `false` and leaves
the polling path available; unavailable PSRAM does not consume internal RAM as
a fallback. Overflow cancels pending input and waits for release rather than
delivering a partial gesture.

Call `discardBufferedTouch()` when changing screen ownership: queued input and
in-flight old reports are discarded, and a held contact must release before it
can act on the new screen. `prepareForDeepSleep()` and destruction also stop
the sampler, letting its last I2C transfer finish before cleanup. On the Plus
the sampler reads the FT6336U's CST816S-shaped point frame directly; the
board's own FT6336U poll path stays the fallback when the sampler cannot start.

## Not yet supported

Audio (external Bluetooth audio chip on UART 38/39 with I2S 42-45), the
microphone, the CX25601N charger, haptics through the SDK HapticManager (the
motor is expander P0.3; `metalio_plus::vibrate()` drives it directly), and the
USB mass-storage path switch (ANA_SW, GPIO36). The frontlight follows the vendor
in mapping 100% brightness to 10% of the PWM range (`FrontlightConfig::maxPermille`).
