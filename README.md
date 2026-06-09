# 8Encoder Robust Firmware (STM32F030 / M5Stack Unit 8Encoder)

A drop-in replacement firmware for the **M5Stack Unit 8Encoder** (STM32F030C8),
reworked for **reliable quadrature decoding** and **low-latency I2C**, and packaged
as a clean **PlatformIO** project. The I2C register map is unchanged, so existing
host libraries keep working — it just stops dropping counts.

Based on M5Stack's official firmware:
**https://github.com/m5stack/M5Unit-8Encoder-Internal-FW** (MIT). This fork adapts
the application sources and replaces the build system; CMSIS + HAL + startup come
from PlatformIO's `stm32cube` framework package.

- Product / docs: <https://docs.m5stack.com/en/unit/UNIT%208Encoder>
- Original I2C protocol (PDF): <https://github.com/m5stack/M5Unit-8Encoder/blob/main/docs/8Encoder_I2C_Protocol.pdf>
- Host library (Arduino): <https://github.com/m5stack/M5Unit-8Encoder>

---

## Why

The stock firmware decodes the encoders inside the GPIO EXTI interrupt, where it
busy-waits a ~150-iteration debounce **with all EXTI disabled**. Turning several
encoders at once therefore drops counts, and the slide-switch read (`0x60`)
busy-waits ~1500 iterations **while clock-stretching the I2C bus**, causing latency
spikes. This firmware removes both problems while preserving the protocol byte for
byte.

## Features

- **Timer-sampled quadrature decoding.** All 8 channels are sampled from a TIM14
  update interrupt at 5 kHz and decoded with a 4-state Gray-code table. Invalid
  (bounce) transitions decode to 0 — inherent debounce, no global interrupt disable,
  channels fully independent. No more dropped counts on simultaneous turns.
- **Non-blocking, cached buttons + slide switch.** Debounced in the main loop and
  cached, so the `0x50`/`0x60`/`0x61`/`0x62` reads return immediately — no busy-wait,
  no clock-stretch.
- **Race-free increments.** The TIM14 sampler and the I2C peripheral share NVIC
  priority 0 (Cortex-M0 has no same-priority nesting), so the increment
  read-and-clear can't race the decoder.
- **I2C digital filter enabled** (2 periods) for spike rejection on long cables.
- **Identical register map** (see below); reports firmware version **3** at `0xFE`
  (M5's stock reports 2), so a host can detect which firmware is running.
- **PlatformIO build**, flashed over SWD.

## Hardware

| | |
|---|---|
| MCU | STM32F030C8T6 — Cortex-M0, 64 KB flash / 8 KB RAM, 48 MHz (HSI→PLL) |
| Device | M5Stack Unit 8Encoder — 8× EC11 encoders w/ push, 1 toggle switch, 9× WS2812 |
| Bus | I2C, 7-bit address `0x41` (Grove Port.A) |
| Programming | SWD — SWDIO / SWCLK / 3V3 / GND pads on the unit |

## I2C protocol (register map)

The master writes the 1-byte register pointer (with a STOP), then issues a separate
read. **No repeated-start.**

| Register | Name | R/W | Size | Notes |
|---|---|---|---|---|
| `0x00`–`0x1F` | Counter | R/W | 4 B/ch | Absolute count, `int32` little-endian. One channel per transaction (`reg = ch*4`). Free-running (wraps). |
| `0x20`–`0x3F` | Increment | R | 4 B/ch | Signed delta since last read; **auto-clears on read**. `reg = 0x20 + ch*4`. |
| `0x40`–`0x47` | Counter reset | W | 1 B/ch | Write non-zero at `0x40+ch` to zero that counter. |
| `0x50`–`0x57` | Buttons | R | 1 B/ch | `0` = pressed, `1` = released. A burst read of 8 bytes from `0x50` returns all. |
| `0x58`–`0x5F` | Button toggle count | R | 1 B/ch | Increments on release; clears on read. |
| `0x60` | Slide switch (K9) | R | 1 B | Switch level. |
| `0x61` | Encoder-change mask | R | 1 B | bit *i* = channel *i* moved since last read; **auto-clears on read**. |
| `0x62` | Button mask | R | 1 B | bit *i*: `1` = released, `0` = pressed (all 8 in one byte). |
| `0x70`–`0x8A` | RGB LEDs | R/W | 3 B/LED | 9 LEDs × `[R,G,B]`. Write starts at `0x70`; data length must be a multiple of 3. |
| `0xFE` | Firmware version | R | 1 B | This firmware = **3** (stock = 2). |
| `0xFF` | I2C address | R/W | 1 B | `1`–`127`; persisted to flash, takes effect immediately. |

**Access rules**

- Counter / Increment reads return exactly 4 bytes for one channel — there is **no
  cross-channel burst**; address each channel individually.
- LED writes: start at `0x70`, data length a multiple of 3.

**Recommended host polling** (cheap — 3 transactions when idle):

1. Read `0x61` → bitmask of encoders that moved (this clears it).
2. For each set bit, read that channel's increment at `0x20 + ch*4`.
3. Read `0x62` → all 8 button states in one byte.
4. Read `0x60` → slide switch.

Mechanical detented encoders typically emit ~2 quadrature counts per physical
detent on this hardware, so a host fold of 2 counts → 1 step gives one increment per
click. Verify on your unit (see *Calibration*).

## Build

Requires [PlatformIO](https://platformio.org/). From the project root:

```sh
pio run
```

The board definition (`boards/8encoder_f030c8.json`) and linker
(`ldscript/STM32F030C8Tx_APP.ld`) are included; no STM32CubeMX needed.

## Flash (SWD / ST-Link)

```sh
pio run -t upload
```

The uploader runs openocd `program {firmware.elf} verify reset`, which writes the
ELF's **section content** at its load addresses (the vector table lands at
`0x08000000`).

> ⚠️ **Do not write the raw `.elf` *file* to flash, and do not point a flasher at a
> base offset.** Doing so drops the ELF header (magic `7f 45 4c 46`) where the reset
> vectors must be, and the core locks up at reset. To flash manually, use:
> ```sh
> openocd -f interface/stlink.cfg -f target/stm32f0x.cfg \
>   -c "program {.pio/build/8encoder/firmware.elf} verify reset; shutdown"
> ```

## ⚠️ This replaces the M5 bootloader

The image is **standalone**: it boots directly from the flash base (`0x08000000`),
so flashing it **overwrites M5's factory I2C bootloader**. After that, the unit can
only be reprogrammed over **SWD** — the I2C field-update path is gone.

If you would rather keep the M5 bootloader, link the application at `0x08001000`
instead (edit `ORIGIN` in the linker script), restore the vector-table-to-SRAM
relocation the original firmware does at boot, and flash without erasing pages 0–3.
That path is out of scope here; the default build targets a clean SWD-only unit.

Memory layout (standalone):

| Region | Address | Contents |
|---|---|---|
| Application | `0x08000000`–`0x0800FBFF` | this image (vector table at the base) |
| NVS | `0x0800FC00`–`0x0800FFFF` | stored I2C address (preserved across re-flash) |

`program` erases only the sectors the image occupies, so the stored I2C address
survives. A full-chip erase is harmless too — the address just defaults back to
`0x41` and is rewritten.

## Calibration

- **Counts per detent.** Clear a counter (write `1` to `0x40+ch`), rotate exactly
  one detent, then read the increment at `0x20+ch*4`. That magnitude is your
  counts-per-detent; fold it on the host so one click = one step.
- **Direction.** If clockwise rotation *decreases* the counter, flip `ENC_DIR` to
  `-1` in `src/main.c` and re-flash.
- **Sample rate.** The decoder runs at 5 kHz (`MX_TIM14_Init`), comfortable for
  hand-spun EC11s. Raise it if you drive the encoders mechanically at high speed.

## Project layout

```
.
├── platformio.ini                 PlatformIO config (custom upload command)
├── boards/8encoder_f030c8.json    custom board definition (STM32F030C8T6)
├── ldscript/STM32F030C8Tx_APP.ld  standalone linker (FLASH @ 0x08000000)
├── include/                       project headers + stm32f0xx_hal_conf.h
└── src/                           application sources (main, i2c slave, ws2812, flash)
```

## Credits & license

- Original firmware © 2022 M5Stack — **MIT** —
  <https://github.com/m5stack/M5Unit-8Encoder-Internal-FW>
- STM32 HAL / CMSIS supplied by PlatformIO's `stm32cube` framework, under their
  respective STMicroelectronics licenses.

Released under the **MIT License** (see `LICENSE`), the same terms as the upstream
firmware.
