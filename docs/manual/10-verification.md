# Chapter 10 — Verification

## 10.1 Test firmware

All test programs in `tests/firmware/` are built with the **official Pico SDK (2.1.1)** and
`arm-none-eabi-gcc` 13.2, so the emulator is tested against the same code real projects use.
Pre-built UF2 files are in `tests/prebuilt/` so the tests run without an ARM toolchain.

| Program | Purpose |
|---|---|
| `hello` | `stdio` over UART0, float and double `printf` |
| `blink` | GPIO 25 toggled with `sleep_ms(500)`; exercises the alarm pool and WFE sleep |
| `pio_ws2812` | Standard WS2812 PIO program (side-set, delays, autopull, FIFO join, fractional divider) |
| `bench` | CPU-bound CRC loop for one second, used to measure emulation speed |
| `selftest` | 36 self-checking tests, below |
| `periph_test` | 26 self-checking tests of the serial, analogue and timing peripherals (Section 10.1.2) |
| `uart_echo` | Echoes characters received on GPIO1: the host terminal → RX pin → PL011 receiver path |
| `usb_hello` | `stdio` over USB CDC with TinyUSB: enumeration, DTR detection, bulk IN printing, bulk OUT echo |

### 10.1.1 Self-test coverage

| Area | Checks |
|---|---|
| CPU | recursion, signed division, 64-bit multiply/divide, CLZ/CTZ/popcount (ROM), SysTick interrupt at 100 µs |
| SIO | hardware divider, interpolator lane, FIFO echo with core 1, 2 × 1000 spinlock-protected increments from both cores |
| Float / double | `sqrtf`, `sinf`, `exp`, `atan2`, `printf("%.3f %d %e")`, conversions |
| Timer / clocks | `sleep_ms(10)` accuracy (10.000–10.100 ms), alarm interrupt, `clk_sys` = 125 MHz |
| GPIO | SIO output read-back, pull-up / pull-down, rising-edge interrupts |
| Multicore | `multicore_launch_core1`, FIFO, `multicore_reset_core1` |
| DMA | chained memory-to-memory copy with IRQ, byte transfers with read ring |
| PWM | wrap interrupt count at 100 kHz over 1 ms (99–101) |
| PIO | invert via PULL/MOV/PUSH, DMA in and out of a state machine, popcount with JMP conditions, `pio_sm_exec`, square wave with fractional divider (edges counted by GPIO IRQ), `IN PINS` + autopush, `IRQ WAIT` + system interrupt, side-set with enable bit |
| Flash | `flash_range_erase` + `flash_range_program` then XIP read-back (runs boot2 through the SSI model) |
| Watchdog | `watchdog_reboot()`, scratch registers survive, `watchdog_caused_reboot()` |

### 10.1.2 Peripheral test coverage (`periph_test`)

Run with `--adc 0=1.65 --i2c 0:eeprom@0x50 --spi-mem 1:13`.

| Area | Checks |
|---|---|
| UART | loopback of 10 bytes, frame timing at 115200 baud (868 µs ± 3 %), break detection (BE, data 0), even-parity frame without errors |
| ADC | temperature sensor reads 27 °C, GPIO26 at 1.65 V reads 2048 ± 2, round robin AIN0/AIN4 through the FIFO, 8 samples in 16 µs (500 ksps) |
| SPI | loopback at 1 MHz with bit-time check (4 bytes in 32–40 µs), write and read back the attached 25xx EEPROM with a SIO chip select |
| I2C | EEPROM write, pointer write with `nostop` + repeated-start read, timing of a 3-byte write at 400 kHz, address NACK returns `PICO_ERROR_GENERIC` |
| PWM | B-pin rising-edge counting (10 edges driven through OUTOVER), TOP double-buffered until wrap |
| Interpolator | blend result on lanes 0 and 1, OVERF flags |
| DMA | sniffer CRC-32 check value `0xCBF43926`, pacing timer at 1 MHz (100 words in ~100 µs), XIP streaming into RAM |
| SIO / system | divider READY after 8 cycles, NMI via SYSCFG mask, IRQOVER force-high creates edge and level events |
| RTC | leap-day rollover 2024-02-28 23:59:58 → 2024-02-29 00:00:01 with day-of-week, repeating alarm fires exactly once |

## 10.2 Running the tests

```
tests/run_tests.sh build/rp2040emu          (Linux, macOS, Git Bash / MSYS2 on Windows)
```

Expected output:

```
ok   hello
ok   blink
ok   selftest
ok   periph
ok   uart-rx
ok   usb-cdc
ok   ws2812
decoded: ff0000 00ff00 0000ff a5a5a5
ok   ws2812-waveform
```

To rebuild the firmware: install the Pico SDK and `arm-none-eabi-gcc`, then

```
cmake -S tests/firmware -B tests/firmware/build -DPICO_SDK_PATH=<path-to-pico-sdk>
cmake --build tests/firmware/build
```

## 10.3 Results (revision 0.2)

| Test | Result |
|---|---|
| selftest | `SELFTEST DONE pass=36 fail=0` |
| periph_test | `PERIPH DONE pass=26 fail=0` |
| uart_echo | `[h][i][!]` echoed from `--uart-in "hi!"` |
| usb_hello | Enumerated as VID 2e8a PID 000a CDC-ACM about 131 ms after power-on (100 ms debounce + 10 ms reset + 10 ms recovery + ~3 ms of control transfers); `--usb-in Z` echoed as `got 'Z'` |
| WS2812 waveform | 96 bits decoded exactly; high time 0.376 µs ('0') / 0.744–0.752 µs ('1'), bit period 1.248–1.256 µs (fractional-divider jitter as on silicon) |
| blink | LED toggles at exactly 500 ms intervals of emulated time |

## 10.4 Performance

Measured on one x86-64 core of a shared cloud machine (Linux, GCC 13 `-O2`). Each figure is
the best of three runs. A desktop PC is usually faster.

| Workload | Effective `clk_sys` rate | Real time (125 MHz)? |
|---|---|---|
| `bench` (core 0 busy, core 1 parked) | ≈ 138 MHz | yes, 1.10× |
| `usb_hello` (TinyUSB task loop polling the timer, never sleeps) | ≈ 150 MHz | yes, 1.2× |
| `bench --lockstep` (reference mode) | ≈ 61 MHz | no |
| `blink` (mostly sleeping) | > 10 GHz thanks to idle fast-forward (Section 2.3.2) | yes |
| PIO running (not stalled), DMA busy or PWM enabled | lock-step for those cycles, ≈ 60 MHz | no, see 11.1 |
| full `run_tests.sh` | about 4.4 s wall (revision 0.2: 22 s) | |

Run with `--realtime` to lock emulated time to the wall clock (Section 9). If the host cannot
keep up, for example while PWM is running, emulated time falls behind: timing *inside* the
emulation stays exact, but it runs slower than real time. `--realtime --stats` reports the
largest lag it saw.

## 10.5 Fast-loop equivalence test

`tests/equiv.sh [emulator]` runs every test firmware (`hello`, `blink`, `selftest`, `periph`,
`uart-rx`, `usb-cdc`, `ws2812`, `bench`) twice, once normally and once with `--lockstep`. It
then requires four things to match:

* byte-identical console output and statistics, including the final machine-state hash
  (SRAM, USB DPRAM, core registers, timer, cycle count),
* an identical hash of (core, cycle, PC) over every executed instruction,
* a byte-identical VCD waveform of all 30 GPIOs.

All eight pass. While the fast loop was being developed, this test caught three real
one-cycle errors:

* a stale time base during register reads,
* core 1 waking one cycle late after core 0 executed SEV,
* PIO dividers advanced across a state machine's enable.

All three were fixed before release.
