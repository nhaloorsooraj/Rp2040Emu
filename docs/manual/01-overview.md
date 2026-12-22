# RP2040-EMU Reference Manual

**Chapter 1 — Overview**

| Document | RP2040-EMU Reference Manual |
|---|---|
| Revision | 0.3 (real-time fast loop, cycle-identical to lock-step) |
| Applies to | rp2040emu 0.3, source tree `src/` |
| Emulated device | Raspberry Pi RP2040, silicon revision B2 (CHIP_ID `0x20002927`), on a Raspberry Pi Pico board (2 MB W25Q16JV flash) |
| Language / build | ISO C11, CMake ≥ 3.13; GCC, Clang, MinGW-w64 or MSVC |

---

## 1.1 Introduction

RP2040-EMU is a from-scratch, cycle-stepped functional emulator of the Raspberry Pi
RP2040 microcontroller. It runs unmodified firmware images (UF2, ELF or raw binary)
produced by the official Raspberry Pi Pico C/C++ SDK, including multicore programs and
programs that use the Programmable I/O (PIO) blocks.

The emulator is written as plain C: one header (`src/rp2040.h`) declares a struct per
hardware block, and one source file implements each block. There are no external
dependencies beyond the C standard library and `libm`.

This manual is written in the style of a device datasheet. Each chapter describes one
subsystem: what is modelled, the register interface exposed to firmware, the timing model,
and every known deviation from the silicon. Section references of the form **DS x.y** refer
to the *RP2040 Datasheet* (see `docs/sources/SOURCES.md`).

## 1.2 Features

- **Dual ARM Cortex-M0+ cores** (ARMv6-M Thumb), lock-stepped on `clk_sys`
  - Complete ARMv6-M instruction set (all 16-bit Thumb instructions plus BL, MSR, MRS, DMB, DSB, ISB)
  - Full exception model: NMI (also routed from SYSCFG), HardFault, SVCall, PendSV, SysTick, 32 external IRQs, tail-chaining, lockup, MSP/PSP banking, PRIMASK, unprivileged thread mode, 8-region MPU
  - NVIC with 2-bit priorities, SCB (VTOR, ICSR, AIRCR, SCR, SHPR2/3), SysTick (processor and 1 µs reference clock)
  - WFI, WFE, SEV with event register, SLEEPONEXIT, SEVONPEND
  - Cortex-M0+ cycle counts (Cortex-M0+ TRM) and 15-cycle interrupt latency
- **Memory system**: 16 KB ROM, 264 KB SRAM with the real striped / non-striped bank mapping, 16 KB XIP cache-as-RAM, 4 KB USB DPRAM, up to 16 MB flash mapped at `0x10000000` with all four XIP aliases, a 2-way XIP cache model that charges flash wait states on misses, and the XIP streaming engine
- **Bus fabric**: atomic XOR / SET / CLR register aliases on every APB and AHB peripheral, narrow-write lane replication
- **SIO**: CPUID, GPIO registers with the 2-flop input synchroniser, two 8-deep inter-core FIFOs, 32 hardware spinlocks, two integer dividers with 8-cycle READY timing, two interpolators per core (blend, clamp, OVERF)
- **PIO0 / PIO1**: 4 state machines each, all nine instructions, side-set (optional and pindir), delays, 16.8 fractional clock divider, autopush / autopull, FIFO join, `MOV STATUS`, wrap, `EXEC` from the CPU, from `OUT EXEC` and `MOV EXEC`, 8 IRQ flags with relative addressing, two system interrupt lines per block, input synchroniser and bypass, OUT_STICKY / INLINE_OUT_EN, DREQ to DMA
- **DMA**: 12 channels, all four register alias layouts, chaining, ring buffers, byte swap, DREQ pacing from PIO, UART, SPI, I2C, ADC, PWM, XIP stream and the pacing timers, every sniffer mode with output reverse/invert, two IRQ lines
- **Peripherals**: TIMER (64-bit, 4 alarms, clocked by the watchdog tick generator), 2× PL011 UART with bit-level frames on the pins, 2× PL022 SPI clocked on the pins, 2× DW I2C master with bus timing, ADC with temperature sensor, FIFO and round robin, RTC with calendar and alarm, USB device controller with a virtual PC host (enumeration, CDC-ACM serial), 8-slice PWM with double buffering and B-pin input modes, IO_BANK0 with function select, all overrides and edge/level interrupts, PADS_BANK0 pulls and input enable, RESETS, CLOCKS with frequency derivation for every generator, XOSC, ROSC, PLL_SYS, PLL_USB, WATCHDOG (with RP2040-E1 behaviour and reboot), PSM, SYSINFO, TBMAN, VREG, SYSCFG
- **Flash**: XIP SSI register model with a serial NOR command model (read, JEDEC ID, unique ID, status, program, erase), flash contents can persist to a host file
- **Boot ROM**: high-level emulated (HLE) ROM with the real public layout — function and data lookup tables, soft-float and soft-double tables, flash routines, core 1 launch protocol, watchdog-reboot vector
- **Host interface**: command-line runner, UART0/1 and USB CDC to the console, interactive keyboard input, scripted UART and USB input, external GPIO drive, ADC voltages and temperature, attachable I2C EEPROM / register devices and SPI EEPROM, VCD waveform capture for logic analysers, real-time throttling, exit-on-text for automated tests

## 1.3 Implementation status

| Block | Status | Chapter |
|---|---|---|
| Cortex-M0+ core ×2, NVIC, SysTick, SCB, MPU | Complete (no debug, no late arrival) | 3 |
| Bus fabric, memory map, atomic aliases, XIP cache timing | Complete (no multi-master contention) | 2 |
| Boot ROM | HLE (behavioural), public API complete | 4 |
| SIO | Complete | 5 |
| PIO ×2 | Complete (pad output one cycle early) | 6 |
| DMA | Complete (bus timing simplified) | 7 |
| TIMER, UART ×2, PWM, GPIO/PADS | Complete (UART IrDA not modelled) | 8 |
| RESETS, CLOCKS, XOSC, ROSC, PLL ×2, WATCHDOG, PSM | Behavioural | 8 |
| XIP SSI + flash | Standard-SPI command model | 8 |
| SPI ×2 | Master mode, Motorola and TI formats on the pins | 8 |
| I2C ×2 | Master mode with bus-phase timing and attachable targets | 8 |
| ADC, RTC | Complete (ideal converter) | 8 |
| USB | Device mode with a virtual full-speed host (CDC-ACM bridged) | 8 |

## 1.4 Architecture

```
                 +-----------------------------------------------------------+
  firmware.uf2   |                       rp2040_t                            |
  firmware.elf ->| loader.c                                                  |
                 |                                                           |
                 |  cpu.c  core[0]  core[1]  (Thumb, NVIC, SysTick, SCB)     |
                 |            |        |                                     |
                 |            +---+----+                                     |
                 |                v                                          |
                 |  bus.c   address decode + XOR/SET/CLR aliases             |
                 |   |  ROM(bootrom.c) XIP/flash(ssi.c) SRAM  SIO(sio.c) PPB |
                 |   +-- APB: sysctl gpio uart spi i2c adc rtc pwm timer     |
                 |   +-- AHB: dma.c  pio.c (PIO0, PIO1)  usb.c (+ host)      |
                 |                                                           |
                 |  rp2040.c  clk_sys loop, IRQ routing, idle fast-forward   |
                 +-----------------------------------------------------------+
                        | UART/USB bytes  | GPIO levels        ^ GPIO drive, ADC V
                        v                 v (vcd.c)            | UART RX, USB OUT
                     console          waveform.vcd          main.c (host)
```

Source files and their responsibilities:

| File | Lines | Content |
|---|---|---|
| `rp2040.h` | 680 | All types and the internal API |
| `rp2040.c` | 245 | Chip creation, reset, main cycle loop, slow-peripheral stepping, interrupt routing, idle fast-forward |
| `cpu.c` | 915 | Cortex-M0+ core, NVIC, SCB, SysTick, MPU |
| `bus.c` | 380 | Address decoder, atomic aliases, XIP cache and stream, identification blocks |
| `bootrom.c` | 375 | HLE boot ROM |
| `sio.c` | 275 | SIO |
| `pio.c` | 585 | PIO blocks and PIO disassembler |
| `dma.c` | 315 | DMA controller and sniffer |
| `timer.c`, `pwm.c`, `gpio.c` | 455 | Timer, PWM, IO_BANK0 / PADS |
| `uart.c` | 445 | PL011 UART with host terminal |
| `spi.c` | 330 | PL022 SPI and 25xx EEPROM model |
| `i2c.c` | 350 | DW_apb_i2c and I2C target models |
| `adc.c`, `rtc.c` | 325 | ADC and RTC |
| `usb.c` | 600 | USB device controller and virtual host |
| `sysctl.c` | 315 | Resets, clocks, oscillators, PLLs, watchdog, PSM, SYSCFG |
| `ssi.c` | 135 | XIP SSI and serial flash model |
| `loader.c` | 140 | UF2 / ELF / BIN loaders |
| `vcd.c` | 50 | VCD writer |
| `main.c` | 255 | Command-line front end |

## 1.5 Conventions

- Register offsets are given in hexadecimal relative to the block base address.
- **R/W/RO/WO/W1C/SC** follow the datasheet: read/write, read-only, write-only,
  write-one-to-clear, self-clearing.
- "Modelled" means the behaviour is implemented; "stub" means the register stores the written
  value and returns it, with selected status bits forced to an idle value.
- Cycle counts are counts of `clk_sys` cycles.
- Notes marked **Deviation** describe a known difference from the silicon.
