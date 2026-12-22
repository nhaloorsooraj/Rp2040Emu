# Chapter 2 — System Description

## 2.1 Address map

| Base | End | Size | Region | Implementation |
|---|---|---|---|---|
| `0x00000000` | `0x00003FFF` | 16 KB | Boot ROM | HLE ROM image (Chapter 4). Writes ignored |
| `0x10000000` | `0x10FFFFFF` | 16 MB | XIP, cached | Flash array, mirrored modulo flash size. Writes ignored |
| `0x11000000` | `0x11FFFFFF` | 16 MB | XIP, no-allocate | Same flash array |
| `0x12000000` | `0x12FFFFFF` | 16 MB | XIP, no-cache | Same flash array |
| `0x13000000` | `0x13FFFFFF` | 16 MB | XIP, no-cache no-allocate | Same flash array |
| `0x14000000` | `0x14000FFF` | | XIP_CTRL | Cache control, counters, streaming engine (Section 8.11) |
| `0x15000000` | `0x15003FFF` | 16 KB | XIP SRAM (cache-as-RAM) | Plain RAM |
| `0x18000000` | `0x18000FFF` | | XIP SSI | Section 8.11 |
| `0x20000000` | `0x20041FFF` | 264 KB | SRAM, striped | SRAM0–3 word-interleaved, SRAM4/5 linear |
| `0x21000000` | `0x21041FFF` | 264 KB | SRAM, non-striped alias | Banks in order: SRAM0 at `0x21000000`, SRAM1 at `0x21010000`, … (same storage as the striped view) |
| `0x40000000` | `0x4006FFFF` | | APB peripherals | Table 2-2 |
| `0x50000000` | `0x50000FFF` | | DMA | Chapter 7 |
| `0x50100000` | `0x50100FFF` | 4 KB | USB DPRAM | Plain RAM (byte addressable) |
| `0x50110000` | `0x50110FFF` | | USBCTRL registers | Section 8.16 |
| `0x50200000` | `0x50200FFF` | | PIO0 | Chapter 6 |
| `0x50300000` | `0x50300FFF` | | PIO1 | Chapter 6 |
| `0x50400000` | `0x50400FFF` | | XIP_AUX | XIP stream FIFO (Section 8.11) |
| `0xD0000000` | `0xD0000FFF` | | SIO | Chapter 5 (per-core view) |
| `0xE0000000` | `0xE000FFFF` | | Cortex-M0+ PPB | Chapter 3 (per-core) |

Any access outside these regions raises a bus fault, which the core turns into a HardFault.

**Table 2-2. APB peripheral slots** (each slot is 16 KB, `slot = (addr − 0x40000000) >> 14`)

| Base | Block | Status | | Base | Block | Status |
|---|---|---|---|---|---|---|
| `0x40000000` | SYSINFO | Modelled | | `0x40038000` | UART1 | Modelled |
| `0x40004000` | SYSCFG | Modelled (NMI, sync bypass) | | `0x4003C000` | SPI0 | Modelled |
| `0x40008000` | CLOCKS | Modelled | | `0x40040000` | SPI1 | Modelled |
| `0x4000C000` | RESETS | Modelled | | `0x40044000` | I2C0 | Modelled |
| `0x40010000` | PSM | Modelled | | `0x40048000` | I2C1 | Modelled |
| `0x40014000` | IO_BANK0 | Modelled | | `0x4004C000` | ADC | Modelled |
| `0x40018000` | IO_QSPI | CS override only | | `0x40050000` | PWM | Modelled |
| `0x4001C000` | PADS_BANK0 | Modelled | | `0x40054000` | TIMER | Modelled |
| `0x40020000` | PADS_QSPI | Stub | | `0x40058000` | WATCHDOG | Modelled |
| `0x40024000` | XOSC | Modelled | | `0x4005C000` | RTC | Modelled |
| `0x40028000` | PLL_SYS | Modelled | | `0x40060000` | ROSC | Modelled |
| `0x4002C000` | PLL_USB | Modelled | | `0x40064000` | VREG_AND_CHIP_RESET | Register file |
| `0x40030000` | BUSCTRL | Stub | | `0x4006C000` | TBMAN | Modelled (ASIC) |
| `0x40034000` | UART0 | Modelled | | | | |

## 2.2 Bus fabric

### 2.2.1 Atomic register aliases (DS 2.1.2)

Every APB and AHB peripheral (not SIO, not the PPB) is visible four times within its 16 KB
window:

| Offset | Operation on write |
|---|---|
| `+0x0000` | normal read/write |
| `+0x1000` | XOR: `reg ← reg ^ data` |
| `+0x2000` | SET: `reg ← reg \| data` |
| `+0x3000` | CLR: `reg ← reg & ~data` |

The bus implements the alias by reading the register through the block's normal read
handler, applying the operation and writing the result through the block's write handler.
Reads from an alias behave like normal reads.

**Deviation:** for the few registers whose read has a side effect (FIFO pops such as
`PIO RXFn`, `UARTDR`, `SIO FIFO_RD`), an aliased write also performs that read. Firmware never
uses aliases on such registers.

### 2.2.2 Narrow writes (DS 2.1.4)

8-bit and 16-bit writes to peripheral registers are replicated across all byte lanes
(`0xAB` becomes `0xABABABAB`), exactly as the APB/AHB bridges do. This makes
`*(volatile uint8_t *)&pio->txf[0] = x` push `x` replicated four times, as on hardware.
Writes to memories (SRAM, XIP SRAM, USB DPRAM) are true byte/halfword writes.
Narrow reads return the addressed lane of the 32-bit register.

### 2.2.3 Bus masters

Three masters access the bus: core 0, core 1 and the DMA. They are served sequentially
within each cycle in the order core 0, core 1, PIO, DMA (Section 2.3). SRAM, peripherals and
SIO complete in one cycle; bus contention between masters is not modelled (**deviation**).

**XIP wait states.** Flash accesses go through a model of the 16 KB, 2-way set-associative XIP
cache with 8-byte lines (DS 2.6.3). A hit costs nothing extra; a miss costs one quad-SPI burst of
`28 × SSI.BAUDR + 4` clk_sys cycles (64 cycles with the SDK's BAUDR = 2 after boot2). The
uncached aliases (`0x12…`, `0x13…`) always pay the miss cost, `0x11…` does not allocate, and
XIP_CTRL.EN = 0 bypasses the cache. An instruction fetch that misses stalls the core **before**
the instruction executes, so its side effects are not visible early. CTR_HIT and CTR_ACC count
exactly as the model behaves.

## 2.3 Timing model

The whole chip advances in lock-step on `clk_sys`. One call to the internal function
`rp2040_run()` executes the following sequence per cycle:

1. Core 0 cycle: SysTick, wake-up check, interrupt entry or one instruction (an instruction
   that takes *n* cycles stalls the core for the next *n − 1* cycles).
2. Core 1 cycle (same).
3. PIO0 then PIO1: each enabled state machine advances its fractional divider and, on a
   divider tick, executes one cycle.
4. DMA: at most one transfer.
5. PWM: each enabled slice advances its divider/counter.
6. Time base: emulated time advances by `1 / f(clk_sys)`. The watchdog tick generator
   (`WATCHDOG.TICK`, clk_ref / CYCLES) clocks the TIMER, the WATCHDOG counter and the SysTick
   reference; if TICK is disabled or clk_ref stops, they stop too.
7. Slow peripherals, each against its own clock: UART and SPI bit timing (clk_peri), I2C
   (clk_sys counts), ADC conversions (clk_adc), RTC seconds (clk_rtc), the USB host (12 Mbit/s
   bus and 1 ms frames).
8. Deferred updates: GPIO resolution (Section 8.8) and interrupt line evaluation run only if
   some block marked them dirty during the cycle; then the input synchroniser history shifts.

### 2.3.1 Clock frequency

`f(clk_sys)` is derived from the CLOCKS, PLL_SYS and PLL_USB registers each time they are
written (Section 8.3). At reset the system runs from the ring oscillator (modelled as
6.5 MHz). After the SDK's `clocks_init()` it is 125 MHz, exactly as on hardware, so the number
of instructions executed per microsecond matches real silicon.

### 2.3.2 Idle fast-forward

When both cores are asleep (WFI/WFE with no pending wake-up, or core 1 parked in the ROM),
no PIO state machine is enabled, no DMA channel is busy, no PWM slice is running, the
watchdog is disabled and no UART, SPI, I2C or ADC activity is pending, nothing can change
until the next scheduled event: a TIMER alarm, an armed RTC alarm second, or the next USB
frame / host transaction. The emulator then advances time directly to just before that event. `sleep_ms()` therefore costs
almost no host time. The result is indistinguishable from stepping every cycle.

### 2.3.3 CPU-only fast loop

Most of the time only the cores are doing anything: no PIO state machine is running, no DMA
channel is busy, the UART is between bit edges, and so on. Stepping every block on every
cycle then costs host time and changes nothing. Before each cycle the main loop asks every
block whether its per-cycle step would be a no-op, and until when:

| Block | Condition for skipping it | Next time it must run |
|---|---|---|
| PIO | Block disabled, or every enabled SM *frozen*: stalled with no delay pending, on an instruction already retried with no register access since | Never (a stalled instruction can only resolve through an outside change); clock dividers advanced in closed form, `acc = (acc + 256·n) mod div` |
| DMA, PWM | No channel busy, no slice enabled | — |
| UART | Same gate as `periph_step()`, refined per sub-step: transmitter, terminal and receiver | Next TX bit edge, terminal bit edge, RX sample point or RX timeout |
| SPI, I2C, ADC, RTC, USB | Idle, or busy with a timed operation | End of the current frame / byte / conversion / second / USB frame |
| Timer, watchdog, SysTick ref | — | Next 1 µs tick |
| GPIO | No pending update; input synchronisers settled | — |
| Parked core | Off, locked up, in the ROM wait loop with an empty FIFO, or asleep with no wake-up | — |

The cores then run alone up to the earliest of those times. `cycles` and the time base advance
on every cycle exactly as before, so a register that reads them sees the same value. The loop
stops in the cycle in which a core

* accesses a peripheral, XIP/SSI control, PPB or SIO register (pure reads of the TIMER and
  of SIO other than the inter-core FIFO are exempt, because they cannot change any other
  block),
* executes SEV, WFI or WFE, locks up, or stops the emulator.

The rest of that cycle runs through the normal lock-step body (PIO, DMA, PWM, time base,
slow peripherals, GPIO, interrupts), in the same order. When core 1 is parked and core 0
ends the loop, core 1 still takes its slot in that cycle, because core 0 may just have woken
it. The result is **identical cycle for cycle** to stepping every block on every cycle. The
`--lockstep` option turns the fast loop off. `tests/equiv.sh` runs every test firmware both
ways and compares four things: the console output, a hash of the final machine state, a hash
of the cycle number and address of **every executed instruction**, and the complete 30-pin
GPIO waveform (Section 10.5).

## 2.4 Reset and boot

`rp2040_reset(power_on)` resets every block to its datasheet reset value. SRAM is cleared on a
power-on reset and preserved on a watchdog or `SYSRESETREQ` reset; watchdog scratch registers
and `REASON` survive a watchdog reset. Both cores then enter the boot ROM (Chapter 4).

| Reset source | Effect |
|---|---|
| Power-on (emulator start) | Full reset, SRAM cleared |
| Watchdog timeout / `CTRL.TRIGGER` | Chip reset, `REASON` set, scratch preserved, SRAM preserved |
| `AIRCR.SYSRESETREQ` | Chip reset |
| `PSM.FRCE_OFF.PROC1` | Core 1 held off; on release it re-enters the ROM |
| `RESETS.RESET` bit set | The corresponding block returns to reset values |

With `--no-reboot`, a watchdog or `SYSRESETREQ` reset stops the emulator instead.

## 2.5 Interrupt routing (DS 2.3.2)

Each core has its own NVIC; all 26 interrupt lines are wired to both cores, except the SIO
FIFO interrupts (one per core) and the IO_BANK0 interrupt (each core has its own enable set).

| IRQ | Source | | IRQ | Source |
|---|---|---|---|---|
| 0–3 | TIMER_IRQ_0..3 | | 15 | SIO_IRQ_PROC0 (core 0 only) |
| 4 | PWM_IRQ_WRAP | | 16 | SIO_IRQ_PROC1 (core 1 only) |
| 5 | USBCTRL_IRQ (never asserted) | | 17 | CLOCKS_IRQ (never asserted) |
| 6 | XIP_IRQ (never asserted) | | 18–19 | SPI0, SPI1 (never asserted) |
| 7–8 | PIO0_IRQ_0, PIO0_IRQ_1 | | 20–21 | UART0, UART1 |
| 9–10 | PIO1_IRQ_0, PIO1_IRQ_1 | | 22 | ADC_IRQ_FIFO (never asserted) |
| 11–12 | DMA_IRQ_0, DMA_IRQ_1 | | 23–24 | I2C0, I2C1 (never asserted) |
| 13 | IO_IRQ_BANK0 (per-core enables) | | 25 | RTC_IRQ (never asserted) |
| 14 | IO_IRQ_QSPI (never asserted) | | | |

All lines are level-sensitive. While a line is high and its exception is not active, the
NVIC holds it pending; on exception return a line that is still high becomes pending again
(ARMv6-M ARM B3.4).
