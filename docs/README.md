# RP2040-EMU Documentation

## Reference manual

| Chapter | Title |
|---|---|
| [1](manual/01-overview.md) | Overview — features, implementation status, architecture, conventions |
| [2](manual/02-system.md) | System Description — address map, bus fabric, timing model, reset and boot, interrupt routing |
| [3](manual/03-processor.md) | Processor Subsystem — Cortex-M0+ cores, instruction set and cycle counts, exceptions, NVIC, SysTick |
| [4](manual/04-bootrom.md) | Boot ROM — HLE ROM layout, ROM functions, soft-float tables, boot sequence, core 1 launch |
| [5](manual/05-sio.md) | Single-cycle IO — FIFOs, spinlocks, divider, interpolators |
| [6](manual/06-pio.md) | Programmable I/O — state machine execution, instruction set, registers, DREQ |
| [7](manual/07-dma.md) | DMA Controller |
| [8](manual/08-peripherals.md) | Peripherals — RESETS, PSM, CLOCKS, oscillators, PLLs, WATCHDOG, TIMER, UART, GPIO, PWM, SSI/flash, SPI, I2C, ADC, RTC, USB |
| [9](manual/09-host-interface.md) | Host Interface — building, command line, loaders, VCD, embedding API |
| [10](manual/10-verification.md) | Verification — test firmware, results, performance |
| [11](manual/11-limitations.md) | Known Limitations and Roadmap |

## Sources

[sources/SOURCES.md](sources/SOURCES.md) lists every datasheet, architecture manual, standard
and software project used, with links, and what each was used for.
