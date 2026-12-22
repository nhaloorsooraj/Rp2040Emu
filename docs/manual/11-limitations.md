# Chapter 11 — Known Limitations and Roadmap

Revision 0.2 models every block of the RP2040. What follows is the complete list of the places where
the emulator is known to behave differently from silicon. Each item is something that correct
firmware is unlikely to notice, but it is listed so that results can be judged honestly.

## 11.1 Summary of deviations

| Area | Deviation | Section |
|---|---|---|
| Boot ROM | Behavioural (HLE), not the Raspberry Pi ROM image: no USB mass-storage / PICOBOOT boot mode; soft-float transcendental results are correctly rounded rather than bit-identical to the ROM | 4 |
| Processor | No debug (SWD/DAP, halting, DWT, BPU); late-arrival preemption not modelled (the later exception is taken right after entry) | 3 |
| Bus | No arbitration between the two cores and the DMA (no SRAM bank or APB conflicts); APB accesses complete in one cycle (silicon adds bridge wait states); peripherals held in reset still respond | 2.2, 8.1 |
| XIP | Cache-miss cost is a fixed burst estimate (`28 × BAUDR + 4` cycles); writes into the cached flash window are ignored; XIP reads bypass the SSI command model | 2.2.3, 8.11 |
| SIO divider | During the 8 busy cycles QUOTIENT/REMAINDER already hold the final result | 5.3 |
| PIO | Pad outputs change in the same cycle as the instruction (one cycle early) | 6.6 |
| DMA | One complete transfer per cycle across all channels (no read/write pipelining); XIP SSI DREQs never assert | 7.4 |
| UART | One sample at each bit centre (no 16× oversampling / majority vote); IrDA SIR not modelled | 8.7 |
| SPI | Slave mode does not clock frames; Microwire format clocked as Motorola mode 0 | 8.12 |
| I2C | Master only; no general call, START byte, 10-bit or high-speed addressing; targets never stretch the clock; SDA/SCL waveforms not drawn | 8.13 |
| ADC | Ideal converter: no noise, INL/DNL or RP2040-E11 ENOB loss | 8.14 |
| USB | Device mode only, full speed; no host mode, isochronous scheduling, suspend/resume sequences or line-level signalling; the virtual host bridges one CDC-ACM function and polls it once per frame | 8.16 |
| Clocks | Oscillators and PLLs start and lock instantly; ROSC fixed at 6.5 MHz with no jitter; FC0 measures instantly; DORMANT mode not modelled | 8.3, 8.4 |
| GPIO | Drive strength, slew rate and Schmitt trigger have no electrical effect; dormant-wake not modelled; QSPI pins only implement the CS override | 8.8 |
| Speed | Exact timing is always kept, but real-time speed depends on the host. CPU-bound and polling code run faster than 125 MHz on a typical x86-64 core. While a PIO state machine is executing (not stalled), DMA is busy or a PWM slice is enabled, every block is stepped every cycle, at about 60 MHz. With `--realtime`, emulated time then falls behind the wall clock until that activity stops | 2.3.3, 10.4 |

## 11.2 Bugs found and fixed in revision 0.2

The completeness audit for revision 0.2 found these silent deviations in revision 0.1, all now
corrected and covered by tests:

- Interpolator shift was a rotate instead of a logical shift; FORCE_MSB replaced bits 31:28 of
  the result and leaked into the POP write-back; BLEND lane 0 added BASE0.
- The non-striped SRAM alias (`0x21…`) showed the striped layout.
- The 1 µs tick ignored WATCHDOG.TICK and clk_ref; a stopped tick generator spun the timer.
- An XIP instruction fetch stall was charged after the instruction's side effects.
- UART transmit was instantaneous and independent of pin routing; TX interrupts fired on enable.
- PWM CC/TOP were not double-buffered; PH_ADV/PH_RET bits read back instead of self-clearing.
- The DMA pacing timer was advanced per DREQ check instead of per cycle (shared static state);
  CTRL error bits only cleared through CTRL_TRIG.
- GPIO STATUS reported post-override values in the "from peripheral" fields; IRQOVER force low /
  high were ignored.
- PIO OUT EXEC / MOV EXEC honoured the delay field and advanced the PC.
- SYSCFG NMI masks were not routed.

## 11.3 Revision 0.3: real-time speed

The CPU-only fast loop (Section 2.3.3) is new in this revision. So are the fast instruction fetch
(a power-of-two flash mask and a direct path into striped SRAM), the XIP cache "same line"
shortcut, event-driven UART timing and frozen-PIO detection. Together they make the emulator
about 3.5 times faster with no change in behaviour: `tests/equiv.sh` proves every instruction
executes in the same cycle as in `--lockstep` mode. `--realtime` now tracks the wall clock to
within a fraction of a millisecond. `--flash-size` must be a power of two, as real flash chips
are.

## 11.4 Roadmap

1. **GDB remote serial protocol** stub (breakpoints, single step, memory access) for debugging
   firmware with `arm-none-eabi-gdb` or VS Code.
2. **Genuine boot ROM option**: load the ROM image built from `pico-bootrom-rp2040`, running the
   real boot2 path through the SSI model.
3. **Bus arbitration**: per-bank SRAM contention and APB bridge wait states.
4. **PIO output timing**: the one-cycle pad delay.
5. **More device models**: SD card on SPI, SSD1306 display, BME280 sensor; I2C pin-level waveforms
   and clock stretching; SPI and I2C slave mode.
6. **Performance**: event-driven PWM counters and DMA pacing, and a decoded-instruction cache,
   so that PWM- and DMA-heavy firmware also runs at real time.
7. A small **GUI** (LEDs, buttons, logic-analyser view) on top of the embedding API.
