# RP2040-EMU

A from-scratch emulator of the Raspberry Pi **RP2040** (Raspberry Pi Pico) in plain C11.
It runs unmodified Pico SDK firmware (`.uf2`, `.elf`, `.bin`): both Cortex-M0+ cores, both PIO
blocks, DMA, timer, UARTs, GPIO, PWM, the watchdog and flash programming.

```
> rp2040emu tests\prebuilt\hello.uf2
Hello from the emulated RP2040!
float: 6.2832  double: 8.154845
```

## Build

```
cmake -S . -B build
cmake --build build --config Release
ctest --test-dir build -C Release
```


or, with any C compiler: `gcc -std=c11 -O2 -o rp2040emu emulators/pico/*.c -lm`

## Run

```
rp2040emu firmware.uf2                       run until main() returns
rp2040emu -t 5 blink.uf2                     stop after 5 s of emulated time
rp2040emu -r -i shell.uf2                    real time, keyboard -> UART0
rp2040emu --vcd out.vcd --vcd-pins 4 ws.uf2  record GPIO2 for GTKWave / PulseView
rp2040emu --gpio 15=0 button.uf2             hold GPIO15 low (a pressed button)
rp2040emu --flash-file flash.bin app.uf2     keep flash contents between runs
```

`rp2040emu --help` lists every option.

### Speed

The emulator is cycle-exact and, on a typical x86-64 core, faster than a real Pico
(125 MHz) for CPU-bound and polling code. `-r` locks emulated time to the wall clock. While
other blocks are idle, the cores run alone in a fast loop that is proven identical, cycle
for cycle, to stepping every block on every cycle (`--lockstep`, `tests/equiv.sh`). While
a PIO state machine is executing or DMA is busy, every block is stepped every cycle, at
about 60 MHz.

## Test

```
tests/run_tests.sh build/rp2040emu
tests/equiv.sh build/rp2040emu      # fast loop == lock-step, every instruction and pin
```

runs the pre-built SDK test firmware: a 36-check self test (CPU, float, timer, SysTick, GPIO,
multicore, DMA, PWM, interpolator, 8 PIO tests, flash, watchdog reboot), a 26-check peripheral
test (UART timing and errors, ADC, RTC, SPI, I2C, PWM input modes, DMA sniffer and pacing, XIP
streaming, divider timing, NMI, IRQOVER), UART receive over the RX pin, USB CDC serial through
TinyUSB, and a WS2812 PIO waveform check.

## Status

Every block of the chip is modelled: dual Cortex-M0+ with MPU, NVIC, SysTick, memory map with
atomic aliases and XIP cache timing, SIO, PIO ×2, DMA, TIMER, UART ×2 (bit-level on the pins),
SPI ×2, I2C ×2, ADC, RTC, USB device with a virtual PC host (USB serial works), GPIO/pads, PWM,
resets, clocks/PLLs, watchdog, flash. Attachable devices: I2C EEPROM / register file, SPI EEPROM,
ADC voltages. `docs/manual/11-limitations.md` lists every remaining deviation and the roadmap.

The boot ROM is a behavioural re-implementation; no Raspberry Pi ROM code is included.


[!NOTE] Built with Claude Opus 5.5
