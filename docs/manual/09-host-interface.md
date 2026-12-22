# Chapter 9 — Host Interface

## 9.1 Building

The emulator is ISO C11 with no dependencies other than the C library and `libm`.

**Windows (MinGW-w64 or MSVC, with CMake)**

```
cd D:\Rp2040
cmake -B build
cmake --build build --config Release
build\Release\rp2040emu.exe --help        (MSVC)
build\rp2040emu.exe --help                (MinGW / Ninja)
```

**Windows without CMake (MinGW-w64 gcc on the PATH)**

```
gcc -std=c11 -O2 -o rp2040emu.exe src\*.c -lm
```

**Linux / macOS**

```
cmake -B build && cmake --build build
# or simply
cc -std=c11 -O2 -o rp2040emu src/*.c -lm
```

## 9.2 Command line

```
rp2040emu [options] <firmware.uf2 | firmware.elf | firmware.bin>
```

| Option | Effect |
|---|---|
| `-t, --time <sec>` | Stop after `<sec>` seconds of emulated time |
| `-c, --cycles <n>` | Stop after `<n>` `clk_sys` cycles |
| `-r, --realtime` | Lock emulated time to the wall clock. The emulator runs 0.5 ms slices of emulated time, sleeps most of the remaining gap and spins for the rest. On Windows the 1 ms scheduler period is requested. With `--stats` it reports the largest lag behind the wall clock |
| `--lockstep` | Step every block on every cycle (reference mode, about 2.3× slower). The results are identical to the default (Section 2.3.3) |
| `--exec-hash` | Implies `--stats` and also prints a hash of (core, cycle, PC) for every executed instruction, for comparing runs |
| `-i, --interactive` | Forward keystrokes to the USB CDC port once the host has configured one, otherwise to the UART0 host terminal (Enter is sent as CR) |
| `--uart-in <text>` | Queue `<text>` for the UART0 host terminal (`\n`, `\r` escapes); it is sent on the RX pin once the firmware has enabled UART0 RX |
| `--usb-in <text>` | Queue `<text>` for the USB CDC bulk OUT endpoint |
| `--adc <n>=<volts>` | Voltage on ADC input n (0–3 = GPIO26–29); without it the input reads the pad's digital level |
| `--temp <celsius>` | Die temperature for ADC input 4 (default 27) |
| `--i2c <b>:<type>@<addr>` | Attach an I2C target to I2C*b*: `eeprom` (24C02) or `regs` (256-byte register file); up to 4 per bus, e.g. `0:eeprom@0x50` |
| `--spi-mem <b>:<cs>` | Attach a 64 KiB 25xx SPI EEPROM to SPI*b*, selected while GPIO *cs* is low |
| `--gpio <pin>=<0\|1>` | Drive an input pin from outside; repeatable |
| `--vcd <file>` | Record GPIO pad levels to a VCD file (1 ps timescale) |
| `--vcd-pins <hexmask>` | Pins to record (default `3fffffff`) |
| `--flash-size <bytes>` | Flash size (default 2 MB) |
| `--flash-file <file>` | Load the flash array from `<file>` before boot and write it back at exit (persistent filesystems, settings); may be used without an image to boot what is stored |
| `--exit-on <text>` | Stop with status 0 as soon as UART or USB CDC output contains `<text>` |
| `--no-reboot` | Stop instead of rebooting on a watchdog or SYSRESETREQ reset |
| `--trace` | Log faults, breakpoints, core 1 launches, USB enumeration and the final register / USB state to stderr |
| `--stats` | Print emulated time, cycles, instruction counts and effective speed |

### 9.2.1 Exit status

| Status | Meaning |
|---|---|
| 0 | Time/cycle limit reached, `main()` returned, `--exit-on` matched, or `reset_usb_boot()` called |
| 1 | Load error or no bootable image |
| 2 | Command-line error |
| 3 | Core lockup (double fault, invalid EXC_RETURN, …) |
| *n* | `BKPT #0xAB` executed with R0 = *n* |

## 9.3 Image loaders (`src/loader.c`)

| Format | Detection | Loading |
|---|---|---|
| UF2 | Magic `0x0A324655 0x9E5D5157` | Every 512-byte block with the RP2040 family ID (`0xE48BFF56`) or no family ID is written to its target address. Blocks flagged "not main flash" are skipped |
| ELF | `0x7F 'E' 'L' 'F'`, ELFCLASS32, EM_ARM | Every PT_LOAD segment is written at its **physical** (load) address, so initialised data is placed in flash for the C runtime to copy, exactly as on a board |
| BIN | anything else | Written at `0x10000000` |

Images may target flash (`0x10000000`), SRAM, XIP SRAM or USB DPRAM. The boot vector table is
chosen as described in Section 4.5; for RAM-only images without a vector table at the start the
ELF entry point is used.

## 9.4 Waveform capture

`--vcd` writes a Value Change Dump with one 1-bit wire per selected GPIO, named `gpio0` … `gpio29`,
time-stamped in picoseconds of emulated time. Open it with GTKWave or PulseView (which can then
apply protocol decoders such as UART, SPI, I2C or WS281x to PIO output).

## 9.5 Embedding the emulator

All state lives in one `rp2040_t`. A minimal host program:

```c
#include "rp2040.h"

int main(void)
{
    rp2040_t *chip = rp2040_create(2 * 1024 * 1024);
    load_info_t info;
    load_file(chip, "blink.uf2", &info);
    rp2040_reset(chip, true);
    while (!chip->stop) {
        rp2040_run(chip, 125000);                 /* 1 ms at 125 MHz */
        bool led = chip->gpio.level >> 25 & 1;    /* resolved pad level */
        /* ... update a GUI, feed inputs with gpio_drive(chip, pin, level) ... */
    }
    rp2040_destroy(chip);
}
```

Useful entry points: `rp2040_run`, `gpio_drive`, `uart_rx_push`, `rp2040_time_us`,
`bus_read` / `bus_write` (with core = −1 for a debugger view), `cpu_dump`, `pio_disassemble`.
UART output can be redirected per UART through `chip->uart[n].out` (any `FILE *`, or `NULL`).
