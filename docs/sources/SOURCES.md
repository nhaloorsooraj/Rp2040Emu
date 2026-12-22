# Sources and References

Every technical source used to design and verify RP2040-EMU. No code was copied from any
emulator. The emulator's behaviour was derived from the documents in sections 1–3; the
software in section 4 was used to build test firmware and to cross-check register-level
behaviour that firmware depends on.

Short tags (e.g. **[DS]**) are used throughout the reference manual and the source comments.

## 1. Raspberry Pi RP2040 and Pico

| Tag | Document | Used for | Link |
|---|---|---|---|
| **[DS]** | *RP2040 Datasheet* — Raspberry Pi Ltd | Everything: address map, bus fabric and atomic aliases (2.1), SIO (2.3.1), interrupts (2.3.2), DMA (2.5), boot ROM layout, function codes and core 1 launch (2.8), PSM / RESETS / CLOCKS / XOSC / ROSC / PLL (2.13–2.18), GPIO (2.19), PIO (chapter 3), USB (4.1), UART (4.2), I2C (4.3), SPI (4.4), PWM (4.5), TIMER (4.6), WATCHDOG (4.7), RTC (4.8), ADC (4.9), SSI (4.10), XIP cache and streaming (2.6.3), errata (RP2040-E1, E5, E15) | https://datasheets.raspberrypi.com/rp2040/rp2040-datasheet.pdf |
| **[PICO]** | *Raspberry Pi Pico Datasheet* | Board-level facts: 12 MHz crystal, 2 MB W25Q16JV flash, LED on GPIO 25, UART0 on GPIO 0/1 | https://datasheets.raspberrypi.com/pico/pico-datasheet.pdf |
| **[HWD]** | *Hardware design with RP2040* | Flash and crystal connection, QSPI chip select | https://datasheets.raspberrypi.com/rp2040/hardware-design-with-rp2040.pdf |
| **[CSDK]** | *Raspberry Pi Pico-series C/C++ SDK* (book) | How the SDK uses PIO, multicore, DMA and boot ROM services; `pioasm` | https://datasheets.raspberrypi.com/pico/raspberry-pi-pico-c-sdk.pdf |
| **[DOC]** | Raspberry Pi microcontroller documentation portal | Index of the above | https://www.raspberrypi.com/documentation/microcontrollers/ |

## 2. Arm architecture

| Tag | Document | Used for | Link |
|---|---|---|---|
| **[ARMv6-M]** | *ARMv6-M Architecture Reference Manual* (ARM DDI 0419) | Thumb instruction encodings and pseudocode (A5, A6), exception model, stacking, EXC_RETURN, priorities (B1), system control space, NVIC, SysTick (B3), MRS/MSR special registers | https://developer.arm.com/documentation/ddi0419/latest |
| **[M0+TRM]** | *Cortex-M0+ Technical Reference Manual* (ARM DDI 0484) | Instruction cycle timings, interrupt latency, CPUID value, implementation options | https://developer.arm.com/documentation/ddi0484/latest |
| **[M0+GUG]** | *Cortex-M0+ Devices Generic User Guide* (ARM DUI 0662) | Programmer's view of NVIC, SCB, SysTick registers; WFE/SEV semantics | https://developer.arm.com/documentation/dui0662/latest |
| **[PL011]** | *PrimeCell UART (PL011) Technical Reference Manual* (ARM DDI 0183) | UART register map, flags, baud divisor latching on LCR_H, frame format, FIFO trigger and edge-type TX interrupt, error flags, identification registers | https://developer.arm.com/documentation/ddi0183/latest |
| **[PL022]** | *PrimeCell Synchronous Serial Port (PL022) Technical Reference Manual* (ARM DDI 0194) | SPI register map, Motorola SPO/SPH timing, SSPFSSOUT pulsing, TI format, FIFO interrupts, identification registers | https://developer.arm.com/documentation/ddi0194/latest |
| **[DWI2C]** | *DesignWare DW_apb_i2c Databook* (Synopsys), as summarised in [DS] 4.3 | SCL high/low count formula, TX_EMPTY_CTRL, abort sources and TX FIFO flush, clear-on-read registers | [DS] chapter 4.3 |
| **[USB2]** | *Universal Serial Bus Specification, Revision 2.0* — USB-IF | Transactions and handshakes, data toggles, control transfer stages, enumeration timing (100 ms debounce, 10 ms reset, 2 ms SET_ADDRESS recovery), standard requests and descriptors | https://www.usb.org/document-library/usb-20-specification |
| **[CDC]** | *USB Class Definitions for Communications Devices 1.2* and *PSTN subclass 1.2* — USB-IF | CDC-ACM interface layout, SET_LINE_CODING, SET_CONTROL_LINE_STATE (DTR) | https://www.usb.org/document-library/class-definitions-communication-devices-12 |
| **[24C02]** | *Microchip 24AA02/24LC02B serial EEPROM datasheet* | I2C EEPROM device model: word pointer, 8-byte page write | https://www.microchip.com/en-us/product/24LC02B |
| **[25LC512]** | *Microchip 25AA512/25LC512 SPI EEPROM datasheet* | SPI EEPROM device model: instruction set, 16-bit address, 128-byte page, WEL behaviour | https://www.microchip.com/en-us/product/25LC512 |
| **[AAELF]** | *ELF for the Arm Architecture* (Arm ABI, `aaelf32`) | ELF header fields, `EM_ARM` = 40, program headers | https://github.com/ARM-software/abi-aa |
| **[AAPCS]** | *Procedure Call Standard for the Arm Architecture* (`aapcs32`) | Register usage of soft-float / soft-double ROM functions (r0–r3, 64-bit values in register pairs) | https://github.com/ARM-software/abi-aa |

## 3. Formats and other standards

| Tag | Document | Used for | Link |
|---|---|---|---|
| **[UF2]** | *USB Flashing Format (UF2)* — Microsoft | Block layout, magic numbers, flags, family ID | https://github.com/microsoft/uf2 |
| **[VCD]** | IEEE Std 1364-2005 (Verilog HDL), section 18 "Value change dump (VCD) files" | Waveform file format written by `--vcd` | https://standards.ieee.org/ieee/1364/3641/ |
| **[ELF]** | *System V ABI / Tool Interface Standard ELF specification* | Generic ELF32 layout | https://refspecs.linuxfoundation.org/elf/elf.pdf |
| **[W25Q]** | *Winbond W25Q16JV datasheet* | Serial NOR command set (status registers, JEDEC ID `EF 40 15`, unique ID, program, erase) | https://www.winbond.com/ (product W25Q16JV) |
| **[IEEE754]** | IEEE Std 754 floating-point arithmetic | Soft-float behaviour of the ROM tables | https://standards.ieee.org/ieee/754/6210/ |

## 4. Related work (not used as a source of code)

| Project | Note | Link |
|---|---|---|
| rp2040js | RP2040 emulator in TypeScript by Uri Shaked (Wokwi) | https://github.com/wokwi/rp2040js |
