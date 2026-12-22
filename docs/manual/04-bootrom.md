# Chapter 4 — Boot ROM

Implementation: `src/bootrom.c`. Reference: DS 2.8; pico-sdk `pico_bootrom`.

## 4.1 Approach

The genuine RP2040 boot ROM is copyrighted Raspberry Pi code and is **not** included.
Instead the emulator builds, at start-up, a 16 KB ROM image with the same *public* layout
and services, implemented as **high-level emulation (HLE)**: each ROM function pointer
points into a trap window at `0x3000`–`0x33FF`. When a core fetches an instruction from that
window, the emulator executes the function natively in C, charges an approximate cycle cost
and returns to the address in LR (with full `BX LR` semantics, including EXC_RETURN).

Each trap slot contains the bytes `BKPT #0xBE; BX LR` so that disassemblers show something
meaningful.

## 4.2 ROM header (DS 2.8.3)

| Address | Size | Content |
|---|---|---|
| `0x0000` | 4 | Initial SP: `0x20042000` |
| `0x0004` | 4 | Reset vector → HLE reset trap |
| `0x0008` | 4 | NMI vector → HLE trap (stops the emulator) |
| `0x000C` | 4 | HardFault vector → HLE trap (stops the emulator) |
| `0x0010` | 3 | Magic `'M' 'u' 0x01` |
| `0x0013` | 1 | ROM version `3` (RP2040-B2) |
| `0x0014` | 2 | Pointer to public function table (`0x0100`) |
| `0x0016` | 2 | Pointer to public data table (`0x0200`) |
| `0x0018` | 2 | Pointer to `rom_table_lookup` (trap) |
| `0x03FE` / `0x04FE` | 1 | Size in words of the soft-float / soft-double tables (32) |
| `0x0400` | 128 | Soft-float table (`'SF'`) |
| `0x0500` | 128 | Soft-double table (`'SD'`) |
| `0x0600` | | Copyright string (`'CR'`) |
| `0x0680` | 4 | Git revision (`'GR'`) |
| `0x3000`–`0x33FF` | | HLE trap window |

## 4.3 Public functions

Looked up with `rom_func_lookup(rom_table_code(c1, c2))`.

| Code | Function | HLE behaviour |
|---|---|---|
| `P3` | `popcount32` | `__builtin_popcount` |
| `R3` | `reverse32` | bit reverse |
| `L3` | `clz32` | count leading zeros (32 for 0) |
| `T3` | `ctz32` | count trailing zeros (32 for 0) |
| `MS` / `S4` | `memset` / `memset4` | byte loop through the bus |
| `MC` / `C4` | `memcpy` / `memcpy44` | byte loop through the bus |
| `IF` | `connect_internal_flash` | no-op |
| `EX` | `flash_exit_xip` | no-op |
| `RE` | `flash_range_erase(addr, count, block_size, cmd)` | sets 4 KB sectors covering the range to `0xFF` |
| `RP` | `flash_range_program(addr, data, count)` | ANDs data into the flash array (NOR semantics) |
| `FC` | `flash_flush_cache` | no-op |
| `CX` | `flash_enter_cmd_xip` | no-op |
| `UB` | `reset_usb_boot` | stops the emulator ("would enter BOOTSEL") |
| `WV` | `wait_for_vector` | parks the calling core in the core-1 launch loop |
| `DT` / `DE` | debug trampoline | returns immediately |

## 4.4 Soft-float and soft-double tables

The SDK's `pico_float` and `pico_double` libraries copy these tables and call through them for
every float/double operation. The emulator implements all 32 entries of each table with host
IEEE-754 arithmetic, flushing denormal inputs and results to zero as the ROM does.

| Offset | Float entry | Double entry | Registers |
|---|---|---|---|
| `0x00`–`0x0C` | fadd, fsub, fmul, fdiv | dadd, dsub, dmul, ddiv | in r0,r1 / r0:r1,r2:r3 |
| `0x10`, `0x54` | fcmp (−1/0/1) | dcmp | |
| `0x14` | fcmp, result in APSR flags | dcmp, flags | |
| `0x18` | fsqrt | dsqrt | |
| `0x1C`–`0x28` | float2int, float2fix, float2uint, float2ufix | double… | round toward −∞, saturating |
| `0x2C`–`0x38` | int2float, fix2float, uint2float, ufix2float | …2double | |
| `0x3C`–`0x44` | fcos, fsin, ftan | dcos, dsin, dtan | |
| `0x48` | fsincos (sin r0, cos r1) | dsincos (sin r0:r1, cos r2:r3) | |
| `0x4C`, `0x50` | fexp, fln | dexp, dln | |
| `0x58` | fatan2(y, x) | datan2 | |
| `0x5C`–`0x68` | int64/fix64/uint64/ufix64 → float | → double | |
| `0x6C`–`0x78` | float → int64/fix64/uint64/ufix64 | double → … | |
| `0x7C` | float2double | double2float | |

**Deviation:** results are correctly rounded IEEE results from the host library. The real
ROM's transcendental functions have slightly different last-bit accuracy.

## 4.5 Boot sequence

On every reset the emulator performs, per core, what the ROM does (DS 2.8.1):

**Core 0**

1. If `WATCHDOG.SCRATCH4 = 0xB007C0D3` and `SCRATCH5 = SCRATCH7 XOR −0xB007C0D3`, jump to
   `SCRATCH7` with SP = `SCRATCH6` (this is how `watchdog_reboot(pc, sp, ms)` works).
   SCRATCH4 is cleared.
2. Otherwise boot the loaded image through its vector table: VTOR ← table, MSP ← word 0,
   PC ← word 1. The table is selected by the loader (Chapter 9): for flash images at
   `0x10000100` (after the 256-byte boot2) or `0x10000000`; for RAM images at the image start.
3. With no image, stop ("would enter USB BOOTSEL mode").

boot2 is **not executed** at power-on: XIP is always available in the emulator. It is
executed later if firmware calls it (the SDK re-runs its copy of boot2 after every flash
erase/program), which is why the SSI and flash command model exist (Section 8.11).

**Core 1**

Core 1 drains its inbound FIFO, pushes `0` to core 0 (the "ready" signal that
`multicore_reset_core1()` waits for), executes SEV and waits in the launch loop.

## 4.6 Core 1 launch protocol (DS 2.8.2)

While parked, core 1 takes each word from its FIFO and echoes it back to core 0. The sequence
`0, 0, 1, VTOR, SP, ENTRY` launches it: VTOR, MSP and PC are loaded and LR is set to a trap that
returns core 1 to the launch loop if the entry function ever returns. Any mismatch in the first
three words restarts the sequence; a `0` also drains the FIFO. This matches the handshake in
`multicore_launch_core1_raw()`.
