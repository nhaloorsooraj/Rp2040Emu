# Chapter 6 — Programmable I/O (PIO)

Implementation: `src/pio.c`. Reference: DS chapter 3. Base addresses: PIO0 `0x50200000`,
PIO1 `0x50300000`.

## 6.1 Overview

Each PIO block contains:

- a 32 × 16-bit instruction memory shared by its four state machines;
- four state machines (SM0–SM3), each with PC, X, Y, ISR, OSR, shift counters, a delay
  counter, a 16.8 fractional clock divider, a 4-deep TX FIFO and a 4-deep RX FIFO (joinable
  into one 8-deep FIFO);
- eight IRQ flags shared by the four state machines, four of which can raise system
  interrupts;
- one set of 32 output-level latches and 32 output-enable latches, routed to any GPIO whose
  `FUNCSEL` selects this PIO block (Section 8.8).

## 6.2 State machine execution

Every `clk_sys` cycle each *enabled* state machine (CTRL.SM_ENABLE) adds 256 to its divider
accumulator; when the accumulator reaches `INT·256 + FRAC` the machine executes one PIO cycle and
the divisor is subtracted (fractional division with the same average rate and jitter pattern as
the hardware, DS 3.5.5). `INT = 0` means 65536. State machines are processed SM0 → SM3 so that,
when two machines write the same pin in the same cycle, the higher-numbered one wins (DS 3.5.6).

One PIO cycle:

1. If the delay counter is non-zero, decrement it and stop.
2. Select the instruction: a pending EXEC instruction if any, otherwise `INSTR_MEM[PC]`.
3. Execute it (Section 6.3). If it **stalls**, nothing else happens except side-set, and the same
   instruction is retried next cycle.
4. Apply side-set (it is asserted on the first cycle of the instruction even if it stalls,
   DS 3.5.1).
5. Load the delay counter from the delay field (ignored for an instruction that performed
   `OUT EXEC` / `MOV EXEC`).
6. Advance the PC unless the instruction jumped or was itself an EXEC'd instruction: if
   `PC = WRAP_TOP` then `PC ← WRAP_BOTTOM`, else `PC ← PC + 1` modulo 32.

### 6.2.1 Delay / side-set field

Bits [12:8] hold `SIDESET_COUNT` side-set bits (MSB first) followed by delay bits. With
`EXECCTRL.SIDE_EN` = 1 the most significant side-set bit is an enable flag and only
`SIDESET_COUNT − 1` data bits follow. `EXECCTRL.SIDE_PINDIR` = 1 sends side-set data to the pin
direction latches instead of the output latches.

## 6.3 Instruction set

| Opcode [15:13] | Instruction | Behaviour | Stalls when |
|---|---|---|---|
| `000` | `JMP cond, addr` | cond: always, `!X`, `X--`, `!Y`, `Y--`, `X!=Y`, `PIN` (EXECCTRL.JMP_PIN), `!OSRE` (OSR count < pull threshold). `X--`/`Y--` test the old value then decrement | — |
| `001` | `WAIT pol, src, idx` | src: `GPIO` absolute pin, `PIN` relative to IN_BASE, `IRQ` flag (pol = 1 clears the flag when matched; bit 4 of idx selects relative numbering) | condition false |
| `010` | `IN src, n` | src: PINS (rotated by IN_BASE), X, Y, NULL, ISR, OSR. Shifts *n* bits (0 = 32) into ISR left or right (SHIFTCTRL.IN_SHIFTDIR), count saturates at 32. Autopush when count ≥ PUSH_THRESH | autopush pending and RX FIFO full |
| `011` | `OUT dst, n` | Shifts *n* bits out of OSR (OUT_SHIFTDIR). dst: PINS, X, Y, NULL, PINDIRS, PC, ISR (sets ISR count to *n*), EXEC. Autopull when count ≥ PULL_THRESH: before the shift (stall if TX empty) and in the background after the shift | autopull needed and TX FIFO empty |
| `100`, bit 7 = 0 | `PUSH iffull, block` | ISR → RX FIFO, ISR ← 0, count ← 0. `iffull`: no-op unless count ≥ threshold. Non-blocking push to a full FIFO drops the data and still clears ISR | `block` and RX FIFO full (sets FDEBUG.RXSTALL) |
| `100`, bit 7 = 1 | `PULL ifempty, block` | TX FIFO → OSR, count ← 0. `ifempty`: no-op unless count ≥ threshold. With autopull enabled, PULL is a no-op if OSR is not empty. Non-blocking pull from an empty FIFO copies X to OSR | `block` and TX FIFO empty (sets FDEBUG.TXSTALL) |
| `101` | `MOV dst, op src` | src: PINS, X, Y, NULL, STATUS, ISR, OSR. op: none, invert (`~`), bit-reverse (`::`). dst: PINS, X, Y, EXEC, PC, ISR (count ← 0), OSR (count ← 0). STATUS = all ones if the selected FIFO level < STATUS_N, else 0 | — |
| `110` | `IRQ set/wait/clear idx` | Sets or clears flag *idx* (relative numbering with bit 4). `wait`: after setting, stall until the flag is cleared (by the CPU or another state machine) | `wait` and flag still set |
| `111` | `SET dst, data` | dst: PINS (SET_BASE/SET_COUNT), X, Y (5-bit, upper bits cleared), PINDIRS | — |

Pin groups wrap modulo 32: pin `(BASE + i) mod 32` receives bit *i*.

## 6.4 Register map

| Offset | Name | Access | Notes |
|---|---|---|---|
| `0x000` | CTRL | R/W | SM_ENABLE [3:0]; SM_RESTART [7:4] (SC) clears ISR/OSR counters, delay, stall and pending EXEC; CLKDIV_RESTART [11:8] (SC) resets the divider phase |
| `0x004` | FSTAT | RO | RXFULL, RXEMPTY, TXFULL, TXEMPTY |
| `0x008` | FDEBUG | W1C | RXSTALL, RXUNDER, TXOVER, TXSTALL |
| `0x00C` | FLEVEL | RO | TX and RX levels per state machine |
| `0x010`–`0x01C` | TXF0–3 | WO | Write to a full FIFO sets TXOVER and is dropped |
| `0x020`–`0x02C` | RXF0–3 | RO | Read from an empty FIFO sets RXUNDER and returns 0 |
| `0x030` | IRQ | W1C | The 8 IRQ flags |
| `0x034` | IRQ_FORCE | WO | Sets flags |
| `0x038` | INPUT_SYNC_BYPASS | R/W | Per-pin bypass of the 2-flop input synchroniser |
| `0x03C` | DBG_PADOUT | RO | Output latches |
| `0x040` | DBG_PADOE | RO | Output-enable latches |
| `0x044` | DBG_CFGINFO | RO | `0x00200404`: 32 instructions, 4 SMs, FIFO depth 4 |
| `0x048`–`0x0C4` | INSTR_MEM0–31 | WO | |
| `0x0C8 + 0x18·n` | SMn_CLKDIV | R/W | INT [31:16], FRAC [15:8] |
| `0x0CC + 0x18·n` | SMn_EXECCTRL | R/W | EXEC_STALLED (RO), SIDE_EN, SIDE_PINDIR, JMP_PIN, OUT_EN_SEL, INLINE_OUT_EN, OUT_STICKY, WRAP_TOP, WRAP_BOTTOM, STATUS_SEL, STATUS_N |
| `0x0D0 + 0x18·n` | SMn_SHIFTCTRL | R/W | FJOIN_RX, FJOIN_TX (changing either flushes both FIFOs), PULL_THRESH, PUSH_THRESH, OUT/IN_SHIFTDIR, AUTOPULL, AUTOPUSH |
| `0x0D4 + 0x18·n` | SMn_ADDR | RO | Current PC |
| `0x0D8 + 0x18·n` | SMn_INSTR | R/W | Read: current instruction. Write: execute immediately (also when the SM is disabled); if it stalls it is latched and EXEC_STALLED reads 1 |
| `0x0DC + 0x18·n` | SMn_PINCTRL | R/W | SIDESET_COUNT, SET_COUNT, OUT_COUNT, IN_BASE, SIDESET_BASE, SET_BASE, OUT_BASE |
| `0x128` | INTR | RO | SMn_RXNEMPTY [3:0], SMn_TXNFULL [7:4], SM0–3 IRQ flags [11:8] |
| `0x12C`/`0x130`/`0x134` | IRQ0_INTE / INTF / INTS | R/W / R/W / RO | System interrupt PIOx_IRQ_0 |
| `0x138`/`0x13C`/`0x140` | IRQ1_INTE / INTF / INTS | | System interrupt PIOx_IRQ_1 |


## 6.5 DMA requests

DREQ numbers (DS 2.5.3.1): PIO0 TX0–3 = 0–3, PIO0 RX0–3 = 4–7, PIO1 TX0–3 = 8–11,
PIO1 RX0–3 = 12–15. A TX DREQ is asserted while the TX FIFO is not full; an RX DREQ while the
RX FIFO is not empty. The DMA checks the DREQ immediately before each transfer (Chapter 7).

## 6.6 Deviations

| Item | Silicon | Emulator |
|---|---|---|
| Input synchroniser | 2-cycle synchroniser unless INPUT_SYNC_BYPASS | Same |
| `OUT_STICKY`, `INLINE_OUT_EN`, `OUT_EN_SEL` | Supported | Same (sticky values re-asserted every cycle) |
| EXEC via OUT / MOV / SMn_INSTR | Injected instruction runs next cycle, delay ignored for OUT/MOV EXEC | Same |
| Pin output timing | Pad changes one cycle after the instruction | Same cycle (**deviation**) |
| `MOV PINS` / `OUT PINS` with `OUT_COUNT = 0` | No pins written | Same |

## 6.7 Verification

`tests/firmware/selftest.pio` exercises: blocking PULL/PUSH, `MOV ~`, `JMP !X`/`Y--`/`!OSRE`,
`OUT` right shift, SET pins with delays and a fractional clock divider (edge count checked via a
GPIO interrupt), `IN PINS` with autopush, `IRQ WAIT` with a CPU interrupt handler that clears the
flag, side-set with the optional enable bit, `pio_sm_exec()` of SET/MOV/PUSH, and DMA feeding a
state machine in both directions. `tests/firmware/ws2812.pio` (the standard WS2812 program) is
checked at waveform level: the VCD trace is decoded back into the transmitted colours, and high
times of 0.375 µs ('0') and 0.75 µs ('1') at a 1.25 µs bit period match the program exactly.
