# Chapter 5 — Single-cycle IO (SIO)

Implementation: `src/sio.c`. Reference: DS 2.3.1. Base address `0xD0000000`.
The SIO has no atomic aliases. Accesses are performed with the identity of the issuing
core, so `CPUID`, the FIFO registers, the divider and the interpolators are per-core.

## 5.1 Register summary

| Offset | Name | Access | Implementation |
|---|---|---|---|
| `0x000` | CPUID | RO | 0 on core 0, 1 on core 1 |
| `0x004` | GPIO_IN | RO | Resolved input value of GPIO 0–29 (Section 8.8) |
| `0x008` | GPIO_HI_IN | RO | `0x3E` (QSPI CS and data lines idle high) |
| `0x010`–`0x01C` | GPIO_OUT, _SET, _CLR, _XOR | R/W | Shared by both cores |
| `0x020`–`0x02C` | GPIO_OE, _SET, _CLR, _XOR | R/W | Shared by both cores |
| `0x030`–`0x04C` | GPIO_HI_OUT/OE and aliases | R/W | Stored only |
| `0x050` | FIFO_ST | R/W | VLD, RDY, WOF, ROE; any write clears WOF and ROE |
| `0x054` | FIFO_WR | WO | Push to the other core's FIFO; overflow sets WOF and drops |
| `0x058` | FIFO_RD | RO | Pop own FIFO; underflow sets ROE and returns 0 |
| `0x05C` | SPINLOCK_ST | RO | Bitmap of claimed locks |
| `0x060` | DIV_UDIVIDEND | R/W | Write starts an unsigned divide |
| `0x064` | DIV_UDIVISOR | R/W | Write starts an unsigned divide |
| `0x068` | DIV_SDIVIDEND | R/W | Write starts a signed divide |
| `0x06C` | DIV_SDIVISOR | R/W | Write starts a signed divide |
| `0x070` | DIV_QUOTIENT | R/W | Reading clears DIRTY |
| `0x074` | DIV_REMAINDER | R/W | |
| `0x078` | DIV_CSR | RO | READY (always 1), DIRTY |
| `0x080`–`0x0BC` | INTERP0_* | | Section 5.4 |
| `0x0C0`–`0x0FC` | INTERP1_* | | Section 5.4 |
| `0x100`–`0x17C` | SPINLOCK0–31 | R/W | Read claims (returns `1 << n` or 0), any write releases |

## 5.2 Inter-processor FIFOs

Two 32-bit × 8 FIFOs: core 0 → core 1 and core 1 → core 0. `SIO_IRQ_PROCn` is asserted
while core *n*'s inbound FIFO is not empty, or WOF/ROE is set. The SDK pairs FIFO writes with
`SEV` and reads with `WFE`; the event mechanism is described in Section 3.6.

## 5.3 Hardware divider

Writing a dividend or divisor starts an 8-cycle division: CSR.READY reads 0 until 8 clk_sys
cycles after the write, as on silicon. (QUOTIENT/REMAINDER already hold the final values during
those cycles, where silicon would show intermediate state — only code that ignores READY can
tell.) Division by zero follows the datasheet: unsigned → quotient `0xFFFFFFFF`,
remainder = dividend; signed → quotient `+1` for a negative dividend and `−1` otherwise,
remainder = dividend. `INT32_MIN / −1` gives quotient `INT32_MIN`, remainder 0.
DIRTY is set by any operand or result write and cleared by reading QUOTIENT, so the SDK's
divider save/restore in interrupt handlers works as on hardware.

## 5.4 Interpolators

Each core has INTERP0 and INTERP1 with ACCUM0/1, BASE0/1/2, CTRL_LANE0/1, POPn, PEEKn,
ACCUMn_ADD and BASE_1AND0.

Per lane: input selection (`CROSS_INPUT`), logical right shift by `SHIFT`, mask
`MASK_LSB..MASK_MSB`, optional sign extension (`SIGNED`), `ADD_RAW`, `CROSS_RESULT` write-back on
POP. `FORCE_MSB` is ORed into bits 29:28 of the value the bus sees only; the write-back path is
unaffected. BLEND (INTERP0): lane 1 = BASE0 + (BASE1 − BASE0) × α / 256 with α the 8 LSBs of lane
1's shift-and-mask (signed per lane 1 SIGNED), lane 0 = α without BASE0, FULL = BASE2 + lane 0.
CLAMP (INTERP1): lane 0 clamped to BASE0..BASE1. CTRL_LANE0 reports OVERF0/OVERF1/OVERF (bits
masked off above MASK_MSB after the shift), and reading ACCUMn_ADD returns the lane's raw
shift-and-mask value.
