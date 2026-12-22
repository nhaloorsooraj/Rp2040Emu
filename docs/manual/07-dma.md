# Chapter 7 — DMA Controller

Implementation: `src/dma.c`. Reference: DS 2.5. Base address `0x50000000`.

## 7.1 Model

- 12 channels. A channel becomes **busy** when triggered while `CTRL.EN` = 1: the transfer
  counter is loaded from the TRANS_COUNT reload value.
- At most **one transfer per `clk_sys` cycle** for the whole controller. Channels with
  `HIGH_PRIORITY` are considered first, then round-robin among the rest.
- A channel transfers only when its DREQ (`TREQ_SEL`) is asserted (Section 7.3). The DREQ is
  sampled immediately before each transfer, so the destination FIFO can never overflow.
- A transfer reads `1 << DATA_SIZE` bytes from READ_ADDR and writes them to WRITE_ADDR in the
  same cycle, through the same bus as the cores (atomic aliases and lane replication apply).
- On completion of the last transfer: `INTR` bit set unless `IRQ_QUIET`, then the channel in
  `CHAIN_TO` is triggered (if different from itself).
- A bus error sets READ_ERROR or WRITE_ERROR (and AHB_ERROR on read), clears EN and stops the
  channel.

## 7.2 Register map

| Offset (channel *n* at `0x40·n`) | Alias 0 | Alias 1 | Alias 2 | Alias 3 |
|---|---|---|---|---|
| `+0x00` | READ_ADDR | CTRL | CTRL | CTRL |
| `+0x04` | WRITE_ADDR | READ_ADDR | TRANS_COUNT | WRITE_ADDR |
| `+0x08` | TRANS_COUNT | WRITE_ADDR | READ_ADDR | TRANS_COUNT |
| `+0x0C` | CTRL_**TRIG** | TRANS_COUNT_**TRIG** | WRITE_ADDR_**TRIG** | READ_ADDR_**TRIG** |

(Aliases 1–3 start at `+0x10`, `+0x20`, `+0x30`.) Writing a trigger register starts the
channel; writing 0 to a non-CTRL trigger register is a null trigger and does not start it.
Reading TRANS_COUNT returns the remaining count.

| Offset | Name | Notes |
|---|---|---|
| `0x400` | INTR | Raw, W1C |
| `0x404`/`0x408`/`0x40C` | INTE0 / INTF0 / INTS0 | INTS0 write clears INTR |
| `0x414`/`0x418`/`0x41C` | INTE1 / INTF1 / INTS1 | |
| `0x420`–`0x42C` | TIMER0–3 | Pacing timers, X [31:16] / Y [15:0] |
| `0x430` | MULTI_CHAN_TRIGGER | Triggers every channel whose bit is set |
| `0x434` | SNIFF_CTRL | EN, DMACH, CALC (0 CRC-32, 2 CRC-16-CCITT, 0xF sum) |
| `0x438` | SNIFF_DATA | |
| `0x444` | CHAN_ABORT | Stops channels immediately |
| `0x448` | N_CHANNELS | 12 |

CTRL fields: EN, HIGH_PRIORITY, DATA_SIZE, INCR_READ, INCR_WRITE, RING_SIZE, RING_SEL,
CHAIN_TO, TREQ_SEL, IRQ_QUIET, BSWAP, SNIFF_EN, BUSY (RO), WRITE_ERROR, READ_ERROR, AHB_ERROR.
Ring wrapping keeps the upper address bits of the incremented address fixed
(`RING_SEL` = 0 read side, 1 write side).

## 7.3 DREQ sources

| TREQ_SEL | Source | Emulated condition |
|---|---|---|
| `0x00`–`0x0F` | PIO0/PIO1 TX0–3, RX0–3 | Section 6.5 |
| `0x10`–`0x13` | SPI0 TX/RX, SPI1 TX/RX | TX FIFO not full / RX FIFO not empty, gated by SSPDMACR |
| `0x14` / `0x16` | UART0 TX / UART1 TX | TX FIFO not full, gated by UARTDMACR.TXDMAE |
| `0x15` / `0x17` | UART0 RX / UART1 RX | RX FIFO not empty, gated by UARTDMACR.RXDMAE |
| `0x18`–`0x1F` | PWM wrap 0–7 | one credit per wrap of the slice (counted while a channel waits on it) |
| `0x20`–`0x23` | I2C0 TX/RX, I2C1 TX/RX | TXFLR ≤ IC_DMA_TDLR / RXFLR > IC_DMA_RDLR, gated by IC_DMA_CR |
| `0x24` | ADC | FIFO level ≥ THRESH (and non-zero) with FCS.DREQ_EN |
| `0x25` | XIP_STREAM | stream words remaining |
| `0x3B`–`0x3E` | Pacing timers 0–3 | one credit every Y/X clk_sys cycles (fractional accumulator ticked every cycle while the DMA is active) |
| `0x3F` | Permanent | always |
| `0x26`, `0x27` | XIP SSI TX/RX | never (**deviation**) |

## 7.4 Deviations

- Silicon pipelines reads and writes (up to one transfer per cycle *per direction* with
  multiple channels overlapping); the emulator completes one whole transfer per cycle.
  Throughput for a single channel is the same.
- The sniffer implements every CALC mode — CRC-32 (0), CRC-32 with bit-reversed data (1),
  CRC-16-CCITT (2), CRC-16-CCITT bit-reversed (3), XOR reduction (0xE) and sum (0xF) — plus
  SNIFF_CTRL.BSWAP, OUT_REV and OUT_INV. Data is fed least-significant byte first, so the classic
  CRC-32 check value `0xCBF43926` of "123456789" is obtained with CALC 1, seed `0xFFFFFFFF`,
  OUT_REV and OUT_INV (verified by the test firmware).
- The CTRL error bits (READ_ERROR, WRITE_ERROR) clear by writing 1 through any CTRL alias.
