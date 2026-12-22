# Chapter 8 — Peripherals

## 8.1 RESETS (`0x4000C000`, DS 2.14)

| Offset | Name | Notes |
|---|---|---|
| `0x0` | RESET | Reset value `0x01FFFFFF` (everything in reset). Setting a bit returns that block to its reset state |
| `0x4` | WDSEL | Stored |
| `0x8` | RESET_DONE | `~RESET` — blocks leave reset instantly |

Blocks re-initialised when put into reset: ADC (bit 0), DMA (2), I2C0/1 (3, 4), IO_BANK0 (5),
PADS_BANK0 (8), PIO0/1 (10, 11), PWM (14), RTC (15), SPI0/1 (16, 17), TIMER (21), UART0/1
(22, 23) and USBCTRL (24). Things outside the chip survive a block reset: bytes queued by the
host terminal, attached I2C/SPI devices, ADC input voltages and the USB host's output queue.

**Deviation:** accessing a block that is held in reset works normally (silicon would stall the
bus).

## 8.2 PSM (`0x40010000`, DS 2.13)

FRCE_ON, FRCE_OFF, WDSEL are stored; DONE reads as all domains powered except those in
FRCE_OFF. Setting `FRCE_OFF.PROC1` (bit 16) halts core 1; clearing it restarts core 1 in the boot
ROM (Section 4.5). This implements `multicore_reset_core1()`.

## 8.3 CLOCKS (`0x40008000`, DS 2.15)

Each of the ten clock generators (GPOUT0–3, REF, SYS, PERI, USB, ADC, RTC) has CTRL, DIV and
SELECTED at `0x0C·n`. SELECTED reports the one-hot glitchless-mux source for `clk_ref`
(`1 << CTRL.SRC[1:0]`) and `clk_sys` (`1 << CTRL.SRC[0]`), and 1 for the others, so that the SDK's
`clock_configure()` completes.

Frequency derivation (recomputed on any CLOCKS / PLL write):

```
xosc = 12 MHz, rosc = 6.5 MHz
pll  = xosc / REFDIV * FBDIV / (POSTDIV1 * POSTDIV2)     (0 if powered down)
clk_ref = {rosc | aux(pll_usb) | xosc}[SRC] / DIV.INT
clk_sys = (SRC ? {pll_sys, pll_usb, rosc, xosc}[AUXSRC] : clk_ref) * 256 / DIV
```

The frequency counter (FC0) completes immediately: STATUS reads DONE and RESULT returns the
computed frequency of the selected source. ENABLED0/1 read all ones. Resus, wake/sleep enables and
the CLOCKS interrupt are stored only.

## 8.4 XOSC (`0x40024000`), ROSC (`0x40060000`), PLL_SYS / PLL_USB (`0x40028000`, `0x4002C000`)

- XOSC: STATUS reads `STABLE | ENABLED` as soon as CTRL.ENABLE = `0xFAB`. The crystal is 12 MHz.
- ROSC: STATUS reads `STABLE | ENABLED`; RANDOMBIT returns a pseudo-random bit; other registers
  stored.
- PLL: CS.LOCK reads 1 whenever PWR.PD = 0 (lock is instant). CS.REFDIV, FBDIV_INT and
  PRIM.POSTDIV1/2 feed the frequency model.

## 8.5 WATCHDOG (`0x40058000`, DS 4.7)

| Offset | Name | Notes |
|---|---|---|
| `0x00` | CTRL | ENABLE, PAUSE_* (stored), TIME (current count, RO), TRIGGER (forces a reset) |
| `0x04` | LOAD | Loads the counter |
| `0x08` | REASON | TIMER (1) or FORCE (2) after a watchdog reset |
| `0x0C`–`0x28` | SCRATCH0–7 | Preserved across watchdog resets |
| `0x2C` | TICK | Stored; RUNNING mirrors ENABLE |

The counter decrements **twice** per microsecond tick, reproducing erratum **RP2040-E1**
(the SDK compensates by doubling the load value). When it reaches 0 the chip is reset
(Section 2.4).

## 8.6 TIMER (`0x40054000`, DS 4.6)

A 64-bit microsecond counter incremented by the 1 µs tick (Section 2.3).

| Offset | Name | Notes |
|---|---|---|
| `0x00` / `0x04` | TIMEHW / TIMELW | Write high then low |
| `0x08` / `0x0C` | TIMEHR / TIMELR | Reading TIMELR latches the high word into TIMEHR |
| `0x10`–`0x1C` | ALARM0–3 | Writing arms the alarm; it fires when the low 32 bits of the time equal the value |
| `0x20` | ARMED | Write 1 to disarm |
| `0x24` / `0x28` | TIMERAWH / TIMERAWL | Unlatched |
| `0x2C` / `0x30` | DBGPAUSE / PAUSE | PAUSE stops the counter |
| `0x34`–`0x40` | INTR (W1C) / INTE / INTF / INTS | TIMER_IRQ_0..3 |

## 8.7 UART0 / UART1 (`0x40034000`, `0x40038000`, DS 4.2 — ARM PL011)

The UART is modelled at bit level on the real pins.

**Baud generator.** One bit lasts `16 × (IBRD + FBRD/64) / clk_peri`. As on the PL011, IBRD and
FBRD only take effect when LCR_H is written (the SDK's `uart_set_baudrate()` relies on this).

**Transmitter.** A 32-entry TX FIFO (1 entry when LCR_H.FEN = 0) feeds a shift register that
drives every GPIO whose FUNCSEL routes UARTn_TX: a start bit, 5–8 data bits LSB first
(LCR_H.WLEN), an optional parity bit (PEN, EPS, SPS stick parity) and 1 or 2 stop bits (STP2).
LCR_H.BRK holds the line low. With CR.CTSEN the next frame waits for nUARTCTS low. When a frame's
last stop bit has been sent and a TX pin is routed (and not in loopback), the byte is passed to the
host console. FR.BUSY stays set while a frame is on the wire.

**Receiver.** The routed UARTn_RX pin (or the transmitter in loopback, CR.LBE) is watched for a
falling edge, then sampled at the centre of every bit. Each received character enters a 32-entry
RX FIFO with its FE, PE and BE flags; an all-zero frame with a low stop bit is a break. A
character that arrives with the FIFO full is lost and OE is set. DR returns the data with the
four error bits; RSR holds the error state of the last character read (any write clears it).

**Host terminal.** The other end of the RX wire is a terminal that uses the same line settings:
bytes from `--uart-in` or `--interactive` are queued (1024 bytes, kept across UART resets) and
serialised onto the RX pin once the firmware has enabled the UART receiver and routed an RX pin.

**Interrupts.** RXRIS follows the RX FIFO level against IFLS.RXIFLSEL; TXRIS is raised when the TX
FIFO drains to IFLS.TXIFLSEL. This is edge behaviour, as on the PL011: enabling the TX interrupt with
an already-empty FIFO raises nothing until data has been written. RTRIS is raised when the RX FIFO
holds data and nothing has arrived for 32 bit periods. FE/PE/BE/OE interrupts are set by received
characters. ICR clears.

**Flow control and DMA.** CR.RTSEN drives nUARTRTS from the RX FIFO state, otherwise from CR.RTS.
DREQs are asserted only when enabled in DMACR (TX: FIFO not full; RX: FIFO not empty).

Registers: DR, RSR/ECR, FR, ILPR, IBRD, FBRD, LCR_H, CR, IFLS, IMSC, RIS, MIS, ICR, DMACR and the
PrimeCell identification registers. IrDA (SIREN) is stored but not modelled.

## 8.8 GPIO: IO_BANK0 (`0x40014000`) and PADS_BANK0 (`0x4001C000`), DS 2.19

### 8.8.1 Pin resolution

After any change that may affect a pin, each of the 30 user GPIOs is resolved:

1. **Function select** (`GPIOn_CTRL.FUNCSEL`) chooses the peripheral that drives the pin:

   | FUNCSEL | Function | Output / output enable |
   |---|---|---|
   | 1 | SPI | SCK, TX and CSn from the PL022 shifter (Section 8.12); RX is an input |
   | 2 | UART | TX (frame shifter) and RTS driven; RX and CTS are inputs (Section 8.7) |
   | 3 | I2C | Open drain, released between transfers (Section 8.13) |
   | 4 | PWM | Slice `(n >> 1) & 7`, channel A for even pins, B for odd; B is an input in DIVMODE 1–3 |
   | 5 | SIO | `GPIO_OUT[n]`, `GPIO_OE[n]` |
   | 6 / 7 | PIO0 / PIO1 | The block's output and output-enable latches |
   | 0x1F and others | NULL | not driven |

2. **Overrides**: OUTOVER, OEOVER (normal, invert, force low, force high).
3. **Pad**: OD forces the output enable off.
4. **Level**: if the output is enabled the pad follows the output. Otherwise a pin driven from
   outside (`--gpio n=v`) takes that level; otherwise the pulls decide: pull-up → 1, pull-down → 0,
   both → bus keeper (previous level), none → 0.
5. **Input**: the level if `IE` = 1, else 0; then INOVER. This value is what SIO `GPIO_IN`, PIO
   (`IN PINS`, `WAIT`, `JMP PIN`, `MOV PINS`), the UART/SPI receivers and the interrupt logic see.
   SIO `GPIO_IN` and PIO pass it through the 2-flop input synchroniser (2 clk_sys cycles of delay)
   unless SYSCFG.PROC_IN_SYNC_BYPASS / PIO INPUT_SYNC_BYPASS is set for the pin.

`GPIOn_STATUS` reports OUTFROMPERI / OEFROMPERI (before the overrides), OUTTOPAD / OETOPAD
(after), INFROMPAD, INTOPERI, IRQFROMPAD and IRQTOPROC (after IRQOVER).

### 8.8.2 Interrupts

`INTR0–3` hold, for each pin, LEVEL_LOW, LEVEL_HIGH (live), EDGE_LOW, EDGE_HIGH (latched on
input transitions, W1C). Each core has its own PROCn_INTE/INTF/INTS sets; IO_IRQ_BANK0 is asserted
to core *n* while `(INTR | INTF) & INTE` for that core is non-zero. IRQOVER (normal, invert, force
low, force high) is applied before both the level bits and the edge detector.
Dormant-wake registers are not modelled.

### 8.8.3 Pads

`GPIOn` pad registers (reset `0x56`) store OD, IE, DRIVE, PUE, PDE, SCHMITT, SLEWFAST; OD, IE, PUE
and PDE affect the resolved level. VOLTAGE_SELECT, SWCLK and SWD are stored / constant.

## 8.9 PWM (`0x40050000`, DS 4.5)

Eight slices, each with CSR, DIV (8.4 fractional), CTR, CC (A low half, B high half) and TOP at
`0x14·n`; EN `0xA0`, INTR `0xA4`, INTE, INTF, INTS.

- Free-running mode: counts 0…TOP, wraps to 0 and sets the slice's INTR bit.
- Phase-correct mode (CSR.PH_CORRECT): counts up to TOP and down to 0; wraps (and interrupts)
  at 0.
- **Double buffering**: CC and TOP writes go to a buffer that the counter latches at the next
  wrap; while the slice is disabled they take effect immediately.
- Outputs: A = `CTR < CC.A`, B = `CTR < CC.B`, with A_INV/B_INV. CC = 0 is always low, CC > TOP
  always high.
- DIVMODE: 0 free running; 1 the fractional divider runs only while the B pin is high; 2 / 3 the
  divider is clocked by rising / falling edges of the B pin (so DIV still divides the edge count).
  In modes 1–3 the B pin is an input.
- PH_ADV inserts one count, PH_RET swallows the next one; both are self-clearing and only act on a
  running slice.
- Each wrap also pulses the slice's DREQ (`DREQ_PWM_WRAP0..7`) for the DMA.

## 8.10 SYSINFO, TBMAN, VREG, SYSCFG, BUSCTRL

| Block | Behaviour |
|---|---|
| SYSINFO | CHIP_ID `0x20002927` (RP2040, revision B2), PLATFORM = ASIC, GITREF_RP2040 constant |
| TBMAN | PLATFORM = ASIC (so the SDK knows it is not on an FPGA) |
| VREG_AND_CHIP_RESET | Register file with reset values (VREG `0xB1`, BOD `0x91`) |
| SYSCFG | PROC0/1_NMI_MASK route the selected IRQ lines to each core's NMI (level, re-taken on exit while still asserted); PROC_IN_SYNC_BYPASS controls the SIO input synchroniser; the rest is stored |
| BUSCTRL | Register file (priorities and performance counters have no effect) |

## 8.11 XIP SSI and flash (`0x18000000`, DS 4.10)

The XIP window always reads the flash array directly; the SSI model only serves code that talks
to the flash through the SSI data register. Bytes written to DR0 (`0x60`) are queued and clocked
out when SR, DR0 or RXFLR is read. With hardware chip select the transaction ends once the queue is
drained; with CS forced low through `IO_QSPI.GPIO_QSPI_SS_CTRL.OUTOVER` (as `flash_do_cmd()` does)
it continues until CS is released. SR always reads TFE | TFNF, plus RFNE when data is waiting.

Flash command model (Winbond W25Q16JV behaviour, 2 MB):

| Command | Response / effect |
|---|---|
| `0x05` / `0x35` / `0x15` | Status registers 1/2/3: never busy, QE set |
| `0x9F` | JEDEC ID `EF 40 15` |
| `0x4B` | 64-bit unique ID after 4 dummy bytes |
| `0x90`, `0xAB` | Manufacturer/device ID |
| `0x03`, `0x0B` | Read / fast read |
| `0x06`, `0x04` | Write enable / disable |
| `0x02` | Page program (AND, wraps within the 256-byte page) |
| `0x20`, `0x52`, `0xD8`, `0xC7`/`0x60` | 4 KB / 32 KB / 64 KB / chip erase |

Quad-SPI transfers and continuous-read mode are accepted and ignored.

**XIP_CTRL** (`0x14000000`): CTRL (cache enable), FLUSH, STAT, CTR_HIT / CTR_ACC (live hit and access
counters of the cache model, Section 2.2.3), and the streaming engine: writing STREAM_ADDR and
STREAM_CTR starts a background read whose words are popped from STREAM_FIFO or from XIP_AUX
(`0x50400000`); `DREQ_XIP_STREAM` is asserted while words remain.

## 8.12 SPI0 / SPI1 (`0x4003C000`, `0x40040000`, DS 4.4 — ARM PL022)

Master mode is modelled on the pins. The bit time is `CPSDVSR × (1 + SCR)` clk_peri cycles and SCK
toggles every half bit. Frame size 4–16 bits (CR0.DSS).

| Format | Behaviour |
|---|---|
| Motorola SPI (FRF 0) | SPO sets the idle SCK level; SPH = 0 drives TX before the first edge and samples on odd edges, SPH = 1 drives on odd edges and samples on even ones. With SPH = 0, CSn pulses high for one bit time between back-to-back frames |
| TI synchronous serial (FRF 1) | One-bit FSS pulse before each frame, data out on the rising edge, sampled on the falling edge |
| National Microwire (FRF 2) | Clocked as Motorola mode 0 (**deviation**) |

RX comes from the loopback path (CR1.LBM), from an attached device whose chip-select GPIO is low,
or from the routed SPIn_RX pin. 8-entry TX/RX FIFOs; SR (TFE, TNF, RNE, RFF, BSY); RIS/MIS with
RXRIS (≥ 4 entries), TXRIS (≤ 4 entries), RORRIS (frame lost to a full RX FIFO) and RTRIS (32 bit
periods without a read); ICR; DMACR-gated DREQs; PrimeCell IDs. Slave mode (CR1.MS) does not clock
frames (**deviation**).

**Attachable device** (`--spi-mem <bus>:<cs-gpio>`): a 64 KiB 25xx-style serial EEPROM with 16-bit
addressing — 03 READ, 02 WRITE (128-byte page wrap, needs WREN), 06 WREN, 04 WRDI, 05 RDSR,
01 WRSR. It is selected by any GPIO, so firmware may drive chip select from SIO as most SDK
examples do.

## 8.13 I2C0 / I2C1 (`0x40044000`, `0x40048000`, DS 4.3 — Synopsys DW_apb_i2c)

Master mode with bus-phase timing. One SCL period is `(HCNT + SPKLEN + 7) + (LCNT + 1)` clk_sys
cycles, using the SS or FS counts according to IC_CON.SPEED. A START/RESTART or STOP takes one
period, an address or data byte nine. Commands are popped from the 16-entry TX FIFO only when the
bus engine reaches them, so TXFLR, TX_EMPTY (including the IC_CON.TX_EMPTY_CTRL variant that waits
for the popped command to finish), ACTIVITY, START_DET and STOP_DET appear with the real timing.

- A RESTART is issued when the command asks for one or the direction changes (IC_CON.RESTART_EN).
- When the TX FIFO empties without a STOP the master holds the bus (MST_ACTIVITY stays set) until
  more commands arrive, as `nostop` transfers expect.
- No ACK to the address: TX_ABRT with ABRT_7B_ADDR_NOACK; no ACK to data: ABRT_TXDATA_NOACK;
  IC_ENABLE.ABORT: ABRT_USER_ABRT. An abort flushes the TX FIFO (TX_FLUSH_CNT), issues STOP and keeps
  the FIFO flushed until IC_CLR_TX_ABRT (or IC_CLR_INTR) is read.
- RX FIFO overrun sets RX_OVER (or holds the bus with RX_FIFO_FULL_HLD_CTRL); reading an empty
  FIFO sets RX_UNDER; writing a full TX FIFO sets TX_OVER.
- Every IC_CLR_* register clears its bit on read. IC_CON, IC_TAR, IC_SAR, the SCL counts and
  IC_FS_SPKLEN ignore writes while IC_ENABLE = 1, as on the chip.
- DREQs follow IC_DMA_CR, IC_DMA_TDLR and IC_DMA_RDLR.

Targets are reached only if both SDA and SCL of that controller are routed (FUNCSEL 3).
**Attachable devices** (`--i2c <bus>:eeprom@<addr>` or `regs@<addr>`, up to four per bus): a
24C02-style EEPROM (word pointer, 8-byte page wrap) or a 256-byte register file with an
auto-incrementing pointer. The SCL/SDA waveforms themselves are not drawn, and slave mode is not
modelled (**deviations**).

## 8.14 ADC (`0x4004C000`, DS 4.9)

A conversion takes 96 clk_adc cycles (2 µs at 48 MHz) and samples the input selected when it
starts. CS: EN, TS_EN, START_ONCE (self-clearing), START_MANY, READY (EN and idle), ERR_STICKY,
AINSEL, RROBIN (AINSEL advances to the next enabled input after every conversion). DIV paces
START_MANY at `1 + INT + FRAC/256` cycles, never faster than one conversion. The 4-entry FIFO
supports SHIFT (8-bit results), OVER (sample dropped) and UNDER, LEVEL, THRESH, the FIFO interrupt
(LEVEL ≥ THRESH) and the DMA request `DREQ_ADC`.

Inputs: AIN0–3 are GPIO26–29 at the voltage given with `--adc n=volts`, or the pad's digital level
× 3.3 V when none is given. AIN4 is the temperature sensor, `0.706 − (T − 27) × 0.001721` V, with T
from `--temp` (default 27 °C), and reads 0 unless TS_EN is set. The converter is ideal: no noise,
INL/DNL or the RP2040-E11 ENOB loss (**deviation**).

## 8.15 RTC (`0x4005C000`, DS 4.8)

Seconds are counted from clk_rtc / (CLKDIV_M1 + 1). SETUP_0/1 and CTRL.LOAD load the date and
time; RTC_ACTIVE follows RTC_ENABLE. The calendar uses the chip's rule: a year divisible by 4 is a
leap year unless CTRL.FORCE_NOTLEAPYEAR is set; the day of the week wraps modulo 7. Reading RTC_0
latches RTC_1. The alarm compares the enabled IRQ_SETUP fields on every tick; the interrupt is
raised on the tick where they start to match and held until MATCH_ENA is cleared. MATCH_ACTIVE
reports MATCH_ENA. Idle fast-forward stops at the next second only when an alarm is armed with its
interrupt enabled; otherwise the RTC catches up on its own.

## 8.16 USBCTRL (`0x50100000` DPRAM, `0x50110000` registers, DS 4.1)

Device mode is modelled together with a **virtual full-speed host**.

Device controller: the DPRAM layout (SETUP packet at `0x000`, endpoint control words from
`0x008`, buffer control words from `0x080`, EP0 buffer at `0x100`); single and double buffering
with buffer select and the RESET (SEL) bit; AVAILABLE, FULL, LENGTH, DATA0/1, LAST and STALL;
EP_STALL_ARM for EP0 (cleared by a SETUP); BUFF_STATUS and BUFF_CPU_SHOULD_HANDLE, raised per buffer
or per double buffer as INTERRUPT_PER_BUFF / PER_DOUBLE_BUFF select; SIE_STATUS (SETUP_REC,
TRANS_COMPLETE, BUS_RESET, CONNECTED, LINE_STATE, VBUS_DETECTED, DATA_SEQ_ERROR, RX_OVERFLOW);
INTR/INTE/INTF/INTS; SOF_RD and DEV_SOF (cleared by reading SOF_RD); EP_ABORT / EP_ABORT_DONE;
EP_STATUS_STALL_NAK; USB_PWR VBUS overrides. Write-1-to-clear fields clear through the normal,
SET and CLR aliases, which is how TinyUSB acknowledges them. The controller only answers tokens
sent to ADDR_ENDP.

Host: when the controller is enabled in device mode, the D+ pull-up is on and clk_usb is 48 MHz,
the host attaches, waits 100 ms, holds a 10 ms bus reset, starts 1 ms SOFs and enumerates:
GET_DESCRIPTOR (device, 64), SET_ADDRESS (then 2 ms recovery), GET_DESCRIPTOR (device, 18; config
9; full config), SET_CONFIGURATION. For a CDC-ACM function it then sends SET_LINE_CODING (115200
8N1) and SET_CONTROL_LINE_STATE (DTR | RTS), polls the bulk IN endpoint every frame and prints what
arrives like UART output, and sends `--usb-in` text or keyboard input (`--interactive`) on the
bulk OUT endpoint. NAKs are retried, data toggles are tracked and checked on both sides, and each
transaction takes the bus time of its size at 12 Mbit/s. Clearing the pull-up detaches the device.
Host mode, low speed, isochronous scheduling and the line-level signalling (NRZI, bit stuffing,
CRC) are not modelled (**deviations**).

## 8.17 Remaining register files

PADS_QSPI and BUSCTRL store what is written (bus priorities and performance counters have no
effect). Chapter 11 summarises every remaining deviation.
