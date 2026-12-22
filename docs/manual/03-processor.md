# Chapter 3 — Processor Subsystem

Implementation: `src/cpu.c`. Reference: *ARMv6-M Architecture Reference Manual* (ARM DDI 0419)
and *Cortex-M0+ Technical Reference Manual* (ARM DDI 0484).

## 3.1 Overview

Two identical Cortex-M0+ cores (`core[0]`, `core[1]`) are instantiated. Each has its own
register file, NVIC, SCB and SysTick. They share the bus, the SIO (with a per-core view
through `CPUID`) and all peripherals.

| Feature | RP2040 configuration | Emulated |
|---|---|---|
| Architecture | ARMv6-M, Thumb only | Yes |
| Multiplier | Single-cycle | Yes (`MULS` = 1 cycle) |
| Interrupts | 32 external, 4 priority levels | Yes (26 wired, Section 2.5) |
| SysTick | Yes, reference clock = 1 µs tick | Yes |
| MPU | 8 regions | Enforced: regions with sub-region disables, AP, XN, PRIVDEFENA, HFNMIENA; a violation is a HardFault (ARMv6-M has no MemManage) |
| VTOR | Yes | Yes |
| Single-cycle IOPORT (SIO) | Yes | SIO accesses are not wait-stated |
| Debug (DAP, BKPT halting, DWT) | Yes | No; `BKPT` stops the emulator (Section 3.6) |
| Wake-up interrupt controller | Yes | WFI/WFE modelled |

## 3.2 Programmer's model

| Register | Description |
|---|---|
| R0–R12 | General purpose |
| R13 (SP) | Banked: MSP / PSP selected by `CONTROL.SPSEL` in Thread mode; always MSP in Handler mode |
| R14 (LR) | Link register; holds EXC_RETURN in handlers |
| R15 (PC) | Reads as the current instruction address + 4 |
| xPSR | APSR (N, Z, C, V), IPSR (exception number), EPSR (T bit, always 1) |
| PRIMASK | Bit 0 masks all exceptions of configurable priority |
| CONTROL | Bit 0 nPRIV (stored), bit 1 SPSEL |

`MRS`/`MSR` support SYSm values 0–3, 5–9, 16 and 20 (APSR, IAPSR, EAPSR, xPSR, IPSR, EPSR,
IEPSR, MSP, PSP, PRIMASK, CONTROL).

## 3.3 Instruction set

All ARMv6-M instructions are implemented. Cycle counts follow the Cortex-M0+ TRM.

| Group | Instructions | Cycles |
|---|---|---|
| Move / arithmetic | `MOVS`, `MOV`, `ADDS`, `ADD`, `ADCS`, `ADR`, `SUBS`, `SBCS`, `RSBS`, `MULS`, `CMP`, `CMN` | 1 (`ADD`/`MOV` to PC: 2) |
| Logical | `ANDS`, `EORS`, `ORRS`, `BICS`, `MVNS`, `TST` | 1 |
| Shift / rotate | `LSLS`, `LSRS`, `ASRS`, `RORS` (immediate and register) | 1 |
| Extend / reverse | `SXTB`, `SXTH`, `UXTB`, `UXTH`, `REV`, `REV16`, `REVSH` | 1 |
| Load / store single | `LDR`, `LDRB`, `LDRH`, `LDRSB`, `LDRSH`, `STR`, `STRB`, `STRH` (immediate, register, SP- and PC-relative) | 2 |
| Load / store multiple | `LDM`, `STM`, `PUSH`, `POP` | 1 + N (`POP {…,PC}`: 3 + N) |
| Branch | `B<cond>` taken / not taken, `B`, `BX`, `BLX`, `BL` | 2 / 1, 2, 2, 2, 3 |
| Status | `MRS`, `MSR`, `CPSIE`, `CPSID` | 3, 3, 1 |
| Barriers | `DMB`, `DSB`, `ISB` | 3 |
| Hints | `NOP`, `YIELD`, `SEV`, `WFE`, `WFI` | 1 (WFE/WFI: 2 + sleep) |
| Exception generating | `SVC`, `BKPT`, `UDF` | — |

Encodings that are UNDEFINED in ARMv6-M (including all Thumb-2 32-bit instructions other than
`BL`, `MSR`, `MRS` and barriers) raise a HardFault.

### 3.3.1 Faults

ARMv6-M has a single fault exception, HardFault (exception 3). The emulator raises it for:

- unaligned word or halfword data access;
- access to an unmapped address (bus fault), including instruction fetch;
- an UNDEFINED encoding;
- `BX`/`BLX`/`POP {PC}`/`LDM` to an address with bit 0 clear (attempt to enter ARM state);
- `SVC` executed at a priority equal to or higher than SVCall.

A fault while HardFault or NMI is active, a fault during exception stacking/unstacking, or an
invalid EXC_RETURN puts the core into **lockup**: the emulator stops with exit status 3 and
prints both cores' registers.

## 3.4 Exception model

| Number | Exception | Priority |
|---|---|---|
| 1 | Reset | −3 (handled by the boot ROM) |
| 2 | NMI | −2 |
| 3 | HardFault | −1 |
| 11 | SVCall | SHPR2[31:30] |
| 14 | PendSV | SHPR3[23:22] |
| 15 | SysTick | SHPR3[31:30] |
| 16–47 | IRQ0–IRQ31 | NVIC_IPR (2 bits per IRQ) |

**Entry.** On entry the core pushes R0–R3, R12, LR, the return address and xPSR to the
current stack (forcing 8-byte alignment and recording it in xPSR bit 9), loads LR with
EXC_RETURN (`0xFFFFFFF1` handler, `0xFFFFFFF9` thread/MSP, `0xFFFFFFFD` thread/PSP), switches to
MSP, sets IPSR, marks the exception active and fetches the vector from `VTOR + 4·n`.
Interrupt entry costs 15 cycles (Cortex-M0+ zero-wait-state latency).

**Return.** A `BX`, `POP` or `LDM` that loads a value of the form `0xFxxxxxxx` into the PC
while in Handler mode performs an exception return: the frame is popped from the stack
selected by EXC_RETURN, the alignment pad is removed and level-sensitive interrupts still
asserted are re-pended. `SCR.SLEEPONEXIT` is honoured.

**Preemption.** The pending exception with the lowest priority value (ties: lowest number)
is taken when its priority is strictly lower than the current execution priority. The
execution priority is the lowest priority among active exceptions, or 0 when PRIMASK = 1.
Pending state is evaluated only when it may have changed (NVIC/SCB writes, PRIMASK changes,
exception return, IRQ line changes).

**Tail-chaining** is modelled: if, at exception return, a pending exception would preempt the
context being returned to, it is entered directly without unstacking and restacking (6 cycles
instead of 9 + 15). An invalid EXC_RETURN value locks the core up. Exception entry costs 15
cycles and unstacking 9. **Deviation:** late arrival (a higher-priority exception arriving during
stacking taking over the frame) is not modelled; it is taken immediately after entry instead.

**NMI** can be pended through ICSR.NMIPENDSET or routed from IRQ lines with SYSCFG.PROCn_NMI_MASK
(Section 8.10).

**Privilege.** Thread mode can be unprivileged (CONTROL.nPRIV). Unprivileged code cannot write
CONTROL, PRIMASK (MSR/CPS are ignored) or access the PPB (bus fault → HardFault).

## 3.5 System control space (PPB, `0xE000E000`)

| Offset | Register | Access | Notes |
|---|---|---|---|
| `0xE010` | SYST_CSR | R/W | ENABLE, TICKINT, CLKSOURCE (1 = clk_sys, 0 = 1 µs reference), COUNTFLAG clears on read |
| `0xE014` | SYST_RVR | R/W | 24-bit reload |
| `0xE018` | SYST_CVR | R/W | Any write clears to 0 |
| `0xE01C` | SYST_CALIB | RO | 0 |
| `0xE100` | NVIC_ISER | R/W1S | |
| `0xE180` | NVIC_ICER | R/W1C | |
| `0xE200` | NVIC_ISPR | R/W1S | |
| `0xE280` | NVIC_ICPR | R/W1C | |
| `0xE400`–`0xE41C` | NVIC_IPR0–7 | R/W | Bits [7:6] of each byte implemented |
| `0xED00` | CPUID | RO | `0x410CC601` (Cortex-M0+ r0p1) |
| `0xED04` | ICSR | R/W | NMIPENDSET, PENDSVSET/CLR, PENDSTSET/CLR, VECTPENDING, ISRPENDING, VECTACTIVE |
| `0xED08` | VTOR | R/W | Bits [31:8] |
| `0xED0C` | AIRCR | R/W | Key `0x05FA`; SYSRESETREQ resets the chip |
| `0xED10` | SCR | R/W | SLEEPONEXIT, SLEEPDEEP (stored), SEVONPEND |
| `0xED14` | CCR | RO | `0x208` (STKALIGN, UNALIGN_TRP) |
| `0xED1C` | SHPR2 | R/W | SVCall priority |
| `0xED20` | SHPR3 | R/W | PendSV, SysTick priority |
| `0xED24` | SHCSR | RO | SVCALLPENDED |
| `0xED90` | MPU_TYPE | RO | 8 regions (other MPU registers: no effect) |

## 3.6 Sleep, events and debug

- `WFI` sleeps until an exception would preempt if PRIMASK were 0.
- `WFE` returns immediately (clearing it) if the event register is set; otherwise it sleeps
  until an event: `SEV` on either core, exception entry, a wake-up condition as for WFI, or any
  pending exception when `SCR.SEVONPEND` = 1.
- `SEV` sets the event register of **both** cores (the RP2040 cross-connects TXEV/RXEV).
- `SCR.SLEEPDEEP` is stored but has no extra effect.
- `BKPT #imm` stops the emulator. The Pico SDK's `_exit()` executes `BKPT #0` when `main()`
  returns; this ends a run with status 0. `BKPT #0xAB` ends the run with status R0.
