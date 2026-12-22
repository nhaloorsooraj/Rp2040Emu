/*
 * rp2040.h - RP2040 emulator: all shared types and the public API.
 *
 * One header, plain C11. Every hardware block is a struct inside rp2040_t;
 * every block exposes   X_read(sys, offset)  /  X_write(sys, offset, value)
 * and, where it has time-dependent behaviour,  X_step(sys).
 *
 * Section/register references (e.g. "DS 3.7") point to the RP2040 datasheet.
 */
#ifndef RP2040_H
#define RP2040_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include <stdio.h>

/* GCC/Clang builtins used throughout; MSVC equivalents */
#if defined(_MSC_VER) && !defined(__clang__)
#include <intrin.h>
static __inline int rp_ctz32(uint32_t v) { unsigned long i; _BitScanForward(&i, v); return (int)i; }
static __inline int rp_clz32(uint32_t v) { unsigned long i; _BitScanReverse(&i, v); return 31 - (int)i; }
static __inline int rp_ctz64(uint64_t v) { unsigned long i; _BitScanForward64(&i, v); return (int)i; }
#define __builtin_ctz(v)       rp_ctz32(v)
#define __builtin_clz(v)       rp_clz32(v)
#define __builtin_ctzll(v)     rp_ctz64(v)
#define __builtin_popcount(v)  ((int)__popcnt(v))
#define __builtin_bswap32(v)   _byteswap_ulong(v)
#endif

/* ------------------------------------------------------------------------ */
/* Memory map (DS 2.2)                                                       */
/* ------------------------------------------------------------------------ */
#define ROM_BASE        0x00000000u
#define ROM_SIZE        (16u * 1024u)
#define XIP_BASE        0x10000000u
#define XIP_CTRL_BASE   0x14000000u
#define XIP_SRAM_BASE   0x15000000u
#define XIP_SRAM_SIZE   (16u * 1024u)
#define XIP_SSI_BASE    0x18000000u
#define SRAM_BASE       0x20000000u
#define SRAM_SIZE       (264u * 1024u)
#define SRAM_NS_BASE    0x21000000u   /* non-striped alias */
#define APB_BASE        0x40000000u
#define AHB_BASE        0x50000000u
#define USB_DPRAM_BASE  0x50100000u
#define USB_DPRAM_SIZE  4096u
#define SIO_BASE        0xd0000000u
#define PPB_BASE        0xe0000000u

#define FLASH_DEFAULT_SIZE (2u * 1024u * 1024u)

/* APB peripheral slots: (addr - APB_BASE) >> 14 */
enum {
    APB_SYSINFO = 0, APB_SYSCFG, APB_CLOCKS, APB_RESETS, APB_PSM, APB_IO_BANK0,
    APB_IO_QSPI, APB_PADS_BANK0, APB_PADS_QSPI, APB_XOSC, APB_PLL_SYS, APB_PLL_USB,
    APB_BUSCTRL, APB_UART0, APB_UART1, APB_SPI0, APB_SPI1, APB_I2C0, APB_I2C1,
    APB_ADC, APB_PWM, APB_TIMER, APB_WATCHDOG, APB_RTC, APB_ROSC, APB_VREG,
    APB_UNUSED, APB_TBMAN, APB_COUNT
};

/* IRQ numbers (DS 2.3.2) */
enum {
    IRQ_TIMER0 = 0, IRQ_TIMER1, IRQ_TIMER2, IRQ_TIMER3, IRQ_PWM_WRAP, IRQ_USBCTRL,
    IRQ_XIP, IRQ_PIO0_0, IRQ_PIO0_1, IRQ_PIO1_0, IRQ_PIO1_1, IRQ_DMA_0, IRQ_DMA_1,
    IRQ_IO_BANK0, IRQ_IO_QSPI, IRQ_SIO_PROC0, IRQ_SIO_PROC1, IRQ_CLOCKS, IRQ_SPI0,
    IRQ_SPI1, IRQ_UART0, IRQ_UART1, IRQ_ADC_FIFO, IRQ_I2C0, IRQ_I2C1, IRQ_RTC,
    IRQ_COUNT
};

#define NUM_GPIO 30

typedef struct rp2040 rp2040_t;

/* ------------------------------------------------------------------------ */
/* Cortex-M0+ core (ARMv6-M)                                                 */
/* ------------------------------------------------------------------------ */
enum cpu_state {
    CPU_RUN,        /* executing instructions                              */
    CPU_SLEEP,      /* WFI / WFE                                           */
    CPU_ROM_WAIT,   /* core 1 parked in the boot ROM waiting for launch    */
    CPU_LOCKUP,     /* unrecoverable fault (ARMv6-M lockup)                */
    CPU_OFF         /* held in reset by PSM                                */
};

typedef struct cpu {
    rp2040_t *sys;
    int       id;
    uint32_t  r[16];          /* r[13] is the *active* SP, r[15] the PC      */
    uint32_t  msp, psp;       /* banked copy of the inactive stack pointer   */
    bool      psp_active;
    bool      n, z, c, v;     /* APSR                                        */
    uint32_t  ipsr;           /* current exception number, 0 = thread mode  */
    uint32_t  primask;
    uint32_t  control;        /* bit0 nPRIV, bit1 SPSEL                      */

    /* NVIC / SCB (one per core, DS 2.4.5 / ARMv6-M ARM B3) */
    uint64_t  exc_pending;    /* bit n = exception number n                  */
    uint64_t  exc_active;
    uint32_t  nvic_enable;    /* external IRQ 0..31 enables                  */
    uint32_t  irq_lines;      /* level of the 26 IRQ inputs                  */
    uint8_t   prio[48];       /* priority per exception number (8-bit field) */
    uint32_t  vtor;
    uint32_t  scr;            /* SLEEPDEEP / SEVONPEND / SLEEPONEXIT         */
    bool      irq_check;      /* re-evaluate pending exceptions              */

    /* SysTick */
    uint32_t  syst_csr, syst_rvr, syst_cvr;

    /* MPU (PMSAv6, 8 regions) */
    uint32_t  mpu_ctrl, mpu_rnr, mpu_rbar[8], mpu_rasr[8];
    bool      nmi_line;       /* SYSCFG-routed NMI level                     */
    int       wait;           /* extra wait states of the current instruction */
    uint32_t  fetch_pc;       /* XIP fetch already paid for (fetch precedes execute) */
    bool      fetch_ok;

    /* execution state */
    enum cpu_state state;
    bool      sleep_is_wfe;
    bool      event_reg;
    bool      fault;          /* bus/alignment fault raised during instr     */
    uint32_t  fault_addr;
    int       stall;          /* remaining cycles of the current instruction */
    uint64_t  instructions;
    uint32_t  rom_wait_seq;   /* core-1 launch handshake position            */
    uint32_t  rom_wait_vals[3];
} cpu_t;

/* ------------------------------------------------------------------------ */
/* SIO (DS 2.3.1)                                                            */
/* ------------------------------------------------------------------------ */
typedef struct interp {
    uint32_t accum[2], base[3], ctrl[2];
} interp_t;

typedef struct sio {
    uint32_t gpio_out, gpio_oe;
    uint32_t gpio_hi_out, gpio_hi_oe;
    uint32_t fifo[2][8];      /* fifo[n] = RX FIFO *of core n*               */
    uint8_t  fifo_rd[2], fifo_cnt[2];
    bool     fifo_wof[2], fifo_roe[2];
    uint32_t spinlock;
    struct {
        uint32_t dividend, divisor, quotient, remainder;
        bool dirty;
        uint64_t ready_at;    /* clk_sys cycle when the 8-cycle divide ends  */
    } div[2];
    interp_t interp[2][2];    /* [core][interp]                              */
} sio_t;

/* ------------------------------------------------------------------------ */
/* PIO (DS 3)                                                                */
/* ------------------------------------------------------------------------ */
typedef struct pio_sm {
    uint32_t clkdiv, execctrl, shiftctrl, pinctrl;
    uint32_t x, y, isr, osr;
    uint8_t  pc, isr_count, osr_count;
    uint32_t div_acc;         /* fractional divider accumulator (x256)       */
    uint32_t delay;
    bool     stalled;
    bool     settled;        /* stalled at its last tick, no outside access since */
    bool     exec_pending;    /* instruction injected via INSTR / OUT / MOV  */
    uint16_t exec_instr;
    uint32_t txf[8], rxf[8];
    uint8_t  tx_rd, tx_cnt, rx_rd, rx_cnt;
    /* OUT_STICKY: most recent pin / pindir write of this SM */
    uint32_t sticky_val[2], sticky_mask[2];
} pio_sm_t;

typedef struct pio {
    int      index;
    uint16_t imem[32];
    pio_sm_t sm[4];
    uint32_t ctrl;            /* SM_ENABLE                                   */
    uint32_t fdebug;
    uint32_t irq;             /* 8 IRQ flags                                 */
    uint32_t input_sync_bypass;
    uint32_t inte[2], intf[2];
    uint32_t pin_out, pin_oe; /* output latches shared by the 4 SMs          */
} pio_t;

/* ------------------------------------------------------------------------ */
/* DMA (DS 2.5)                                                              */
/* ------------------------------------------------------------------------ */
typedef struct dma_ch {
    uint32_t read_addr, write_addr, trans_count, ctrl;
    uint32_t trans_count_reload;   /* value re-loaded on trigger              */
    bool     busy;
} dma_ch_t;

typedef struct dma {
    dma_ch_t ch[12];
    uint32_t intr, inte[2], intf[2];
    uint32_t timer[4];
    uint32_t sniff_ctrl, sniff_data;
    uint32_t timer_acc[4];    /* pacing timer fractional accumulators        */
    uint8_t  credit[64];      /* pulse-type DREQs (pacing timers, PWM wrap)  */
    int      rr;              /* round-robin pointer                          */
} dma_t;

/* ------------------------------------------------------------------------ */
/* TIMER (DS 4.6)                                                            */
/* ------------------------------------------------------------------------ */
typedef struct timer {
    uint64_t time;            /* microseconds                                */
    uint32_t latched_hi;
    uint32_t alarm[4];
    uint32_t armed;
    uint32_t intr, inte, intf;
    uint32_t pause, dbgpause;
} timer_t_;

/* ------------------------------------------------------------------------ */
/* UART PL011 (DS 4.2)                                                       */
/* ------------------------------------------------------------------------ */
typedef struct uart {
    int      index;
    uint32_t ibrd, fbrd, lcr_h, cr, ifls, imsc, ris, dmacr, rsr;
    uint32_t brd;             /* 64*IBRD+FBRD latched by an LCR_H write      */
    uint8_t  txf[32];
    uint8_t  tx_rd, tx_cnt;
    uint16_t rxf[32];         /* data | FE<<8 | PE<<9 | BE<<10 | OE<<11      */
    uint8_t  rx_rd, rx_cnt;
    /* transmitter */
    bool     tx_busy;
    uint32_t tx_frame;        /* remaining bits, LSB first                  */
    int      tx_bits;
    uint8_t  tx_byte;
    uint64_t tx_next_ps;
    uint8_t  tx_line;         /* level driven on TX                         */
    /* receiver */
    bool     rx_active;
    int      rx_bit;
    uint32_t rx_shift;
    uint64_t rx_next_ps, rx_last_ps;
    uint8_t  rx_prev;
    /* host-side terminal driving the RX pin */
    uint8_t  host_q[1024];
    uint32_t host_rd, host_cnt;
    bool     host_busy;
    uint32_t host_frame;
    int      host_bits, host_pin;
    uint64_t host_next_ps;
    FILE    *out;             /* where received-by-host bytes go (stdout)    */
    uint32_t pin_gen;         /* routing cache, valid while == gpio.ctrl_gen */
    int      pin[4];          /* TX, RX, CTS, RTS GPIO or -1                 */
    uint64_t bp, bp_hz;       /* cached bit time and the brd/clk it is for   */
    uint32_t bp_brd;
    uint32_t last_in;         /* gpio.in at the last step (edge filter)      */
    uint64_t tx_bytes;
} uart_t;

/* ------------------------------------------------------------------------ */
/* ADC (DS 4.9)                                                              */
/* ------------------------------------------------------------------------ */
typedef struct adc {
    uint32_t cs, result, fcs, div, inte, intf;
    uint16_t fifo[4];
    uint8_t  f_rd, f_cnt;
    bool     busy;            /* conversion in progress                      */
    uint64_t done_ps;         /* end of the current conversion               */
    uint64_t next_start_ps;   /* START_MANY pacing                           */
    double   volts[4];        /* AIN0..3 = GPIO26..29, <0 = follow the pad   */
    double   temp_c;          /* die temperature for AIN4                    */
    double   vref;
} adc_t;

/* ------------------------------------------------------------------------ */
/* RTC (DS 4.8)                                                              */
/* ------------------------------------------------------------------------ */
typedef struct rtc {
    uint32_t clkdiv_m1, setup0, setup1, ctrl, irq0, irq1, inte, intf;
    uint32_t year, month, day, dotw, hour, min, sec;
    uint32_t rtc1_latch;
    bool     alarm;           /* latched alarm interrupt                     */
    uint64_t next_ps;         /* next 1 Hz tick                              */
} rtc_t;

/* ------------------------------------------------------------------------ */
/* SPI PL022 (DS 4.4) and attachable SPI devices                            */
/* ------------------------------------------------------------------------ */
typedef struct spi_dev {
    int      type;            /* 0 none, 1 25xx serial memory                */
    int      cs_pin;          /* device selected while this GPIO is low      */
    uint8_t  mem[65536];
    uint8_t  cmd, st, wel;
    uint32_t pos, addr;
    bool     selected;
} spi_dev_t;

typedef struct spi {
    uint32_t cr0, cr1, cpsr, imsc, ris, dmacr;
    uint16_t txf[8], rxf[8];
    uint8_t  tx_rd, tx_cnt, rx_rd, rx_cnt;
    bool     busy;
    int      half;            /* half-bit position inside the frame          */
    int      bits;
    uint16_t tx_sh, rx_sh;
    uint64_t next_ps, last_rx_ps;
    uint8_t  sck, mosi, csn;
    spi_dev_t dev;
} spi_t;

/* ------------------------------------------------------------------------ */
/* I2C Synopsys DW_apb_i2c (DS 4.3) and attachable I2C devices              */
/* ------------------------------------------------------------------------ */
typedef struct i2c_dev {
    int      type;            /* 0 none, 1 24xx EEPROM, 2 register file      */
    uint8_t  addr;
    uint8_t  mem[256];
    uint8_t  ptr;
    bool     got_ptr;
} i2c_dev_t;

typedef struct i2c {
    uint32_t con, tar, sar, ss_hcnt, ss_lcnt, fs_hcnt, fs_lcnt, intr_mask, raw;
    uint32_t rx_tl, tx_tl, enable, sda_hold, abrt_src, dma_cr, dma_tdlr, dma_rdlr;
    uint32_t sda_setup, ack_gc, spklen, slv_nack;
    uint16_t txf[16];
    uint8_t  rxf[16];
    uint8_t  tx_rd, tx_cnt, rx_rd, rx_cnt;
    bool     active;          /* bus owned by us (between START and STOP)    */
    bool     addressed;       /* target ACKed its address                    */
    bool     reading;
    bool     abrt_hold;       /* TX FIFO flushed until TX_ABRT is cleared    */
    bool     stopping;
    uint64_t next_ps;
    i2c_dev_t dev[4];
    int      cur;             /* device currently addressed, -1 none         */
    int      op;              /* bus phase in progress (i2c.c)               */
    uint16_t cmd;             /* command word being executed                 */
} i2c_t;

/* ------------------------------------------------------------------------ */
/* USB controller (DS 4.1) + virtual full-speed host                        */
/* ------------------------------------------------------------------------ */
typedef struct usb {
    uint32_t addr_endp, main_ctrl, sof_wr, sie_ctrl, sie_status, int_ep_ctrl;
    uint32_t buf_status, cpu_handle, ep_abort, abort_done, stall_arm, nak_poll, stall_nak;
    uint32_t muxing, pwr, phy_direct, phy_override, phy_trim, inte, intf;
    uint32_t sof_rd;
    bool     sof_latch, conn_latch;
    uint8_t  buf_sel[32];     /* double-buffer select per ep*2+out           */
    /* host side */
    int      hstate, step, fails;
    uint64_t next_ps, sof_ps;
    uint32_t frame;
    uint8_t  dev_addr, mps0;
    uint8_t  setup[8];
    uint8_t  data[1024];
    int      ctl_stage, ctl_len, ctl_got, ctl_tog;
    bool     ctl_in;
    uint8_t  devdesc[18], cfg[512];
    int      cfg_len;
    int      cdc_comm_if, cdc_in, cdc_out, cdc_in_mps, cdc_out_mps;
    uint8_t  tog[32];         /* host data toggles per ep*2+out              */
    uint8_t  outq[1024];
    uint32_t outq_rd, outq_cnt;
    bool     configured;
} usb_t;

/* ------------------------------------------------------------------------ */
/* PWM (DS 4.5)                                                              */
/* ------------------------------------------------------------------------ */
typedef struct pwm_slice {
    uint32_t csr, div, ctr, cc, top;
    uint32_t frac_acc;
    bool     count_down;      /* phase-correct mode direction               */
    uint32_t cc_l, top_l;     /* double-buffered copies used by the counter  */
    uint8_t  b_prev;          /* B pin level for edge modes                  */
    uint8_t  ph_ret;          /* pending PH_RET (swallow one count)          */
} pwm_slice_t;

typedef struct pwm {
    pwm_slice_t s[8];
    uint32_t en, intr, inte, intf;
    uint8_t  out;             /* bit 2s = A, 2s+1 = B                        */
} pwm_t;

/* ------------------------------------------------------------------------ */
/* GPIO: IO_BANK0 + PADS_BANK0 (DS 2.19)                                     */
/* ------------------------------------------------------------------------ */
typedef struct gpio {
    uint32_t ctrl[NUM_GPIO];
    uint32_t pads[NUM_GPIO];
    uint32_t pads_voltage;
    uint32_t intr[4];         /* latched edge bits (level bits computed)     */
    uint32_t inte[2][4], intf[2][4];
    uint32_t ext_drive;       /* pins driven by the outside world            */
    uint32_t ext_level;
    /* resolved state */
    uint32_t out, oe, level, in, prev_level;
    uint32_t in_d1, in_d2;    /* 2-flop input synchroniser history          */
    uint32_t ctrl_gen;        /* bumped on every FUNCSEL change              */
    uint32_t irq_in;          /* input after IRQOVER, seen by the IRQ logic  */
    uint32_t peri_out, peri_oe, pad_in;   /* pre-override values for STATUS */
} gpio_t;

/* ------------------------------------------------------------------------ */
/* System control blocks: RESETS, CLOCKS, XOSC, PLL, WATCHDOG, PSM ...       */
/* ------------------------------------------------------------------------ */
typedef struct sysctl {
    uint32_t reset;           /* RESETS.RESET                                */
    uint32_t wdsel;
    uint32_t clk[10][3];      /* CTRL / DIV / SELECTED for each clock        */
    uint32_t clk_other[16];   /* FC0 & misc registers above 0x78             */
    uint32_t xosc_ctrl, xosc_startup, xosc_count, xosc_dormant;
    uint32_t pll[2][4];       /* CS, PWR, FBDIV_INT, PRIM                    */
    uint32_t wd_ctrl, wd_load, wd_reason, wd_scratch[8], wd_tick;
    int64_t  wd_count;
    uint32_t psm_frce_on, psm_frce_off, psm_wdsel;
    uint32_t syscfg[8];
    uint32_t vreg[3];
    uint32_t xip_ctrl, xip_stat;
    uint32_t rosc[10];
} sysctl_t;

/* ------------------------------------------------------------------------ */
/* XIP SSI + serial flash command model (DS 4.10)                           */
/* ------------------------------------------------------------------------ */
typedef struct ssi {
    uint32_t regs[64];
    uint8_t  tx[64], rx[64];
    uint32_t tx_cnt, rx_rd, rx_cnt;
    bool     cs_forced, in_txn, wel;
    uint8_t  cmd;
    uint32_t pos, addr;
} ssi_t;

/* ------------------------------------------------------------------------ */
/* Top-level chip                                                            */
/* ------------------------------------------------------------------------ */
typedef struct vcd vcd_t;

struct rp2040 {
    cpu_t     core[2];
    uint8_t   rom[ROM_SIZE];
    uint8_t  *flash;
    uint32_t  flash_size;
    uint8_t   sram[SRAM_SIZE];
    uint8_t   xip_sram[XIP_SRAM_SIZE];
    uint8_t   usb_dpram[USB_DPRAM_SIZE];

    sio_t     sio;
    pio_t     pio[2];
    dma_t     dma;
    timer_t_  timer;
    uart_t    uart[2];
    pwm_t     pwm;
    adc_t     adc;
    usb_t     usb;
    rtc_t     rtc;
    spi_t     spi[2];
    i2c_t     i2c[2];
    gpio_t    gpio;
    sysctl_t  ctl;
    ssi_t     ssi;
    struct {                  /* XIP cache: 16 KB, 2-way, 8-byte lines      */
        uint32_t tag[1024][2];
        uint8_t  valid[1024], lru[1024];
        uint32_t ctr_hit, ctr_acc;
        uint32_t last;        /* addr>>3 of the line hit or filled last; 0 = none */
        uint32_t stream_addr, stream_ctr;   /* XIP streaming read engine     */
    } xip;
    uint32_t  stub[APB_COUNT + 8][1024];  /* register file for stubbed blocks */

    /* time base */
    uint64_t  cycles;         /* clk_sys cycles since power on               */
    uint32_t  sys_hz;         /* current clk_sys frequency                   */
    uint64_t  next_tick_ps;   /* next watchdog tick (timer/SysTick ref)      */
    uint64_t  tick_ps;        /* tick period, 0 = tick generator stopped     */
    uint32_t  ref_hz, peri_hz, usb_hz, adc_hz, rtc_hz;
    uint64_t  time_ps;        /* emulated time in picoseconds                */
    uint32_t  ps_per_cycle;
    bool      irq_dirty;
    bool      gpio_dirty;
    bool      dma_busy;       /* any DMA channel busy                        */
    bool      fast_break;     /* leave the CPU-only fast loop after this cycle */
    bool      lockstep;       /* disable the fast loop (reference mode)      */
    bool      exec_hash_on;   /* fold every executed instruction into exec_hash */
    uint64_t  exec_hash;      /* FNV-1a of (core, cycle, pc) of each instruction */
    bool      pwm_running;    /* any PWM slice enabled                       */
    bool      usb_active;     /* USB controller needs stepping               */

    /* boot */
    bool      hle_rom;        /* true: built-in HLE boot ROM                 */
    uint32_t  boot_vector;    /* vector table used by the HLE boot           */
    bool      boot_vector_valid;

    /* host interface */
    vcd_t    *vcd;
    bool      trace;
    bool      allow_reboot;
    const char *exit_on;      /* stop when UART output contains this text    */
    char      uart_tail[256];
    uint8_t   con_ring[16384];  /* console bytes (UART + USB CDC) for embedders */
    uint32_t  con_wr, con_rd;
    size_t    uart_tail_len;
    bool      stop;
    int       exit_code;
    char      stop_reason[128];
};

/* ------------------------------------------------------------------------ */
/* API                                                                       */
/* ------------------------------------------------------------------------ */
rp2040_t *rp2040_create(uint32_t flash_size);
void      rp2040_destroy(rp2040_t *sys);
void      rp2040_reset(rp2040_t *sys, bool power_on);
uint64_t  rp2040_run(rp2040_t *sys, uint64_t max_cycles);
void      rp2040_stop(rp2040_t *sys, int code, const char *fmt, ...);
void      rp2040_update_irqs(rp2040_t *sys);
void      rp2040_update_clocks(rp2040_t *sys);
double    rp2040_time_us(const rp2040_t *sys);
void      rp2040_uart_out(rp2040_t *sys, int idx, uint8_t ch);

/* bus.c */
bool      bus_read(rp2040_t *sys, int core, uint32_t addr, int size, uint32_t *val);
bool      bus_write(rp2040_t *sys, int core, uint32_t addr, int size, uint32_t val);
uint32_t  bus_peek32(rp2040_t *sys, uint32_t addr);         /* debugger/DMA */
bool      bus_load(rp2040_t *sys, uint32_t addr, const uint8_t *data, uint32_t len);
uint8_t  *bus_ptr(rp2040_t *sys, uint32_t addr, uint32_t len); /* fast path */
int       xip_cache_access(rp2040_t *sys, uint32_t addr);       /* wait states */
void      xip_cache_flush(rp2040_t *sys);
uint32_t  xip_stream_pop(rp2040_t *sys);

/* cpu.c */
void      cpu_reset(cpu_t *c);
void      cpu_cycle(cpu_t *c);
bool      cpu_run_alone(cpu_t *c, uint64_t stop);
void      cpu_set_pc(cpu_t *c, uint32_t pc);
void      cpu_boot_from_vector(cpu_t *c, uint32_t vtor);
bool      cpu_wants_wake(cpu_t *c);
void      cpu_signal_event(rp2040_t *sys);        /* SEV to both cores       */
void      cpu_systick_ref_tick(cpu_t *c);
void      cpu_return_to(cpu_t *c, uint32_t target);     /* BX semantics */
uint32_t  ppb_read(cpu_t *c, uint32_t off);
void      ppb_write(cpu_t *c, uint32_t off, uint32_t v);
void      cpu_dump(const cpu_t *c, FILE *f);

/* bootrom.c */
void      bootrom_build(rp2040_t *sys);
bool      bootrom_hle_call(cpu_t *c, uint32_t pc);
void      bootrom_boot_core(cpu_t *c);
void      bootrom_core1_wait_step(cpu_t *c);
#define   HLE_BASE 0x00003000u
#define   HLE_END  0x00003400u

/* sio.c */
void      sio_reset(rp2040_t *sys);
uint32_t  sio_read(rp2040_t *sys, int core, uint32_t off);
void      sio_write(rp2040_t *sys, int core, uint32_t off, uint32_t v);
bool      sio_fifo_push(rp2040_t *sys, int to_core, uint32_t v);
bool      sio_fifo_pop(rp2040_t *sys, int core, uint32_t *v);
bool      sio_irq(rp2040_t *sys, int core);

/* pio.c */
void      pio_reset(pio_t *p, int index);
uint32_t  pio_read(rp2040_t *sys, int idx, uint32_t off);
void      pio_write(rp2040_t *sys, int idx, uint32_t off, uint32_t v);
void      pio_step(rp2040_t *sys, int idx);
bool      pio_irq(rp2040_t *sys, int idx, int line);
bool      pio_dreq(rp2040_t *sys, int idx, int dreq);   /* 0-3 TX, 4-7 RX */
bool      pio_active(const pio_t *p);
bool      pio_frozen(const pio_t *p);
void      pio_skip(pio_t *p, uint32_t enabled, uint64_t cycles);
int       pio_disassemble(uint16_t instr, uint32_t sideset_count, bool side_en, char *buf, size_t n);

/* dma.c */
void      dma_reset(rp2040_t *sys);
uint32_t  dma_read(rp2040_t *sys, uint32_t off);
void      dma_write(rp2040_t *sys, uint32_t off, uint32_t v);
void      dma_step(rp2040_t *sys);
bool      dma_active(const rp2040_t *sys);
bool      dma_irq(rp2040_t *sys, int line);
void      dma_pwm_wrap(rp2040_t *sys, int slice);

/* timer.c */
void      timer_reset(rp2040_t *sys);
uint32_t  timer_read(rp2040_t *sys, uint32_t off);
void      timer_write(rp2040_t *sys, uint32_t off, uint32_t v);
void      timer_tick_us(rp2040_t *sys);
int64_t   timer_us_to_next_alarm(rp2040_t *sys);
bool      timer_irq(rp2040_t *sys, int n);

/* uart.c */
void      uart_reset(rp2040_t *sys, int idx);
uint32_t  uart_read(rp2040_t *sys, int idx, uint32_t off);
void      uart_write(rp2040_t *sys, int idx, uint32_t off, uint32_t v);
void      uart_rx_push(rp2040_t *sys, int idx, uint8_t ch);   /* host types a byte */
void      uart_step(rp2040_t *sys, int idx);
bool      uart_idle(rp2040_t *sys);
uint8_t   uart_pin_out(rp2040_t *sys, int pin, uint32_t *oe);
bool      uart_irq(rp2040_t *sys, int idx);
bool      uart_dreq(rp2040_t *sys, int idx, bool rx);

/* adc.c */
void      adc_reset(rp2040_t *sys);
uint32_t  adc_read(rp2040_t *sys, uint32_t off);
void      adc_write(rp2040_t *sys, uint32_t off, uint32_t v);
void      adc_step(rp2040_t *sys);
bool      adc_idle(rp2040_t *sys);
bool      adc_irq(rp2040_t *sys);
bool      adc_dreq(rp2040_t *sys);

/* rtc.c */
void      rtc_reset(rp2040_t *sys);
uint32_t  rtc_read(rp2040_t *sys, uint32_t off);
void      rtc_write(rp2040_t *sys, uint32_t off, uint32_t v);
void      rtc_step(rp2040_t *sys);
uint64_t  rtc_next_event_ps(rp2040_t *sys);   /* UINT64_MAX = none that matters */
bool      rtc_idle(rp2040_t *sys);
bool      rtc_irq(rp2040_t *sys);

/* spi.c */
void      spi_reset(rp2040_t *sys, int idx);
uint32_t  spi_read(rp2040_t *sys, int idx, uint32_t off);
void      spi_write(rp2040_t *sys, int idx, uint32_t off, uint32_t v);
void      spi_step(rp2040_t *sys, int idx);
bool      spi_irq(rp2040_t *sys, int idx);
bool      spi_dreq(rp2040_t *sys, int idx, bool rx);
uint8_t   spi_pin_out(rp2040_t *sys, int pin, uint32_t *oe);
bool      spi_idle(rp2040_t *sys);
void      spi_attach_mem(rp2040_t *sys, int idx, int cs_pin);

/* i2c.c */
void      i2c_reset(rp2040_t *sys, int idx);
uint32_t  i2c_read(rp2040_t *sys, int idx, uint32_t off);
void      i2c_write(rp2040_t *sys, int idx, uint32_t off, uint32_t v);
void      i2c_step(rp2040_t *sys, int idx);
bool      i2c_irq(rp2040_t *sys, int idx);
bool      i2c_dreq(rp2040_t *sys, int idx, bool rx);
bool      i2c_idle(rp2040_t *sys);
bool      i2c_attach(rp2040_t *sys, int idx, int type, uint8_t addr);

/* usb.c */
void      usb_reset(rp2040_t *sys);
uint32_t  usb_read(rp2040_t *sys, uint32_t off);
void      usb_write(rp2040_t *sys, uint32_t off, uint32_t v);
void      usb_step(rp2040_t *sys);
uint64_t  usb_quiet_until(rp2040_t *sys);
uint64_t  uart_quiet_until(rp2040_t *sys, int idx);
uint64_t  spi_quiet_until(rp2040_t *sys);
uint64_t  i2c_quiet_until(rp2040_t *sys);
bool      usb_idle(rp2040_t *sys);
bool      usb_irq(rp2040_t *sys);
void      usb_access(rp2040_t *sys, uint32_t off, bool write, uint32_t *val, int op);
uint64_t  usb_next_event_ps(rp2040_t *sys);
void      usb_host_send(rp2040_t *sys, uint8_t ch);
bool      usb_cdc_ready(rp2040_t *sys);

/* pwm.c */
void      pwm_reset(rp2040_t *sys);
uint32_t  pwm_read(rp2040_t *sys, uint32_t off);
void      pwm_write(rp2040_t *sys, uint32_t off, uint32_t v);
void      pwm_step(rp2040_t *sys);
bool      pwm_irq(rp2040_t *sys);

/* gpio.c */
void      gpio_reset(rp2040_t *sys);
uint32_t  gpio_bank_read(rp2040_t *sys, uint32_t off);
void      gpio_bank_write(rp2040_t *sys, uint32_t off, uint32_t v);
uint32_t  pads_read(rp2040_t *sys, uint32_t off);
void      pads_write(rp2040_t *sys, uint32_t off, uint32_t v);
void      gpio_update(rp2040_t *sys);
bool      gpio_irq(rp2040_t *sys, int core);
void      gpio_drive(rp2040_t *sys, int pin, int level);   /* -1 = release */

/* sysctl.c */
void      sysctl_reset(rp2040_t *sys, bool power_on);
uint32_t  sysctl_read(rp2040_t *sys, int slot, uint32_t off);
void      sysctl_write(rp2040_t *sys, int slot, uint32_t off, uint32_t v);
void      watchdog_tick_us(rp2040_t *sys);

/* ssi.c */
uint32_t  ssi_read(rp2040_t *sys, uint32_t off);
void      ssi_write(rp2040_t *sys, uint32_t off, uint32_t v);
void      ssi_cs_override(rp2040_t *sys, uint32_t ss_ctrl);

/* loader.c */
typedef struct load_info {
    uint32_t entry;           /* ELF entry, 0 if unknown                     */
    uint32_t lowest, highest;
    bool     to_flash, to_ram;
} load_info_t;
bool      load_file(rp2040_t *sys, const char *path, load_info_t *info);

/* vcd.c */
vcd_t    *vcd_open(const char *path, uint32_t pin_mask);
void      vcd_sample(vcd_t *v, uint64_t time_ps, uint32_t levels);
void      vcd_close(vcd_t *v);

#endif /* RP2040_H */
