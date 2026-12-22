/*
 * bus.c - system bus: address decode for ROM, XIP flash, SRAM, APB/AHB
 * peripherals (with the RP2040 atomic XOR/SET/CLR register aliases), SIO
 * and the Cortex-M0+ private peripheral bus.  DS 2.1 / 2.2.
 */
#include "rp2040.h"
#include <string.h>

enum { OP_WRITE = 0, OP_XOR = 1, OP_SET = 2, OP_CLR = 3 };

/* ---------------- peripheral dispatch ----------------------------------- */
static uint32_t stub_read(rp2040_t *sys, int slot, uint32_t off)
{
    return sys->stub[slot][(off >> 2) & 1023];
}

static void stub_write(rp2040_t *sys, int slot, uint32_t off, uint32_t v)
{
    sys->stub[slot][(off >> 2) & 1023] = v;
}

/* Identification blocks and register files for the remaining slots. */
static uint32_t misc_status(rp2040_t *sys, int slot, uint32_t off)
{
    switch (slot) {
    case APB_SYSINFO:
        if (off == 0x00) return 0x20002927u;                /* CHIP_ID: RP2040 B2 */
        if (off == 0x04) return 0x00000002u;                /* PLATFORM: ASIC */
        if (off == 0x40) return 0xe0c9d5c6u;                /* GITREF_RP2040 */
        break;
    case APB_TBMAN:
        if (off == 0x00) return 0x00000001u;                /* PLATFORM: ASIC */
        break;
    case APB_IO_QSPI:
        break;
    }
    return stub_read(sys, slot, off);
}

static uint32_t apb_read(rp2040_t *sys, int slot, uint32_t off)
{
    switch (slot) {
    case APB_CLOCKS: case APB_RESETS: case APB_PSM: case APB_XOSC:
    case APB_PLL_SYS: case APB_PLL_USB: case APB_WATCHDOG: case APB_ROSC:
    case APB_VREG: case APB_SYSCFG:
        return sysctl_read(sys, slot, off);
    case APB_IO_BANK0:   return gpio_bank_read(sys, off);
    case APB_PADS_BANK0: return pads_read(sys, off);
    case APB_UART0:      return uart_read(sys, 0, off);
    case APB_UART1:      return uart_read(sys, 1, off);
    case APB_PWM:        return pwm_read(sys, off);
    case APB_TIMER:      return timer_read(sys, off);
    case APB_ADC:        return adc_read(sys, off);
    case APB_RTC:        return rtc_read(sys, off);
    case APB_SPI0:       return spi_read(sys, 0, off);
    case APB_SPI1:       return spi_read(sys, 1, off);
    case APB_I2C0:       return i2c_read(sys, 0, off);
    case APB_I2C1:       return i2c_read(sys, 1, off);
    default:             return misc_status(sys, slot, off);
    }
}

static void apb_write(rp2040_t *sys, int slot, uint32_t off, uint32_t v)
{
    switch (slot) {
    case APB_CLOCKS: case APB_RESETS: case APB_PSM: case APB_XOSC:
    case APB_PLL_SYS: case APB_PLL_USB: case APB_WATCHDOG: case APB_ROSC:
    case APB_VREG: case APB_SYSCFG:
        sysctl_write(sys, slot, off, v); break;
    case APB_IO_BANK0:   gpio_bank_write(sys, off, v); break;
    case APB_PADS_BANK0: pads_write(sys, off, v); break;
    case APB_UART0:      uart_write(sys, 0, off, v); break;
    case APB_UART1:      uart_write(sys, 1, off, v); break;
    case APB_PWM:        pwm_write(sys, off, v); break;
    case APB_TIMER:      timer_write(sys, off, v); break;
    case APB_ADC:        adc_write(sys, off, v); break;
    case APB_RTC:        rtc_write(sys, off, v); break;
    case APB_SPI0:       spi_write(sys, 0, off, v); break;
    case APB_SPI1:       spi_write(sys, 1, off, v); break;
    case APB_I2C0:       i2c_write(sys, 0, off, v); break;
    case APB_I2C1:       i2c_write(sys, 1, off, v); break;
    case APB_SYSINFO: case APB_TBMAN: break;          /* read-only */
    case APB_IO_QSPI:
        if (off == 0x0c) ssi_cs_override(sys, v);
        stub_write(sys, slot, off, v);
        break;
    default:             stub_write(sys, slot, off, v); break;
    }
}

/* AHB-lite peripherals: slot = (addr - 0x50000000) >> 20 */
#define AHB_SLOT(n) (APB_COUNT + (n))
static uint32_t ahb_read(rp2040_t *sys, int slot, uint32_t off)
{
    switch (slot) {
    case 0: return dma_read(sys, off);
    case 2: return pio_read(sys, 0, off);
    case 3: return pio_read(sys, 1, off);
    case 4: return xip_stream_pop(sys);                 /* XIP_AUX */
    default: return stub_read(sys, AHB_SLOT(slot), off);
    }
}

static void ahb_write(rp2040_t *sys, int slot, uint32_t off, uint32_t v)
{
    switch (slot) {
    case 0: dma_write(sys, off, v); break;
    case 2: pio_write(sys, 0, off, v); break;
    case 3: pio_write(sys, 1, off, v); break;
    default: stub_write(sys, AHB_SLOT(slot), off, v); break;
    }
}

/* XIP streaming engine: background flash reads into a FIFO that DMA drains
   from XIP_AUX (0x50400000) or STREAM_FIFO.  The FIFO is modelled as always
   holding the next word while STREAM_CTR is non-zero. */
uint32_t xip_stream_pop(rp2040_t *sys)
{
    if (!sys->xip.stream_ctr) return 0;
    uint32_t a = sys->xip.stream_addr & (sys->flash_size - 1) & ~3u, v;
    memcpy(&v, sys->flash + a, 4);
    sys->xip.stream_addr += 4;
    sys->xip.stream_ctr--;
    return v;
}

/* XIP_CTRL (0x14000000) and SSI (0x18000000) */
static uint32_t xipctrl_read(rp2040_t *sys, uint32_t off)
{
    switch (off) {
    case 0x00: return sys->ctl.xip_ctrl;
    case 0x04: return 0;                         /* FLUSH */
    case 0x08: return 0x1 | (sys->xip.stream_ctr ? 0x4 : 0x2);  /* STAT: FLUSH_READY, FIFO_EMPTY/FULL */
    case 0x0c: return sys->xip.ctr_hit;
    case 0x10: return sys->xip.ctr_acc;
    case 0x14: return sys->xip.stream_addr;
    case 0x18: return sys->xip.stream_ctr;
    case 0x1c: return xip_stream_pop(sys);
    default:   return 0;
    }
}

static void xipctrl_write(rp2040_t *sys, uint32_t off, uint32_t v)
{
    switch (off) {
    case 0x00: sys->ctl.xip_ctrl = v & 0xb; sys->xip.last = 0; break;
    case 0x04: xip_cache_flush(sys); break;
    case 0x0c: sys->xip.ctr_hit = 0; break;
    case 0x10: sys->xip.ctr_acc = 0; break;
    case 0x14: sys->xip.stream_addr = v & 0x0ffffffcu; break;
    case 0x18: sys->xip.stream_ctr = v & 0x3fffff; break;
    default: break;
    }
}

void xip_cache_flush(rp2040_t *sys)
{
    memset(sys->xip.valid, 0, sizeof sys->xip.valid);
    sys->xip.last = 0;
}

/* XIP cache model (DS 2.6.3): 16 KB, 2-way set associative, 8-byte lines.
   Returns the number of wait states for an access to the XIP window.  A miss
   costs one quad-SPI continuous-read burst: 8 address/mode clocks, 4 dummy
   clocks and 16 data clocks, each SSI.BAUDR clk_sys cycles, plus 4 cycles of
   controller overhead. */
int xip_cache_access(rp2040_t *sys, uint32_t addr)
{
    /* Same line as the previous access, which left it resident with LRU
       pointing at the other way: a hit that changes nothing but the
       counters.  (Instruction fetch hits this almost every time.) */
    if ((addr >> 3) == sys->xip.last) { sys->xip.ctr_acc++; sys->xip.ctr_hit++; return 0; }
    sys->xip.last = 0;
    uint32_t alias = (addr >> 24) & 3;           /* 0 cached, 1 noalloc, 2 nocache, 3 nocache+noalloc */
    bool cache_on = sys->ctl.xip_ctrl & 1;
    uint32_t baud = sys->ssi.regs[0x14 >> 2] & 0xfffe;
    if (!baud) baud = 2;
    int miss = (int)(28 * baud + 4);
    sys->xip.ctr_acc++;
    if (!cache_on || alias >= 2) return miss;
    uint32_t line = (addr & 0x00ffffffu) >> 3, set = line & 1023, tag = line >> 10;
    for (int w = 0; w < 2; w++) {
        if ((sys->xip.valid[set] >> w & 1) && sys->xip.tag[set][w] == tag) {
            sys->xip.lru[set] = (uint8_t)(w ^ 1);
            sys->xip.ctr_hit++;
            sys->xip.last = addr >> 3;
            return 0;
        }
    }
    if (alias == 0) {
        int w = sys->xip.lru[set];
        sys->xip.tag[set][w] = tag;
        sys->xip.valid[set] |= (uint8_t)(1u << w);
        sys->xip.lru[set] = (uint8_t)(w ^ 1);
        sys->xip.last = addr >> 3;
    }
    return miss;
}

/* Peripheral access with atomic aliases (DS 2.1.2). */
static bool periph_access(rp2040_t *sys, uint32_t addr, bool write, uint32_t *val)
{
    uint32_t region = addr & 0xf0000000u;
    int op = (int)((addr >> 12) & 3);
    uint32_t off = addr & 0xfffu;
    uint32_t (*rd)(rp2040_t *, int, uint32_t);
    void (*wr)(rp2040_t *, int, uint32_t, uint32_t);
    int slot;

    if (region == APB_BASE) {
        slot = (int)((addr - APB_BASE) >> 14);
        if (slot >= APB_COUNT) return false;
        rd = apb_read; wr = apb_write;
    } else if (region == AHB_BASE) {
        slot = (int)((addr - AHB_BASE) >> 20);
        if (slot > 4) return false;
        if (slot == 1) {                            /* USB: DPRAM + registers */
            uint32_t o = addr & 0xfffffu;
            if (o < USB_DPRAM_SIZE) {
                uint8_t *p = &sys->usb_dpram[o & ~3u];
                if (write) memcpy(p, val, 4); else memcpy(val, p, 4);
                return true;
            }
            if (o >= 0x10000 && o < 0x14000) {      /* registers: WC-aware aliases */
                usb_access(sys, off, write, val, op);
                return true;
            }
            if (!write) *val = 0;
            return true;
        }
        rd = ahb_read; wr = ahb_write;
    } else {
        return false;
    }

    if (!write) { *val = rd(sys, slot, off); return true; }
    if (op == OP_WRITE) { wr(sys, slot, off, *val); return true; }
    uint32_t cur = rd(sys, slot, off);
    uint32_t nv = op == OP_XOR ? cur ^ *val : op == OP_SET ? cur | *val : cur & ~*val;
    wr(sys, slot, off, nv);
    return true;
}

/* ---------------- direct memory ---------------------------------------- */
uint8_t *bus_ptr(rp2040_t *sys, uint32_t addr, uint32_t len)
{
    switch (addr >> 24) {
    case 0x00:
        if (addr + len <= ROM_SIZE) return &sys->rom[addr];
        return NULL;
    case 0x10: case 0x11: case 0x12: case 0x13: {
        /* the flash ignores address bits above its size: the array mirrors */
        uint32_t o = addr & 0x00ffffffu & (sys->flash_size - 1);   /* size is a power of two */
        if (o + len <= sys->flash_size) return &sys->flash[o];
        return NULL;
    }
    case 0x15:
        if ((addr & 0xffffffu) + len <= XIP_SRAM_SIZE) return &sys->xip_sram[addr & 0xffffffu];
        return NULL;
    case 0x20: {
        /* Striped alias (DS 2.6.2): word-interleaved over SRAM0..3.  Backing
           store is kept in bank order (the non-striped layout). */
        uint32_t o = addr & 0x00ffffffu;
        if (o + len > SRAM_SIZE) return NULL;
        if (o < 0x40000u) o = ((o >> 2) & 3) * 0x10000u + ((o >> 4) << 2) + (o & 3);
        return &sys->sram[o];
    }
    case 0x21: {
        uint32_t o = addr & 0x00ffffffu;
        if (o + len <= SRAM_SIZE) return &sys->sram[o];
        return NULL;
    }
    default:
        return NULL;
    }
}

static inline uint32_t ld(const uint8_t *p, int size)
{
    switch (size) {
    case 1: return p[0];
    case 2: return (uint32_t)p[0] | (uint32_t)p[1] << 8;
    default: return (uint32_t)p[0] | (uint32_t)p[1] << 8 | (uint32_t)p[2] << 16 | (uint32_t)p[3] << 24;
    }
}

static inline void st(uint8_t *p, int size, uint32_t v)
{
    p[0] = (uint8_t)v;
    if (size > 1) p[1] = (uint8_t)(v >> 8);
    if (size > 2) { p[2] = (uint8_t)(v >> 16); p[3] = (uint8_t)(v >> 24); }
}

bool bus_read(rp2040_t *sys, int core, uint32_t addr, int size, uint32_t *val)
{
    uint8_t *p = bus_ptr(sys, addr, (uint32_t)size);
    if (p) { *val = ld(p, size); return true; }

    /* A register access ends the CPU-only fast loop so every block resyncs.
       Reads that cannot change any other block's state or timing are
       exempt: the timer (polled by time_us_64 / sleep loops) and SIO
       other than the inter-core FIFO. */
    if (!((addr & 0xffffc000u) == 0x40054000u ||
          ((addr >> 28) == 0xd && (addr & 0xff0u) != 0x050u)))
        sys->fast_break = true;
    uint32_t word = 0, a = addr & ~3u, sh = (addr & 3u) * 8;
    uint32_t mask = size == 4 ? 0xffffffffu : (1u << (size * 8)) - 1;
    switch (addr >> 28) {
    case 0x1:
        if ((addr >> 24) == 0x14) { word = xipctrl_read(sys, a & 0xfff); break; }
        if ((addr >> 24) == 0x18) { word = ssi_read(sys, a & 0xfff); break; }
        if ((addr >> 24) <= 0x13) { *val = 0; return true; } /* beyond flash: reads 0 */
        return false;
    case 0x4: case 0x5:
        if (!periph_access(sys, a, false, &word)) return false;
        break;
    case 0xd:
        word = sio_read(sys, core, a & 0xfff);
        break;
    case 0xe:
        if (core < 0) return false;
        word = ppb_read(&sys->core[core], a & 0xffff);
        break;
    default:
        return false;
    }
    *val = (word >> sh) & mask;
    return true;
}

bool bus_write(rp2040_t *sys, int core, uint32_t addr, int size, uint32_t val)
{
    switch (addr >> 24) {
    case 0x00: return true;                               /* ROM: ignore writes */
    case 0x10: case 0x11: case 0x12: case 0x13: return true; /* flash via XIP: ignored */
    case 0x15: case 0x20: case 0x21: {
        uint8_t *p = bus_ptr(sys, addr, (uint32_t)size);
        if (!p) return false;
        st(p, size, val);
        return true;
    }
    default: break;
    }

    sys->fast_break = true;                  /* register access: resync all blocks */
    /* Narrow writes to registers are replicated across the 32-bit bus (DS 2.1.4) */
    uint32_t a = addr & ~3u, word = val;
    if (size == 1) word = (val & 0xff) * 0x01010101u;
    else if (size == 2) word = (val & 0xffff) * 0x00010001u;

    switch (addr >> 28) {
    case 0x1:
        if ((addr >> 24) == 0x14) { xipctrl_write(sys, a & 0xfff, word); return true; }
        if ((addr >> 24) == 0x18) { ssi_write(sys, a & 0xfff, word); return true; }
        return false;
    case 0x4: case 0x5:
        if ((addr >> 20) == 0x501 && (addr & 0xfffffu) < USB_DPRAM_SIZE) {   /* USB DPRAM is byte-addressable */
            st(&sys->usb_dpram[addr & 0xfffu], size, val);
            return true;
        }
        return periph_access(sys, a, true, &word);
    case 0xd:
        sio_write(sys, core, a & 0xfff, word);
        return true;
    case 0xe:
        if (core < 0) return false;
        ppb_write(&sys->core[core], a & 0xffff, word);
        return true;
    default:
        return false;
    }
}

uint32_t bus_peek32(rp2040_t *sys, uint32_t addr)
{
    uint8_t *p = bus_ptr(sys, addr, 4);
    return p ? ld(p, 4) : 0;
}

/* Loader path: writes go straight into flash / RAM backing store */
bool bus_load(rp2040_t *sys, uint32_t addr, const uint8_t *data, uint32_t len)
{
    for (uint32_t i = 0; i < len; i++) {
        uint8_t *p = bus_ptr(sys, addr + i, 1);
        if (!p) {
            if (((addr + i) >> 20) == 0x501 && ((addr + i) & 0xfffffu) < USB_DPRAM_SIZE) {
                sys->usb_dpram[(addr + i) & 0xfffu] = data[i];
                continue;
            }
            return false;
        }
        *p = data[i];
    }
    return true;
}
