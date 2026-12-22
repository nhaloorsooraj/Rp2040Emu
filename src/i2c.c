/*
 * i2c.c - Synopsys DW_apb_i2c x2 (DS 4.3), master mode, with attachable
 * target devices.
 *
 * The bus is modelled per bus phase with real timing: one SCL period is
 * (HCNT + SPKLEN + 7) + (LCNT + 1) clk_sys cycles (DW_apb_i2c databook),
 * a START/RESTART or STOP costs one period, an address or data byte nine.
 * Commands are popped from the 16-entry TX FIFO as the bus engine reaches
 * them, so FIFO levels, TX_EMPTY (with or without TX_EMPTY_CTRL), STOP_DET,
 * aborts with TX_ABRT_SOURCE / TX_FLUSH_CNT and RX overrun behave as on the
 * chip.  SDA/SCL must be routed (FUNCSEL 3) for the targets to be reached;
 * pin waveforms themselves are not drawn.
 *
 * Targets (--i2c): type 1 = 24C02-style EEPROM (word pointer, 8-byte page
 * write wrap), type 2 = 256-byte register file (pointer auto-increments).
 */
#include "rp2040.h"
#include <string.h>

#define CON_MASTER   (1u << 0)
#define CON_RESTART  (1u << 5)
#define CON_TXE_CTRL (1u << 8)
#define CON_RXHOLD   (1u << 9)

#define R_RX_UNDER (1u << 0)
#define R_RX_OVER  (1u << 1)
#define R_RX_FULL  (1u << 2)
#define R_TX_OVER  (1u << 3)
#define R_TX_EMPTY (1u << 4)
#define R_TX_ABRT  (1u << 6)
#define R_ACTIVITY (1u << 8)
#define R_STOP_DET (1u << 9)
#define R_START_DET (1u << 10)

#define CMD_READ    (1u << 8)
#define CMD_STOP    (1u << 9)
#define CMD_RESTART (1u << 10)

enum { OP_NONE, OP_ADDR, OP_BYTE, OP_STOP, OP_HOLD };

void i2c_reset(rp2040_t *sys, int idx)
{
    i2c_t *c = &sys->i2c[idx];
    i2c_dev_t dev[4];
    memcpy(dev, c->dev, sizeof dev);               /* external targets survive */
    memset(c, 0, sizeof *c);
    memcpy(c->dev, dev, sizeof dev);
    c->con = 0x65; c->tar = 0x55; c->sar = 0x55;
    c->ss_hcnt = 0x28; c->ss_lcnt = 0x2f; c->fs_hcnt = 0x06; c->fs_lcnt = 0x0d;
    c->intr_mask = 0x8ff; c->sda_hold = 1; c->sda_setup = 0x64; c->ack_gc = 1; c->spklen = 7;
    c->cur = -1;
    sys->irq_dirty = true;
}

bool i2c_attach(rp2040_t *sys, int idx, int type, uint8_t addr)
{
    i2c_t *c = &sys->i2c[idx];
    for (int i = 0; i < 4; i++) {
        if (c->dev[i].type) continue;
        c->dev[i].type = type;
        c->dev[i].addr = addr & 0x7f;
        memset(c->dev[i].mem, type == 1 ? 0xff : 0x00, sizeof c->dev[i].mem);
        return true;
    }
    return false;
}

/* ---------------- targets ------------------------------------------------ */
static bool bus_routed(rp2040_t *sys, int idx)
{
    bool sda = false, scl = false;
    for (int p = 0; p < NUM_GPIO; p++) {
        if ((sys->gpio.ctrl[p] & 0x1f) != 3 || ((p >> 1) & 1) != idx) continue;
        if (p & 1) scl = true; else sda = true;
    }
    return sda && scl;
}

static int find_dev(rp2040_t *sys, int idx, uint32_t addr)
{
    i2c_t *c = &sys->i2c[idx];
    if (!bus_routed(sys, idx)) return -1;
    for (int i = 0; i < 4; i++)
        if (c->dev[i].type && c->dev[i].addr == addr) return i;
    return -1;
}

static bool dev_write(i2c_dev_t *d, uint8_t b)
{
    if (!d->got_ptr) { d->ptr = b; d->got_ptr = true; return true; }
    d->mem[d->ptr] = b;
    if (d->type == 1) d->ptr = (uint8_t)((d->ptr & ~7u) | ((d->ptr + 1) & 7));
    else d->ptr++;
    return true;
}

static uint8_t dev_read(i2c_dev_t *d) { return d->mem[d->ptr++]; }

/* ---------------- timing ------------------------------------------------- */
static uint64_t scl_ps(rp2040_t *sys, i2c_t *c)
{
    uint32_t speed = (c->con >> 1) & 3, h, l;
    if (speed == 1) { h = c->ss_hcnt; l = c->ss_lcnt; } else { h = c->fs_hcnt; l = c->fs_lcnt; }
    uint64_t cyc = (uint64_t)h + c->spklen + 7 + l + 1;
    return cyc * sys->ps_per_cycle;
}

/* ---------------- engine ------------------------------------------------- */
static void flush_tx(i2c_t *c)
{
    c->abrt_src = (c->abrt_src & 0x1ffff) | ((uint32_t)c->tx_cnt << 23);
    c->tx_cnt = 0;
}

static void do_abort(rp2040_t *sys, i2c_t *c, uint32_t reason, uint64_t sp)
{
    c->abrt_src |= reason;
    flush_tx(c);
    c->raw |= R_TX_ABRT;
    c->abrt_hold = true;
    c->op = OP_STOP;                                 /* master issues STOP */
    c->next_ps = sys->time_ps + sp;
    sys->irq_dirty = true;
}

static bool enabled(i2c_t *c) { return (c->enable & 1) && (c->con & CON_MASTER); }

/* pop the next command and schedule the bus phase that executes it */
static void next_cmd(rp2040_t *sys, int idx, i2c_t *c, uint64_t sp)
{
    if (!c->tx_cnt || (c->enable & 4)) {             /* nothing queued / TX_CMD_BLOCK */
        if (c->active) c->op = OP_HOLD;              /* SCL held low, bus kept */
        return;
    }
    uint16_t cmd = c->txf[c->tx_rd];
    bool rd = (cmd & CMD_READ) != 0;
    if (rd && c->rx_cnt >= 16 && (c->con & CON_RXHOLD)) { c->op = OP_HOLD; return; }
    c->tx_rd = (c->tx_rd + 1) & 15; c->tx_cnt--;
    c->cmd = cmd;
    sys->irq_dirty = true;
    bool restart = c->active && ((cmd & CMD_RESTART) || rd != c->reading) && (c->con & CON_RESTART);
    if (!c->active || restart) {
        c->active = true;
        c->reading = rd;
        c->raw |= R_START_DET | R_ACTIVITY;
        c->op = OP_ADDR;
        c->next_ps = sys->time_ps + 10 * sp;         /* (RE)START + address + ACK */
    } else {
        c->op = OP_BYTE;
        c->next_ps = sys->time_ps + 9 * sp;
    }
    (void)idx;
}

static void finish_op(rp2040_t *sys, int idx, i2c_t *c, uint64_t sp)
{
    switch (c->op) {
    case OP_ADDR: {
        int d = (c->con & (1u << 4)) ? -1 : find_dev(sys, idx, c->tar & 0x7f);
        c->cur = d;
        if (d < 0) { do_abort(sys, c, 1u << 0, sp); return; }    /* ABRT_7B_ADDR_NOACK */
        c->dev[d].got_ptr = c->reading ? c->dev[d].got_ptr : false;
        c->op = OP_BYTE;
        c->next_ps += 9 * sp;
        return;
    }
    case OP_BYTE: {
        i2c_dev_t *d = c->cur >= 0 ? &c->dev[c->cur] : NULL;
        if (c->reading) {
            uint8_t b = d ? dev_read(d) : 0xff;
            if (c->rx_cnt < 16) { c->rxf[(c->rx_rd + c->rx_cnt) & 15] = b; c->rx_cnt++; }
            else c->raw |= R_RX_OVER;
        } else if (!d || !dev_write(d, (uint8_t)c->cmd)) {
            do_abort(sys, c, 1u << 3, sp);                         /* ABRT_TXDATA_NOACK */
            return;
        }
        sys->irq_dirty = true;
        if (c->cmd & CMD_STOP) { c->op = OP_STOP; c->next_ps += sp; }
        else { c->op = OP_NONE; next_cmd(sys, idx, c, sp); }
        return;
    }
    case OP_STOP:
        c->active = false;
        c->cur = -1;
        c->raw |= R_STOP_DET;
        c->op = OP_NONE;
        sys->irq_dirty = true;
        return;
    default: return;
    }
}

void i2c_step(rp2040_t *sys, int idx)
{
    i2c_t *c = &sys->i2c[idx];
    if (!enabled(c) && c->op == OP_NONE) return;
    uint64_t sp = scl_ps(sys, c);
    if (c->op == OP_NONE || c->op == OP_HOLD) {
        if (enabled(c) && !c->abrt_hold) next_cmd(sys, idx, c, sp);
        return;
    }
    if (sys->time_ps >= c->next_ps) finish_op(sys, idx, c, sp);
}

/* 0 if i2c_step() would act on the next cycle, else the earliest time at
   which it can act. */
uint64_t i2c_quiet_until(rp2040_t *sys)
{
    uint64_t d = UINT64_MAX;
    for (int i = 0; i < 2; i++) {
        i2c_t *c = &sys->i2c[i];
        if (!enabled(c) && c->op == OP_NONE) continue;
        if (c->op == OP_NONE || c->op == OP_HOLD) {
            if (!enabled(c) || c->abrt_hold) continue;
            if (c->tx_cnt && !(c->enable & 4)) return 0;
            if (c->active && c->op != OP_HOLD) return 0;
            continue;
        }
        if (c->next_ps < d) d = c->next_ps;
    }
    return d;
}

bool i2c_idle(rp2040_t *sys)
{
    for (int i = 0; i < 2; i++) {
        i2c_t *c = &sys->i2c[i];
        if (c->op != OP_NONE && c->op != OP_HOLD) return false;
        if (enabled(c) && c->tx_cnt && !c->abrt_hold) return false;
    }
    return true;
}

/* ---------------- interrupts / DMA -------------------------------------- */
static uint32_t raw_stat(i2c_t *c)
{
    uint32_t r = c->raw & ~(R_TX_EMPTY | R_RX_FULL);
    bool in_flight = c->op == OP_ADDR || c->op == OP_BYTE;
    if (c->tx_cnt <= (c->tx_tl & 0xff) && !((c->con & CON_TXE_CTRL) && in_flight)) r |= R_TX_EMPTY;
    if (c->rx_cnt > (c->rx_tl & 0xff)) r |= R_RX_FULL;
    if (!(c->enable & 1)) r &= ~R_TX_EMPTY;
    return r;
}

bool i2c_irq(rp2040_t *sys, int idx)
{
    i2c_t *c = &sys->i2c[idx];
    return (raw_stat(c) & c->intr_mask) != 0;
}

bool i2c_dreq(rp2040_t *sys, int idx, bool rx)
{
    i2c_t *c = &sys->i2c[idx];
    if (rx) return (c->dma_cr & 1) && c->rx_cnt > c->dma_rdlr;
    return (c->dma_cr & 2) && c->tx_cnt <= c->dma_tdlr;
}

/* ---------------- registers --------------------------------------------- */
uint32_t i2c_read(rp2040_t *sys, int idx, uint32_t off)
{
    i2c_t *c = &sys->i2c[idx];
    uint32_t v;
    switch (off) {
    case 0x00: return c->con;
    case 0x04: return c->tar;
    case 0x08: return c->sar;
    case 0x10:
        if (!c->rx_cnt) { c->raw |= R_RX_UNDER; sys->irq_dirty = true; return 0; }
        v = c->rxf[c->rx_rd];
        c->rx_rd = (c->rx_rd + 1) & 15; c->rx_cnt--;
        sys->irq_dirty = true;
        return v;
    case 0x14: return c->ss_hcnt;
    case 0x18: return c->ss_lcnt;
    case 0x1c: return c->fs_hcnt;
    case 0x20: return c->fs_lcnt;
    case 0x2c: return raw_stat(c) & c->intr_mask;
    case 0x30: return c->intr_mask;
    case 0x34: return raw_stat(c);
    case 0x38: return c->rx_tl;
    case 0x3c: return c->tx_tl;
    case 0x40:                                       /* CLR_INTR */
        v = (c->raw & (R_RX_UNDER | R_RX_OVER | R_TX_OVER | R_TX_ABRT | R_ACTIVITY | R_STOP_DET | R_START_DET)) != 0;
        if (c->raw & R_TX_ABRT) { c->abrt_src = 0; c->abrt_hold = false; }
        c->raw &= ~(R_RX_UNDER | R_RX_OVER | R_TX_OVER | R_TX_ABRT | R_STOP_DET | R_START_DET | 0x1820u);
        if (!c->active) c->raw &= ~R_ACTIVITY;
        sys->irq_dirty = true;
        return v;
    case 0x44: v = (c->raw >> 0) & 1; c->raw &= ~R_RX_UNDER; sys->irq_dirty = true; return v;
    case 0x48: v = (c->raw >> 1) & 1; c->raw &= ~R_RX_OVER;  sys->irq_dirty = true; return v;
    case 0x4c: v = (c->raw >> 3) & 1; c->raw &= ~R_TX_OVER;  sys->irq_dirty = true; return v;
    case 0x50: v = (c->raw >> 5) & 1; c->raw &= ~(1u << 5);  sys->irq_dirty = true; return v;
    case 0x54:
        v = (c->raw >> 6) & 1;
        c->raw &= ~R_TX_ABRT; c->abrt_src = 0; c->abrt_hold = false;
        sys->irq_dirty = true;
        return v;
    case 0x58: v = (c->raw >> 7) & 1; c->raw &= ~(1u << 7); sys->irq_dirty = true; return v;
    case 0x5c: v = (c->raw >> 8) & 1; if (!c->active) c->raw &= ~R_ACTIVITY; sys->irq_dirty = true; return v;
    case 0x60: v = (c->raw >> 9) & 1; c->raw &= ~R_STOP_DET;  sys->irq_dirty = true; return v;
    case 0x64: v = (c->raw >> 10) & 1; c->raw &= ~R_START_DET; sys->irq_dirty = true; return v;
    case 0x68: v = (c->raw >> 11) & 1; c->raw &= ~(1u << 11); sys->irq_dirty = true; return v;
    case 0x6c: return c->enable;
    case 0x70:
        return (c->active ? 1u : 0) | (c->tx_cnt < 16 ? 2u : 0) | (c->tx_cnt == 0 ? 4u : 0) |
               (c->rx_cnt ? 8u : 0) | (c->rx_cnt == 16 ? 16u : 0) | (c->active ? 32u : 0);
    case 0x74: return c->tx_cnt;
    case 0x78: return c->rx_cnt;
    case 0x7c: return c->sda_hold;
    case 0x80: return c->abrt_src;
    case 0x84: return c->slv_nack;
    case 0x88: return c->dma_cr;
    case 0x8c: return c->dma_tdlr;
    case 0x90: return c->dma_rdlr;
    case 0x94: return c->sda_setup;
    case 0x98: return c->ack_gc;
    case 0x9c: return c->enable & 1;
    case 0xa0: return c->spklen;
    case 0xa8: v = (c->raw >> 12) & 1; c->raw &= ~(1u << 12); sys->irq_dirty = true; return v;
    case 0xf4: return 0;             /* COMP_PARAM_1 (reads 0 per the SDK register headers) */
    case 0xf8: return 0x3230312au;
    case 0xfc: return 0x44570140u;
    default: return 0;
    }
}

void i2c_write(rp2040_t *sys, int idx, uint32_t off, uint32_t v)
{
    i2c_t *c = &sys->i2c[idx];
    bool en = c->enable & 1;
    switch (off) {
    case 0x00: if (!en) c->con = v & 0x7ff; break;   /* static registers: only while disabled */
    case 0x04: if (!en) c->tar = v & 0xfff; break;
    case 0x08: if (!en) c->sar = v & 0x3ff; break;
    case 0x10:
        if (!en || c->abrt_hold) break;              /* flushed until CLR_TX_ABRT */
        if (c->tx_cnt >= 16) { c->raw |= R_TX_OVER; break; }
        c->txf[(c->tx_rd + c->tx_cnt) & 15] = (uint16_t)(v & 0x7ff);
        c->tx_cnt++;
        break;
    case 0x14: if (!en) c->ss_hcnt = v & 0xffff; break;
    case 0x18: if (!en) c->ss_lcnt = v & 0xffff; break;
    case 0x1c: if (!en) c->fs_hcnt = v & 0xffff; break;
    case 0x20: if (!en) c->fs_lcnt = v & 0xffff; break;
    case 0x30: c->intr_mask = v & 0x1fff; break;
    case 0x38: c->rx_tl = v & 0xff; break;
    case 0x3c: c->tx_tl = v & 0xff; break;
    case 0x6c:
        if ((v & 2) && en && c->active) {            /* ABORT: STOP + flush */
            do_abort(sys, c, 1u << 16, scl_ps(sys, c));
            v &= ~2u;
        }
        if (!(v & 1) && en) {                        /* disable flushes both FIFOs */
            c->tx_cnt = 0; c->rx_cnt = 0;
            if (c->active && c->op != OP_STOP) { c->op = OP_STOP; c->next_ps = sys->time_ps + scl_ps(sys, c); }
        }
        c->enable = v & 5;
        break;
    case 0x7c: c->sda_hold = v & 0xffffff; break;
    case 0x84: c->slv_nack = v & 1; break;
    case 0x88: c->dma_cr = v & 3; break;
    case 0x8c: c->dma_tdlr = v & 0xf; break;
    case 0x90: c->dma_rdlr = v & 0xf; break;
    case 0x94: c->sda_setup = v & 0xff; break;
    case 0x98: c->ack_gc = v & 1; break;
    case 0xa0: if (!en) c->spklen = v & 0xff; break;
    default: break;
    }
    sys->irq_dirty = true;
}
