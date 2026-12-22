/*
 * ssi.c - XIP SSI controller (DS 4.10) in standard SPI mode, connected to a
 * model of a Winbond W25Q16JV-style serial NOR flash, plus the chip-select
 * override in IO_QSPI.
 *
 * XIP *reads* do not go through this model (the flash array is mapped
 * directly at 0x10000000).  The model exists so that code which talks to the
 * flash directly - boot2, flash_do_cmd(), flash_get_unique_id(), the SDK's
 * flash_range_* wrappers after they re-enter XIP - sees sensible answers.
 *
 * Framing: bytes written to DR are queued.  They are clocked out when the
 * CPU next reads SR, DR or RXFLR.  With hardware chip select the transaction
 * ends once the queue is drained; with CS forced low through
 * IO_QSPI.GPIO_QSPI_SS_CTRL.OUTOVER the transaction continues until CS is
 * released.
 */
#include "rp2040.h"
#include <string.h>

static void end_txn(rp2040_t *sys)
{
    ssi_t *s = &sys->ssi;
    s->in_txn = false;
    s->pos = 0;
}

static uint8_t flash_byte(rp2040_t *sys, uint8_t mosi)
{
    ssi_t *s = &sys->ssi;
    uint32_t p = s->pos++;
    if (p == 0) {
        s->cmd = mosi;
        s->addr = 0;
        switch (mosi) {
        case 0x06: s->wel = true; break;                      /* WREN */
        case 0x04: s->wel = false; break;                     /* WRDI */
        case 0xc7: case 0x60:                                  /* chip erase */
            if (s->wel) memset(sys->flash, 0xff, sys->flash_size);
            s->wel = false;
            break;
        }
        return 0;
    }
    switch (s->cmd) {
    case 0x05: return s->wel ? 0x02 : 0x00;                  /* RDSR1: never busy */
    case 0x35: return 0x02;                                  /* RDSR2: QE set */
    case 0x15: return 0x60;                                  /* RDSR3 */
    case 0x9f: { static const uint8_t id[] = { 0xef, 0x40, 0x15 }; return p <= 3 ? id[p - 1] : 0; }
    case 0x90: return p >= 4 ? (p & 1 ? 0x14 : 0xef) : 0;   /* manufacturer/device */
    case 0xab: return p >= 4 ? 0x14 : 0;
    case 0x4b:                                               /* unique ID: 4 dummy bytes */
        return p >= 5 && p < 13 ? (uint8_t)(0xe6 ^ (p * 0x3b)) : 0;
    case 0x03: case 0x0b:                                    /* read / fast read */
        if (p <= 3) { s->addr = (s->addr << 8) | mosi; return 0; }
        if (s->cmd == 0x0b && p == 4) return 0;
        return sys->flash[(s->addr++) % sys->flash_size];
    case 0x02:                                               /* page program */
        if (p <= 3) { s->addr = (s->addr << 8) | mosi; return 0; }
        if (s->wel) {
            uint32_t a = (s->addr & ~0xffu) | ((s->addr + (p - 4)) & 0xffu);
            sys->flash[a % sys->flash_size] &= mosi;
        }
        return 0;
    case 0x20: case 0x52: case 0xd8:                         /* 4K / 32K / 64K erase */
        if (p <= 3) s->addr = (s->addr << 8) | mosi;
        if (p == 3 && s->wel) {
            uint32_t sz = s->cmd == 0x20 ? 4096 : s->cmd == 0x52 ? 32768 : 65536;
            uint32_t a = (s->addr & ~(sz - 1)) % sys->flash_size;
            memset(sys->flash + a, 0xff, a + sz <= sys->flash_size ? sz : sys->flash_size - a);
            s->wel = false;
        }
        return 0;
    default:
        return 0;
    }
}

static void clock_out(rp2040_t *sys)
{
    ssi_t *s = &sys->ssi;
    if (!s->tx_cnt) return;
    s->in_txn = true;
    for (uint32_t i = 0; i < s->tx_cnt; i++) {
        uint8_t miso = flash_byte(sys, s->tx[i]);
        if (s->rx_cnt < sizeof s->rx) s->rx[(s->rx_rd + s->rx_cnt++) % sizeof s->rx] = miso;
    }
    s->tx_cnt = 0;
    if (!s->cs_forced) end_txn(sys);
    if (s->cmd == 0x02 || s->cmd == 0x20 || s->cmd == 0x52 || s->cmd == 0xd8) {
        if (!s->in_txn) s->wel = false;
    }
}

uint32_t ssi_read(rp2040_t *sys, uint32_t off)
{
    ssi_t *s = &sys->ssi;
    switch (off) {
    case 0x20: return s->tx_cnt;                              /* TXFLR */
    case 0x24: clock_out(sys); return s->rx_cnt;              /* RXFLR */
    case 0x28: clock_out(sys);                                /* SR: TFE | TFNF | RFNE */
        return 0x6 | (s->rx_cnt ? 0x8 : 0);
    case 0x58: return 0x51535049u;                            /* IDR */
    case 0x5c: return 0x3430312au;                            /* SSI_VERSION_ID */
    case 0x60: {                                              /* DR0 */
        clock_out(sys);
        if (!s->rx_cnt) return 0;
        uint8_t v = s->rx[s->rx_rd];
        s->rx_rd = (s->rx_rd + 1) % sizeof s->rx; s->rx_cnt--;
        return v;
    }
    default:   return off < 0x100 ? s->regs[off >> 2] : 0;
    }
}

void ssi_write(rp2040_t *sys, uint32_t off, uint32_t v)
{
    ssi_t *s = &sys->ssi;
    if (off == 0x60) {
        if (s->tx_cnt < sizeof s->tx) s->tx[s->tx_cnt++] = (uint8_t)v;
        return;
    }
    if (off == 0x08 && !(v & 1)) {                            /* SSIENR=0 flushes FIFOs */
        s->tx_cnt = 0; s->rx_cnt = 0; end_txn(sys);
    }
    if (off < 0x100) s->regs[off >> 2] = v;
}

/* IO_QSPI.GPIO_QSPI_SS_CTRL (offset 0x0c): OUTOVER 2 = drive CS low, else release */
void ssi_cs_override(rp2040_t *sys, uint32_t ss_ctrl)
{
    ssi_t *s = &sys->ssi;
    bool low = ((ss_ctrl >> 8) & 3) == 2;
    if (s->cs_forced && !low) { clock_out(sys); end_txn(sys); }
    s->cs_forced = low;
}
