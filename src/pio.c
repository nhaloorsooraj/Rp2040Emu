/*
 * pio.c - Programmable I/O blocks PIO0 / PIO1 (DS chapter 3).
 *
 * Each block has 4 state machines sharing a 32-entry instruction memory, an
 * 8-bit IRQ flag register and one set of pin output / direction latches.
 * The state machines are clocked from clk_sys through a 16.8 fractional
 * divider and are stepped in SM0..SM3 order, so that the highest-numbered
 * state machine wins when several write the same pin in one cycle (DS 3.5.6).
 */
#include "rp2040.h"
#include <string.h>

/* EXECCTRL */
#define EX_STALLED     (1u << 31)
#define EX_SIDE_EN(e)  (((e) >> 30) & 1)
#define EX_SIDE_PINDIR(e) (((e) >> 29) & 1)
#define EX_JMP_PIN(e)  (((e) >> 24) & 31)
#define EX_OUT_EN_SEL(e) (((e) >> 19) & 31)
#define EX_INLINE_OUT_EN(e) (((e) >> 18) & 1)
#define EX_OUT_STICKY(e) (((e) >> 17) & 1)
#define EX_WRAP_TOP(e) (((e) >> 12) & 31)
#define EX_WRAP_BOT(e) (((e) >> 7) & 31)
#define EX_STATUS_SEL(e) (((e) >> 4) & 1)
#define EX_STATUS_N(e) ((e) & 15)
/* SHIFTCTRL */
#define SH_FJOIN_RX(s) (((s) >> 31) & 1)
#define SH_FJOIN_TX(s) (((s) >> 30) & 1)
#define SH_PULL_THRESH(s) ((((s) >> 25) & 31) ? (((s) >> 25) & 31) : 32)
#define SH_PUSH_THRESH(s) ((((s) >> 20) & 31) ? (((s) >> 20) & 31) : 32)
#define SH_OUT_RIGHT(s) (((s) >> 19) & 1)
#define SH_IN_RIGHT(s) (((s) >> 18) & 1)
#define SH_AUTOPULL(s) (((s) >> 17) & 1)
#define SH_AUTOPUSH(s) (((s) >> 16) & 1)
/* PINCTRL */
#define PC_SIDESET_COUNT(p) (((p) >> 29) & 7)
#define PC_SET_COUNT(p) (((p) >> 26) & 7)
#define PC_OUT_COUNT(p) (((p) >> 20) & 63)
#define PC_IN_BASE(p)   (((p) >> 15) & 31)
#define PC_SIDESET_BASE(p) (((p) >> 10) & 31)
#define PC_SET_BASE(p)  (((p) >> 5) & 31)
#define PC_OUT_BASE(p)  ((p) & 31)

static inline int tx_depth(const pio_sm_t *sm) { return SH_FJOIN_TX(sm->shiftctrl) ? 8 : SH_FJOIN_RX(sm->shiftctrl) ? 0 : 4; }
static inline int rx_depth(const pio_sm_t *sm) { return SH_FJOIN_RX(sm->shiftctrl) ? 8 : SH_FJOIN_TX(sm->shiftctrl) ? 0 : 4; }

static void sm_restart(pio_sm_t *sm)
{
    sm->isr = 0; sm->isr_count = 0;
    sm->osr_count = 32;
    sm->delay = 0;
    sm->stalled = false;
    sm->exec_pending = false;
}

static void sm_reset(pio_sm_t *sm)
{
    memset(sm, 0, sizeof *sm);
    sm->clkdiv = 0x00010000u;
    sm->execctrl = 0x0001f000u;
    sm->shiftctrl = 0x000c0000u;
    sm->pinctrl = 0x14000000u;
    sm->osr_count = 32;
}

void pio_reset(pio_t *p, int index)
{
    memset(p, 0, sizeof *p);
    p->index = index;
    for (int i = 0; i < 4; i++) sm_reset(&p->sm[i]);
}

bool pio_active(const pio_t *p) { return (p->ctrl & 0xf) != 0; }

/* ---------------- FIFOs ------------------------------------------------- */
static bool tx_pop(pio_sm_t *sm, uint32_t *v)
{
    if (!sm->tx_cnt) return false;
    *v = sm->txf[sm->tx_rd]; sm->tx_rd = (sm->tx_rd + 1) & 7; sm->tx_cnt--;
    return true;
}
static bool rx_push(pio_sm_t *sm, uint32_t v)
{
    if (sm->rx_cnt >= rx_depth(sm)) return false;
    sm->rxf[(sm->rx_rd + sm->rx_cnt) & 7] = v; sm->rx_cnt++;
    return true;
}

/* ---------------- pin helpers ------------------------------------------ */
static void write_pins(pio_t *p, uint32_t *latch, uint32_t base, uint32_t count, uint32_t value)
{
    for (uint32_t i = 0; i < count; i++) {
        uint32_t pin = (base + i) & 31;
        *latch = (*latch & ~(1u << pin)) | (((value >> i) & 1u) << pin);
    }
    (void)p;
}

/* GPIO inputs as seen by this PIO block: through the 2-flop synchroniser
   unless INPUT_SYNC_BYPASS is set for the pin (DS 3.5.6.3). */
static inline uint32_t pio_inputs(rp2040_t *sys, const pio_t *p)
{
    uint32_t byp = p->input_sync_bypass;
    return (sys->gpio.in_d2 & ~byp) | (sys->gpio.in & byp);
}

static inline uint32_t read_pins_p(rp2040_t *sys, const pio_t *p, uint32_t base)
{
    uint32_t in = pio_inputs(sys, p);
    return base ? (in >> base) | (in << (32 - base)) : in;
}
#define read_pins(sys, base) read_pins_p(sys, p, base)

/* OUT/SET/MOV to PINS or PINDIRS, honouring INLINE_OUT_EN and OUT_STICKY.
   kind 0 = pin values, 1 = pin directions. */
static void sm_pin_write(pio_t *p, pio_sm_t *sm, int kind, uint32_t base, uint32_t count,
                         uint32_t value, uint32_t out_data, bool is_out)
{
    uint32_t ec = sm->execctrl;
    if (is_out && EX_INLINE_OUT_EN(ec) && !((out_data >> EX_OUT_EN_SEL(ec)) & 1)) {
        sm->sticky_mask[kind] = 0;           /* enable bit 0: deassert the sticky write */
        return;
    }
    uint32_t mask = 0, val = 0;
    for (uint32_t i = 0; i < count; i++) {
        uint32_t pin = (base + i) & 31;
        mask |= 1u << pin;
        val |= ((value >> i) & 1u) << pin;
    }
    uint32_t *latch = kind ? &p->pin_oe : &p->pin_out;
    *latch = (*latch & ~mask) | val;
    sm->sticky_val[kind] = val; sm->sticky_mask[kind] = mask;
}

static inline uint32_t bitrev(uint32_t v)
{
    v = ((v >> 1) & 0x55555555u) | ((v & 0x55555555u) << 1);
    v = ((v >> 2) & 0x33333333u) | ((v & 0x33333333u) << 2);
    v = ((v >> 4) & 0x0f0f0f0fu) | ((v & 0x0f0f0f0fu) << 4);
    return __builtin_bswap32(v);
}

static inline int irq_index(uint32_t idx, int smn)
{
    if (idx & 0x10) return (int)((idx & 4) | ((idx + (uint32_t)smn) & 3));
    return (int)(idx & 7);
}

/* ---------------- instruction execution --------------------------------- */
enum { EXEC_DONE, EXEC_STALL, EXEC_JUMPED };

/* Executes `instr` for state machine n.  Returns EXEC_DONE/STALL/JUMPED. */
static int exec_instr(rp2040_t *sys, pio_t *p, int n, uint16_t instr)
{
    pio_sm_t *sm = &p->sm[n];
    uint32_t op = instr >> 13, arg1 = (instr >> 5) & 7, arg2 = instr & 31;
    uint32_t sc = sm->shiftctrl, pc = sm->pinctrl, ec = sm->execctrl;
    sys->gpio_dirty = true;

    switch (op) {
    case 0: {                                                    /* JMP */
        bool take;
        switch (arg1) {
        case 0: take = true; break;
        case 1: take = sm->x == 0; break;
        case 2: take = sm->x != 0; sm->x--; break;
        case 3: take = sm->y == 0; break;
        case 4: take = sm->y != 0; sm->y--; break;
        case 5: take = sm->x != sm->y; break;
        case 6: take = (pio_inputs(sys, p) >> EX_JMP_PIN(ec)) & 1; break;
        default: take = sm->osr_count < SH_PULL_THRESH(sc); break;   /* !OSRE */
        }
        if (take) { sm->pc = (uint8_t)arg2; return EXEC_JUMPED; }
        return EXEC_DONE;
    }
    case 1: {                                                    /* WAIT */
        uint32_t pol = (instr >> 7) & 1, src = (instr >> 5) & 3;
        bool cond;
        switch (src) {
        case 0: cond = ((pio_inputs(sys, p) >> arg2) & 1) == pol; break;
        case 1: cond = ((read_pins(sys, PC_IN_BASE(pc)) >> arg2) & 1) == pol; break;
        case 2: {
            int f = irq_index(arg2, n);
            cond = ((p->irq >> f) & 1) == pol;
            if (cond && pol) { p->irq &= ~(1u << f); sys->irq_dirty = true; }
            break;
        }
        default: cond = true; break;
        }
        return cond ? EXEC_DONE : EXEC_STALL;
    }
    case 2: {                                                    /* IN */
        uint32_t cnt = arg2 ? arg2 : 32, data;
        uint32_t thresh = SH_PUSH_THRESH(sc);
        if (SH_AUTOPUSH(sc) && sm->isr_count >= thresh) {        /* pending autopush */
            if (!rx_push(sm, sm->isr)) { p->fdebug |= 1u << n; return EXEC_STALL; }
            sm->isr = 0; sm->isr_count = 0; sys->irq_dirty = true;
        }
        switch (arg1) {
        case 0: data = read_pins(sys, PC_IN_BASE(pc)); break;
        case 1: data = sm->x; break;
        case 2: data = sm->y; break;
        case 3: data = 0; break;
        case 6: data = sm->isr; break;
        case 7: data = sm->osr; break;
        default: data = 0; break;
        }
        if (cnt < 32) data &= (1u << cnt) - 1;
        if (SH_IN_RIGHT(sc)) sm->isr = cnt == 32 ? data : (sm->isr >> cnt) | (data << (32 - cnt));
        else                 sm->isr = cnt == 32 ? data : (sm->isr << cnt) | data;
        sm->isr_count = (uint8_t)((sm->isr_count + cnt) > 32 ? 32 : sm->isr_count + cnt);
        if (SH_AUTOPUSH(sc) && sm->isr_count >= thresh) {
            if (rx_push(sm, sm->isr)) { sm->isr = 0; sm->isr_count = 0; sys->irq_dirty = true; }
            /* else: push stays pending; next IN/PUSH stalls until there is room */
        }
        return EXEC_DONE;
    }
    case 3: {                                                    /* OUT */
        uint32_t cnt = arg2 ? arg2 : 32, data;
        uint32_t thresh = SH_PULL_THRESH(sc);
        if (SH_AUTOPULL(sc) && sm->osr_count >= thresh) {
            if (!tx_pop(sm, &sm->osr)) { p->fdebug |= 1u << (24 + n); return EXEC_STALL; }
            sm->osr_count = 0; sys->irq_dirty = true;
        }
        if (SH_OUT_RIGHT(sc)) {
            data = cnt == 32 ? sm->osr : sm->osr & ((1u << cnt) - 1);
            sm->osr = cnt == 32 ? 0 : sm->osr >> cnt;
        } else {
            data = cnt == 32 ? sm->osr : sm->osr >> (32 - cnt);
            sm->osr = cnt == 32 ? 0 : sm->osr << cnt;
        }
        sm->osr_count = (uint8_t)((sm->osr_count + cnt) > 32 ? 32 : sm->osr_count + cnt);
        int r = EXEC_DONE;
        switch (arg1) {
        case 0: sm_pin_write(p, sm, 0, PC_OUT_BASE(pc), PC_OUT_COUNT(pc), data, data, true); break;
        case 1: sm->x = data; break;
        case 2: sm->y = data; break;
        case 3: break;
        case 4: sm_pin_write(p, sm, 1, PC_OUT_BASE(pc), PC_OUT_COUNT(pc), data, data, true); break;
        case 5: sm->pc = (uint8_t)(data & 31); r = EXEC_JUMPED; break;
        case 6: sm->isr = data; sm->isr_count = (uint8_t)cnt; break;
        case 7: sm->exec_pending = true; sm->exec_instr = (uint16_t)data; break;
        }
        /* background autopull once the threshold is reached (DS 3.5.4) */
        if (SH_AUTOPULL(sc) && sm->osr_count >= thresh && sm->tx_cnt) {
            tx_pop(sm, &sm->osr); sm->osr_count = 0; sys->irq_dirty = true;
        }
        return r;
    }
    case 4: {                                                    /* PUSH / PULL */
        bool if_x = (instr >> 6) & 1, block = (instr >> 5) & 1;
        if (!(instr & 0x80)) {                                   /* PUSH */
            if (if_x && sm->isr_count < SH_PUSH_THRESH(sc)) return EXEC_DONE;
            if (!rx_push(sm, sm->isr)) {
                if (block) { p->fdebug |= 1u << n; return EXEC_STALL; }  /* RXSTALL */
            }
            sm->isr = 0; sm->isr_count = 0; sys->irq_dirty = true;
            return EXEC_DONE;
        }
        /* PULL */
        if (SH_AUTOPULL(sc) && sm->osr_count < SH_PULL_THRESH(sc)) return EXEC_DONE;  /* no-op when full */
        if (if_x && sm->osr_count < SH_PULL_THRESH(sc)) return EXEC_DONE;
        if (!tx_pop(sm, &sm->osr)) {
            if (block) { p->fdebug |= 1u << (24 + n); return EXEC_STALL; }  /* TXSTALL */
            sm->osr = sm->x;                                     /* non-blocking: copy X */
        }
        sm->osr_count = 0; sys->irq_dirty = true;
        return EXEC_DONE;
    }
    case 5: {                                                    /* MOV */
        uint32_t dst = arg1, opn = (instr >> 3) & 3, src = instr & 7, data;
        switch (src) {
        case 0: data = read_pins(sys, PC_IN_BASE(pc)); break;
        case 1: data = sm->x; break;
        case 2: data = sm->y; break;
        case 3: data = 0; break;
        case 5: {                                                /* STATUS */
            uint32_t lvl = EX_STATUS_SEL(ec) ? sm->rx_cnt : sm->tx_cnt;
            data = lvl < EX_STATUS_N(ec) ? 0xffffffffu : 0;
            break;
        }
        case 6: data = sm->isr; break;
        case 7: data = sm->osr; break;
        default: data = 0; break;
        }
        if (opn == 1) data = ~data;
        else if (opn == 2) data = bitrev(data);
        switch (dst) {
        case 0: sm_pin_write(p, sm, 0, PC_OUT_BASE(pc), PC_OUT_COUNT(pc), data, data, false); break;
        case 1: sm->x = data; break;
        case 2: sm->y = data; break;
        case 4: sm->exec_pending = true; sm->exec_instr = (uint16_t)data; return EXEC_DONE;
        case 5: sm->pc = (uint8_t)(data & 31); return EXEC_JUMPED;
        case 6: sm->isr = data; sm->isr_count = 0; break;
        case 7: sm->osr = data; sm->osr_count = 0; break;
        default: break;
        }
        return EXEC_DONE;
    }
    case 6: {                                                    /* IRQ */
        bool clr = (instr >> 6) & 1, wait = (instr >> 5) & 1;
        int f = irq_index(arg2, n);
        if (clr) { p->irq &= ~(1u << f); sys->irq_dirty = true; return EXEC_DONE; }
        if (sm->stalled && wait) {                                /* waiting for clear */
            return ((p->irq >> f) & 1) ? EXEC_STALL : EXEC_DONE;
        }
        p->irq |= 1u << f; sys->irq_dirty = true;
        return wait ? EXEC_STALL : EXEC_DONE;
    }
    default: {                                                   /* SET */
        switch (arg1) {
        case 0: sm_pin_write(p, sm, 0, PC_SET_BASE(pc), PC_SET_COUNT(pc), arg2, 0, false); break;
        case 1: sm->x = arg2; break;
        case 2: sm->y = arg2; break;
        case 4: sm_pin_write(p, sm, 1, PC_SET_BASE(pc), PC_SET_COUNT(pc), arg2, 0, false); break;
        default: break;
        }
        return EXEC_DONE;
    }
    }
}

/* Decode delay / side-set field (DS 3.5.1) */
static void decode_ds(const pio_sm_t *sm, uint16_t instr, bool *side_valid, uint32_t *side_val,
                      uint32_t *side_bits, uint32_t *delay)
{
    uint32_t f = (instr >> 8) & 31;
    uint32_t ssc = PC_SIDESET_COUNT(sm->pinctrl);
    uint32_t dbits = 5 - ssc;
    *delay = f & ((1u << dbits) - 1);
    *side_valid = false; *side_val = 0; *side_bits = 0;
    if (!ssc) return;
    uint32_t top = f >> dbits;
    if (EX_SIDE_EN(sm->execctrl)) {
        *side_valid = (top >> (ssc - 1)) & 1;
        *side_bits = ssc - 1;
        *side_val = top & ((1u << (ssc - 1)) - 1);
    } else {
        *side_valid = true; *side_bits = ssc; *side_val = top;
    }
}

static void sm_tick(rp2040_t *sys, pio_t *p, int n)
{
    pio_sm_t *sm = &p->sm[n];
    if (sm->delay) { sm->delay--; return; }

    bool from_exec = sm->exec_pending;
    uint16_t instr = from_exec ? sm->exec_instr : p->imem[sm->pc];
    bool sv; uint32_t sval, sbits, delay;
    decode_ds(sm, instr, &sv, &sval, &sbits, &delay);

    sm->exec_pending = false;
    int r = exec_instr(sys, p, n, instr);

    /* side-set is asserted on the first cycle of the instruction, even if it stalls */
    if (sv && sbits) {
        uint32_t *latch = EX_SIDE_PINDIR(sm->execctrl) ? &p->pin_oe : &p->pin_out;
        write_pins(p, latch, PC_SIDESET_BASE(sm->pinctrl), sbits, sval);
    }

    sm->settled = r == EXEC_STALL;
    if (r == EXEC_STALL) {
        sm->stalled = true;
        if (from_exec) { sm->exec_pending = true; sm->exec_instr = instr; }
        return;
    }
    sm->stalled = false;
    /* OUT/MOV EXEC: the delay of the EXEC-ing instruction is ignored (DS 3.4.5.2) */
    if (!sm->exec_pending) sm->delay = delay;
    if (r == EXEC_JUMPED) return;
    if (from_exec) return;                       /* injected instructions do not advance PC */
    if (sm->pc == EX_WRAP_TOP(sm->execctrl)) sm->pc = (uint8_t)EX_WRAP_BOT(sm->execctrl);
    else sm->pc = (sm->pc + 1) & 31;
}

void pio_step(rp2040_t *sys, int idx)
{
    pio_t *p = &sys->pio[idx];
    uint32_t en = p->ctrl & 0xf;
    if (!en) return;
    for (int n = 0; n < 4; n++) {
        if (!(en >> n & 1)) continue;
        pio_sm_t *sm = &p->sm[n];
        uint32_t div = sm->clkdiv >> 8;            /* 16.8 fixed point */
        if ((div >> 8) == 0) div = 65536u << 8 | (div & 0xff);
        if (div != 256) {
            sm->div_acc += 256;
            if (sm->div_acc < div) continue;
            sm->div_acc -= div;
        }
        if (EX_OUT_STICKY(sm->execctrl)) {          /* re-assert the latest write */
            p->pin_out = (p->pin_out & ~sm->sticky_mask[0]) | sm->sticky_val[0];
            p->pin_oe  = (p->pin_oe  & ~sm->sticky_mask[1]) | sm->sticky_val[1];
        }
        sm_tick(sys, p, n);
    }
}

/* Every enabled state machine is stalled, with no delay pending, on an
   instruction it has already retried once with nothing touching the block
   since.  A stalled instruction has no effect until its condition changes
   (FIFO level, IRQ flag, pin), and none of those can change while the
   cores leave PIO alone, DMA is idle, the pins are stable and the other
   state machines are frozen too.  So the per-cycle ticks are no-ops apart
   from the clock dividers, which pio_skip() advances in closed form. */
bool pio_frozen(const pio_t *p)
{
    uint32_t en = p->ctrl & 0xf;
    for (int n = 0; n < 4; n++)
        if ((en >> n & 1) && !(p->sm[n].settled && p->sm[n].delay == 0)) return false;
    return true;
}

void pio_skip(pio_t *p, uint32_t en, uint64_t cycles)
{
    for (int n = 0; n < 4; n++) {
        if (!(en >> n & 1)) continue;
        pio_sm_t *sm = &p->sm[n];
        uint32_t div = sm->clkdiv >> 8;
        if ((div >> 8) == 0) div = 65536u << 8 | (div & 0xff);
        if (div != 256)    /* acc += 256 per cycle, -= div on each tick: acc < div always */
            sm->div_acc = (uint32_t)(((uint64_t)sm->div_acc + 256u * cycles) % div);
    }
}

/* ---------------- interrupts & DREQ ------------------------------------- */
static uint32_t pio_intr(const pio_t *p)
{
    uint32_t v = (p->irq & 0xf) << 8;
    for (int n = 0; n < 4; n++) {
        const pio_sm_t *sm = &p->sm[n];
        if (sm->rx_cnt) v |= 1u << n;
        if (sm->tx_cnt < tx_depth(sm)) v |= 1u << (4 + n);
    }
    return v;
}

bool pio_irq(rp2040_t *sys, int idx, int line)
{
    pio_t *p = &sys->pio[idx];
    return ((pio_intr(p) | p->intf[line]) & p->inte[line]) != 0;
}

bool pio_dreq(rp2040_t *sys, int idx, int dreq)
{
    pio_sm_t *sm = &sys->pio[idx].sm[dreq & 3];
    if (dreq < 4) return sm->tx_cnt < tx_depth(sm);
    return sm->rx_cnt > 0;
}

/* ---------------- registers (DS 3.7) ------------------------------------ */
uint32_t pio_read(rp2040_t *sys, int idx, uint32_t off)
{
    pio_t *p = &sys->pio[idx];
    for (int n = 0; n < 4; n++) p->sm[n].settled = false;
    switch (off) {
    case 0x000: return p->ctrl & 0xf;
    case 0x004: {                                          /* FSTAT */
        uint32_t v = 0;
        for (int n = 0; n < 4; n++) {
            pio_sm_t *sm = &p->sm[n];
            if (sm->rx_cnt >= rx_depth(sm)) v |= 1u << n;
            if (!sm->rx_cnt) v |= 1u << (8 + n);
            if (sm->tx_cnt >= tx_depth(sm)) v |= 1u << (16 + n);
            if (!sm->tx_cnt) v |= 1u << (24 + n);
        }
        return v;
    }
    case 0x008: return p->fdebug;
    case 0x00c: {                                          /* FLEVEL */
        uint32_t v = 0;
        for (int n = 0; n < 4; n++)
            v |= ((uint32_t)p->sm[n].tx_cnt & 15) << (8 * n) | ((uint32_t)p->sm[n].rx_cnt & 15) << (8 * n + 4);
        return v;
    }
    case 0x020: case 0x024: case 0x028: case 0x02c: {     /* RXFn */
        pio_sm_t *sm = &p->sm[(off - 0x20) >> 2];
        if (!sm->rx_cnt) { p->fdebug |= 1u << (8 + ((off - 0x20) >> 2)); return 0; }  /* RXUNDER */
        uint32_t v = sm->rxf[sm->rx_rd];
        sm->rx_rd = (sm->rx_rd + 1) & 7; sm->rx_cnt--;
        sys->irq_dirty = true;
        return v;
    }
    case 0x030: return p->irq;
    case 0x038: return p->input_sync_bypass;
    case 0x03c: return p->pin_out;                         /* DBG_PADOUT */
    case 0x040: return p->pin_oe;                          /* DBG_PADOE */
    case 0x044: return 0x00200404u;                        /* DBG_CFGINFO: 32 instr, 4 SM, depth 4 */
    case 0x128: return pio_intr(p);
    case 0x12c: return p->inte[0];
    case 0x130: return p->intf[0];
    case 0x134: return (pio_intr(p) | p->intf[0]) & p->inte[0];
    case 0x138: return p->inte[1];
    case 0x13c: return p->intf[1];
    case 0x140: return (pio_intr(p) | p->intf[1]) & p->inte[1];
    default: break;
    }
    if (off >= 0x0c8 && off < 0x128) {
        pio_sm_t *sm = &p->sm[(off - 0xc8) / 0x18];
        switch ((off - 0xc8) % 0x18) {
        case 0x00: return sm->clkdiv;
        case 0x04: return (sm->execctrl & ~EX_STALLED) | (sm->stalled && sm->exec_pending ? EX_STALLED : 0);
        case 0x08: return sm->shiftctrl;
        case 0x0c: return sm->pc;
        case 0x10: return sm->exec_pending ? sm->exec_instr : p->imem[sm->pc];
        case 0x14: return sm->pinctrl;
        }
    }
    return 0;
}

void pio_write(rp2040_t *sys, int idx, uint32_t off, uint32_t v)
{
    pio_t *p = &sys->pio[idx];
    for (int n = 0; n < 4; n++) p->sm[n].settled = false;
    sys->irq_dirty = true;
    switch (off) {
    case 0x000:                                            /* CTRL */
        for (int n = 0; n < 4; n++) {
            if (v >> (4 + n) & 1) sm_restart(&p->sm[n]);
            if (v >> (8 + n) & 1) p->sm[n].div_acc = 0;
        }
        p->ctrl = v & 0xf;
        return;
    case 0x008: p->fdebug &= ~v; return;                   /* W1C */
    case 0x010: case 0x014: case 0x018: case 0x01c: {     /* TXFn */
        int n = (int)(off - 0x10) >> 2;
        pio_sm_t *sm = &p->sm[n];
        if (sm->tx_cnt >= tx_depth(sm)) { p->fdebug |= 1u << (16 + n); return; }  /* TXOVER */
        sm->txf[(sm->tx_rd + sm->tx_cnt) & 7] = v; sm->tx_cnt++;
        return;
    }
    case 0x030: p->irq &= ~(v & 0xff); return;             /* IRQ: W1C */
    case 0x034: p->irq |= v & 0xff; return;                /* IRQ_FORCE */
    case 0x038: p->input_sync_bypass = v; return;
    case 0x12c: p->inte[0] = v & 0xfff; return;
    case 0x130: p->intf[0] = v & 0xfff; return;
    case 0x138: p->inte[1] = v & 0xfff; return;
    case 0x13c: p->intf[1] = v & 0xfff; return;
    default: break;
    }
    if (off >= 0x048 && off < 0x0c8) { p->imem[(off - 0x48) >> 2] = (uint16_t)v; return; }
    if (off >= 0x0c8 && off < 0x128) {
        int n = (int)(off - 0xc8) / 0x18;
        pio_sm_t *sm = &p->sm[n];
        switch ((off - 0xc8) % 0x18) {
        case 0x00: sm->clkdiv = v & 0xffffff00u; break;
        case 0x04: sm->execctrl = v & 0x7fffff9fu; break;
        case 0x08: {
            uint32_t old = sm->shiftctrl;
            sm->shiftctrl = v & 0xffff0000u;
            if ((old ^ v) & 0xc0000000u) { sm->tx_cnt = sm->rx_cnt = 0; sm->tx_rd = sm->rx_rd = 0; }
            break;
        }
        case 0x10: {                                       /* SMn_INSTR: execute now */
            sm->exec_pending = true; sm->exec_instr = (uint16_t)v;
            sm->delay = 0;
            sm_tick(sys, p, n);
            break;
        }
        case 0x14: sm->pinctrl = v; break;
        }
    }
}

/* ---------------- disassembler (used by tracing and the docs) ----------- */
int pio_disassemble(uint16_t instr, uint32_t ssc, bool side_en, char *buf, size_t n)
{
    static const char *jc[] = { "", "!x, ", "x--, ", "!y, ", "y--, ", "x!=y, ", "pin, ", "!osre, " };
    static const char *insrc[] = { "pins", "x", "y", "null", "?", "?", "isr", "osr" };
    static const char *outdst[] = { "pins", "x", "y", "null", "pindirs", "pc", "isr", "exec" };
    static const char *movdst[] = { "pins", "x", "y", "?", "exec", "pc", "isr", "osr" };
    static const char *movsrc[] = { "pins", "x", "y", "null", "?", "status", "isr", "osr" };
    static const char *setdst[] = { "pins", "x", "y", "?", "pindirs", "?", "?", "?" };
    uint32_t a1 = (instr >> 5) & 7, a2 = instr & 31;
    int len = 0;
    switch (instr >> 13) {
    case 0: len = snprintf(buf, n, "jmp %s%u", jc[a1], a2); break;
    case 1: {
        static const char *ws[] = { "gpio", "pin", "irq", "?" };
        len = snprintf(buf, n, "wait %u %s %u%s", (instr >> 7) & 1, ws[(instr >> 5) & 3], a2 & 0xf,
                       ((instr >> 5) & 3) == 2 && (a2 & 0x10) ? " rel" : "");
        break;
    }
    case 2: len = snprintf(buf, n, "in %s, %u", insrc[a1], a2 ? a2 : 32); break;
    case 3: len = snprintf(buf, n, "out %s, %u", outdst[a1], a2 ? a2 : 32); break;
    case 4:
        if (instr & 0x80) len = snprintf(buf, n, "pull%s %s", (instr & 0x40) ? " ifempty" : "", (instr & 0x20) ? "block" : "noblock");
        else len = snprintf(buf, n, "push%s %s", (instr & 0x40) ? " iffull" : "", (instr & 0x20) ? "block" : "noblock");
        break;
    case 5: {
        uint32_t o = (instr >> 3) & 3;
        if (instr == 0xa042) { len = snprintf(buf, n, "nop"); break; }
        len = snprintf(buf, n, "mov %s, %s%s", movdst[a1], o == 1 ? "~" : o == 2 ? "::" : "", movsrc[instr & 7]);
        break;
    }
    case 6:
        len = snprintf(buf, n, "irq %s%u%s", (instr & 0x40) ? "clear " : (instr & 0x20) ? "wait " : "",
                       a2 & 7, (a2 & 0x10) ? " rel" : "");
        break;
    default: len = snprintf(buf, n, "set %s, %u", setdst[a1], a2); break;
    }
    uint32_t f = (instr >> 8) & 31, dbits = 5 - ssc;
    uint32_t delay = f & ((1u << dbits) - 1);
    if (ssc) {
        uint32_t top = f >> dbits;
        bool valid = side_en ? (top >> (ssc - 1)) & 1 : true;
        uint32_t val = side_en ? top & ((1u << (ssc - 1)) - 1) : top;
        if (valid && len >= 0 && (size_t)len < n) len += snprintf(buf + len, n - (size_t)len, " side %u", val);
    }
    if (delay && len >= 0 && (size_t)len < n) len += snprintf(buf + len, n - (size_t)len, " [%u]", delay);
    return len;
}
