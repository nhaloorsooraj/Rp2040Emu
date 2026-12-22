/*
 * cpu.c - ARM Cortex-M0+ (ARMv6-M) core: Thumb instruction set, exception
 * model, NVIC, SCB and SysTick.
 *
 * Reference: ARMv6-M Architecture Reference Manual (DDI 0419), chapters A6
 * (Thumb instruction details), B1 (system level programmers' model) and
 * B3 (system address map).  Cycle counts follow the Cortex-M0+ TRM (DDI 0484)
 * table 3-1 with the RP2040's single-cycle multiplier and single-cycle IOPORT.
 */
#include "rp2040.h"
#include <string.h>

#define EXC_NMI       2
#define EXC_HARDFAULT 3
#define EXC_SVCALL    11
#define EXC_PENDSV    14
#define EXC_SYSTICK   15
#define EXC_IRQ0      16

/* ------------------------------------------------------------------------ */
/* Memory access helpers                                                    */
/* ------------------------------------------------------------------------ */
static inline bool privileged(const cpu_t *c) { return c->ipsr != 0 || !(c->control & 1); }

/* ARMv6-M PMSAv6 MPU check (ARMv6-M ARM B3.5).  Returns true if allowed. */
static bool mpu_allows(cpu_t *c, uint32_t a, bool write, bool exec)
{
    if (!(c->mpu_ctrl & 1)) return true;
    if (a >= 0xe0000000u) return true;                       /* PPB: always default map */
    if ((c->exc_active & ((1ull << EXC_HARDFAULT) | (1ull << EXC_NMI))) && !(c->mpu_ctrl & 2)) return true;
    bool priv = privileged(c);
    for (int i = 7; i >= 0; i--) {
        uint32_t rasr = c->mpu_rasr[i];
        if (!(rasr & 1)) continue;
        uint32_t size = ((rasr >> 1) & 31) + 1;               /* region is 2^size bytes */
        if (size < 8) continue;
        uint32_t base = size >= 32 ? 0 : c->mpu_rbar[i] & ~((1u << size) - 1) & ~0xffu;
        if (size < 32 && (a - base) >= (1u << size)) continue;
        if (size >= 8) {                                      /* sub-region disable */
            uint32_t sub = size >= 32 ? (a >> 29) : ((a - base) >> (size - 3)) & 7;
            if ((rasr >> (8 + sub)) & 1) continue;
        }
        uint32_t ap = (rasr >> 24) & 7;
        if (exec && (rasr & (1u << 28))) return false;
        switch (ap) {
        case 0: return false;
        case 1: return priv;
        case 2: return priv || !write;
        case 3: return true;
        case 5: return priv && !write;
        case 6: case 7: return !write;
        default: return false;
        }
    }
    return priv && (c->mpu_ctrl & 4);                         /* PRIVDEFENA */
}

static inline bool access_ok(cpu_t *c, uint32_t a, bool write, bool exec)
{
    if (a >= 0xe0000000u && !privileged(c)) return false;   /* PPB is privileged-only */
    return !(c->mpu_ctrl & 1) || mpu_allows(c, a, write, exec);
}

static inline uint32_t mem_read(cpu_t *c, uint32_t a, int size)
{
    uint32_t v = 0;
    if (a & (uint32_t)(size - 1)) {            /* ARMv6-M: no unaligned access */
        c->fault = true; c->fault_addr = a; return 0;
    }
    if (!access_ok(c, a, false, false)) { c->fault = true; c->fault_addr = a; return 0; }
    if ((a >> 24) - 0x10u < 4u) c->wait += xip_cache_access(c->sys, a);
    if (!bus_read(c->sys, c->id, a, size, &v)) { c->fault = true; c->fault_addr = a; }
    return v;
}

static inline void mem_write(cpu_t *c, uint32_t a, int size, uint32_t v)
{
    if (a & (uint32_t)(size - 1)) { c->fault = true; c->fault_addr = a; return; }
    if (!access_ok(c, a, true, false)) { c->fault = true; c->fault_addr = a; return; }
    if (!bus_write(c->sys, c->id, a, size, v)) { c->fault = true; c->fault_addr = a; }
}

static inline __attribute__((always_inline)) uint16_t fetch16(cpu_t *c, uint32_t a)
{
    if (c->mpu_ctrl & 1) {
        if (!mpu_allows(c, a, false, true)) { c->fault = true; c->fault_addr = a; return 0; }
    }
    rp2040_t *sys = c->sys;
    uint32_t top = a >> 24;
    if (top - 0x10u < 4u) {
        if (c->fetch_ok && c->fetch_pc == a) c->fetch_ok = false;   /* wait already taken */
        else c->wait += xip_cache_access(sys, a);
        const uint8_t *f = &sys->flash[a & 0x00ffffffu & (sys->flash_size - 1)];   /* a is even */
        return (uint16_t)(f[0] | (f[1] << 8));
    }
    if (top == 0x20) {                         /* striped SRAM: the common RAM alias */
        uint32_t o = a & 0x00ffffffu;
        if (o < 0x40000u) {
            const uint8_t *m = &sys->sram[((o >> 2) & 3) * 0x10000u + ((o >> 4) << 2) + (o & 3)];
            return (uint16_t)(m[0] | (m[1] << 8));
        }
    }
    uint8_t *p = bus_ptr(sys, a, 2);
    if (p) return (uint16_t)(p[0] | (p[1] << 8));
    uint32_t v = 0;
    if (a >= 0xe0000000u || !bus_read(c->sys, c->id, a, 2, &v)) { c->fault = true; c->fault_addr = a; }
    return (uint16_t)v;
}

/* ------------------------------------------------------------------------ */
/* Stack pointer banking                                                    */
/* ------------------------------------------------------------------------ */
static void sp_select(cpu_t *c, bool use_psp)
{
    if (use_psp == c->psp_active) return;
    if (c->psp_active) c->psp = c->r[13]; else c->msp = c->r[13];
    c->r[13] = use_psp ? c->psp : c->msp;
    c->psp_active = use_psp;
}

static uint32_t get_msp(cpu_t *c) { return c->psp_active ? c->msp : c->r[13]; }
static uint32_t get_psp(cpu_t *c) { return c->psp_active ? c->r[13] : c->psp; }
static void set_msp(cpu_t *c, uint32_t v) { v &= ~3u; if (c->psp_active) c->msp = v; else c->r[13] = v; }
static void set_psp(cpu_t *c, uint32_t v) { v &= ~3u; if (c->psp_active) c->r[13] = v; else c->psp = v; }

static uint32_t xpsr(const cpu_t *c)
{
    return ((uint32_t)c->n << 31) | ((uint32_t)c->z << 30) | ((uint32_t)c->c << 29) |
           ((uint32_t)c->v << 28) | (1u << 24) | c->ipsr;
}

/* ------------------------------------------------------------------------ */
/* Reset                                                                    */
/* ------------------------------------------------------------------------ */
void cpu_reset(cpu_t *c)
{
    rp2040_t *sys = c->sys; int id = c->id;
    memset(c, 0, sizeof *c);
    c->sys = sys; c->id = id;
    c->state = CPU_RUN;
    c->irq_check = true;
}

void cpu_set_pc(cpu_t *c, uint32_t pc) { c->r[15] = pc & ~1u; }

void cpu_boot_from_vector(cpu_t *c, uint32_t vtor)
{
    uint32_t sp = bus_peek32(c->sys, vtor), pc = bus_peek32(c->sys, vtor + 4);
    c->vtor = vtor;
    c->psp_active = false; c->control = 0; c->ipsr = 0;
    c->r[13] = c->msp = sp & ~3u;
    c->r[14] = 0xffffffffu;
    cpu_set_pc(c, pc);
    c->state = CPU_RUN;
}

/* ------------------------------------------------------------------------ */
/* Exception model (ARMv6-M ARM B1.5)                                       */
/* ------------------------------------------------------------------------ */
static int exc_prio(const cpu_t *c, int n)
{
    if (n == EXC_NMI) return -2;
    if (n == EXC_HARDFAULT) return -1;
    return c->prio[n] & 0xc0;   /* M0+ implements 2 priority bits [7:6] */
}

static int exec_priority(const cpu_t *c)
{
    int p = 256;
    uint64_t a = c->exc_active;
    while (a) {
        int n = __builtin_ctzll(a);
        a &= a - 1;
        int q = exc_prio(c, n);
        if (q < p) p = q;
    }
    if (c->primask && p > 0) p = 0;
    return p;
}

/* highest-priority pending exception that is enabled, or -1 */
static int pending_exception(const cpu_t *c, int *prio_out)
{
    uint64_t p = c->exc_pending & (0xffffull | ((uint64_t)c->nvic_enable << 16));
    int best = -1, bp = 1000;
    while (p) {
        int n = __builtin_ctzll(p);
        p &= p - 1;
        int q = exc_prio(c, n);
        if (q < bp) { bp = q; best = n; }
    }
    if (prio_out) *prio_out = bp;
    return best;
}

static void push_frame(cpu_t *c, uint32_t ret_addr)
{
    uint32_t sp = c->r[13];
    uint32_t align = (sp & 4) ? 1 : 0;
    sp = (sp - 0x20) & ~4u;
    c->r[13] = sp;
    mem_write(c, sp + 0x00, 4, c->r[0]);
    mem_write(c, sp + 0x04, 4, c->r[1]);
    mem_write(c, sp + 0x08, 4, c->r[2]);
    mem_write(c, sp + 0x0c, 4, c->r[3]);
    mem_write(c, sp + 0x10, 4, c->r[12]);
    mem_write(c, sp + 0x14, 4, c->r[14]);
    mem_write(c, sp + 0x18, 4, ret_addr);
    mem_write(c, sp + 0x1c, 4, (xpsr(c) & ~(1u << 9)) | (align << 9));
}

static void lockup(cpu_t *c, const char *why)
{
    c->state = CPU_LOCKUP; c->sys->fast_break = true;
    rp2040_stop(c->sys, 3, "core%d LOCKUP: %s (pc=%08x)", c->id, why, c->r[15]);
}

static void exception_entry(cpu_t *c, int n, uint32_t ret_addr)
{
    push_frame(c, ret_addr);
    if (c->fault) { c->fault = false; lockup(c, "fault during exception stacking"); return; }
    if (c->ipsr) c->r[14] = 0xfffffff1u;
    else c->r[14] = (c->control & 2) ? 0xfffffffdu : 0xfffffff9u;
    c->ipsr = (uint32_t)n;
    c->control &= ~2u;
    sp_select(c, false);
    c->exc_pending &= ~(1ull << n);
    c->exc_active |= 1ull << n;
    uint32_t vec = mem_read(c, c->vtor + 4u * (uint32_t)n, 4);
    if (c->fault) { c->fault = false; lockup(c, "vector fetch fault"); return; }
    cpu_set_pc(c, vec);
    c->event_reg = true;
    c->irq_check = true;
}

static void raise_hardfault(cpu_t *c, uint32_t ret_addr, const char *why)
{
    if (c->exc_active & ((1ull << EXC_HARDFAULT) | (1ull << EXC_NMI))) { lockup(c, why); return; }
    if (c->sys->trace) fprintf(stderr, "[core%d] HardFault: %s at pc=%08x addr=%08x\n",
                               c->id, why, ret_addr, c->fault_addr);
    exception_entry(c, EXC_HARDFAULT, ret_addr);
}

static int pending_exception(const cpu_t *c, int *prio_out);
static int exec_priority(const cpu_t *c);

static void exception_return(cpu_t *c, uint32_t exc_return)
{
    int n = (int)c->ipsr;
    if ((exc_return & 0xf) != 0x1 && (exc_return & 0xf) != 0x9 && (exc_return & 0xf) != 0xd) {
        lockup(c, "invalid EXC_RETURN"); return;
    }
    c->exc_active &= ~(1ull << n);
    /* a level-sensitive IRQ that is still asserted becomes pending again */
    if (n >= EXC_IRQ0 && (c->irq_lines >> (n - EXC_IRQ0) & 1)) c->exc_pending |= 1ull << n;
    /* NMI routed from SYSCFG is also level-sensitive */
    if (n == EXC_NMI && c->nmi_line) c->exc_pending |= 1ull << EXC_NMI;

    /* Tail-chaining (ARMv6-M ARM B1.5.12): if a pending exception would preempt
       the context we are returning to, enter it directly; the stack frame stays. */
    {
        int p, m = pending_exception(c, &p);
        int ret_prio = exec_priority(c);
        if (m >= 0 && p < ret_prio) {
            c->ipsr = (uint32_t)m;
            c->exc_pending &= ~(1ull << m);
            c->exc_active |= 1ull << m;
            c->r[14] = exc_return;
            uint32_t vec = mem_read(c, c->vtor + 4u * (uint32_t)m, 4);
            if (c->fault) { c->fault = false; lockup(c, "vector fetch fault"); return; }
            cpu_set_pc(c, vec);
            c->event_reg = true;
            c->wait += 6;                    /* tail-chain latency */
            c->irq_check = true;
            return;
        }
    }
    switch (exc_return & 0xf) {
    case 0x1: c->control &= ~2u; sp_select(c, false); break;           /* handler, MSP */
    case 0x9: c->control &= ~2u; sp_select(c, false); break;           /* thread, MSP  */
    default:  c->control |= 2u;  sp_select(c, true);  break;           /* thread, PSP  */
    }
    uint32_t sp = c->r[13];
    c->r[0]  = mem_read(c, sp + 0x00, 4);
    c->r[1]  = mem_read(c, sp + 0x04, 4);
    c->r[2]  = mem_read(c, sp + 0x08, 4);
    c->r[3]  = mem_read(c, sp + 0x0c, 4);
    c->r[12] = mem_read(c, sp + 0x10, 4);
    c->r[14] = mem_read(c, sp + 0x14, 4);
    uint32_t pc  = mem_read(c, sp + 0x18, 4);
    uint32_t psr = mem_read(c, sp + 0x1c, 4);
    if (c->fault) { c->fault = false; lockup(c, "fault during unstacking"); return; }
    c->r[13] = sp + 0x20 + ((psr >> 9 & 1) ? 4 : 0);
    c->n = psr >> 31 & 1; c->z = psr >> 30 & 1; c->c = psr >> 29 & 1; c->v = psr >> 28 & 1;
    c->ipsr = (exc_return & 0xf) == 0x1 ? (psr & 0x3f) : 0;
    if ((exc_return & 0xf) != 0x1 && (psr & 0x3f)) c->ipsr = 0;
    cpu_set_pc(c, pc);
    c->irq_check = true;
    c->wait += 9;                            /* unstacking */
    if ((c->scr & 2) && c->ipsr == 0 && !c->exc_active) {   /* SLEEPONEXIT */
        c->state = CPU_SLEEP; c->sleep_is_wfe = false; c->sys->fast_break = true;
    }
}

/* Write to PC from BX / POP / LDM: handles EXC_RETURN */
static void branch_write_pc(cpu_t *c, uint32_t target)
{
    if (c->ipsr && (target & 0xf0000000u) == 0xf0000000u) { exception_return(c, target); return; }
    if (!(target & 1)) { /* ARMv6-M is Thumb-only: clearing T bit faults */
        c->fault = true; c->fault_addr = target;
    }
    cpu_set_pc(c, target);
}

/* Return from a native (HLE) ROM routine: behaves like BX LR */
void cpu_return_to(cpu_t *c, uint32_t target)
{
    uint32_t pc = c->r[15];
    branch_write_pc(c, target);
    if (c->fault) { c->fault = false; raise_hardfault(c, pc, "return to ARM state"); }
}

bool cpu_wants_wake(cpu_t *c)
{
    /* WFI wakes on any pending enabled exception that would preempt if
       PRIMASK were clear; WFE additionally on the event register. */
    int p;
    int n = pending_exception(c, &p);
    int ep = 256;
    uint64_t a = c->exc_active;
    while (a) { int k = __builtin_ctzll(a); a &= a - 1; int q = exc_prio(c, k); if (q < ep) ep = q; }
    if (n >= 0 && p < ep) return true;
    if ((c->scr & 0x10) && c->exc_pending) return true;    /* SEVONPEND */
    return false;
}

void cpu_signal_event(rp2040_t *sys)
{
    for (int i = 0; i < 2; i++) sys->core[i].event_reg = true;
    sys->fast_break = true;
}

/* ------------------------------------------------------------------------ */
/* Arithmetic helpers                                                       */
/* ------------------------------------------------------------------------ */
static inline uint32_t add_with_carry(cpu_t *c, uint32_t x, uint32_t y, uint32_t carry, bool setflags)
{
    uint64_t u = (uint64_t)x + y + carry;
    int64_t  s = (int64_t)(int32_t)x + (int32_t)y + (int32_t)carry;
    uint32_t r = (uint32_t)u;
    if (setflags) {
        c->n = r >> 31; c->z = r == 0;
        c->c = (u >> 32) & 1;
        c->v = (int64_t)(int32_t)r != s;
    }
    return r;
}

static inline void nz(cpu_t *c, uint32_t r) { c->n = r >> 31; c->z = r == 0; }

static inline bool cond_pass(cpu_t *c, uint32_t cond)
{
    bool r;
    switch (cond >> 1) {
    case 0: r = c->z; break;
    case 1: r = c->c; break;
    case 2: r = c->n; break;
    case 3: r = c->v; break;
    case 4: r = c->c && !c->z; break;
    case 5: r = c->n == c->v; break;
    case 6: r = !c->z && c->n == c->v; break;
    default: r = true; break;
    }
    if ((cond & 1) && cond != 0xf) r = !r;
    return r;
}

/* shift helpers returning carry */
static uint32_t shift_lsl(uint32_t v, uint32_t n, bool *carry)
{
    if (n == 0) return v;
    if (n < 32) { *carry = (v >> (32 - n)) & 1; return v << n; }
    *carry = n == 32 ? (v & 1) : 0; return 0;
}
static uint32_t shift_lsr(uint32_t v, uint32_t n, bool *carry)
{
    if (n == 0) return v;
    if (n < 32) { *carry = (v >> (n - 1)) & 1; return v >> n; }
    *carry = n == 32 ? (v >> 31) : 0; return 0;
}
static uint32_t shift_asr(uint32_t v, uint32_t n, bool *carry)
{
    if (n == 0) return v;
    if (n < 32) { *carry = (v >> (n - 1)) & 1; return (uint32_t)((int32_t)v >> n); }
    *carry = v >> 31; return (v >> 31) ? 0xffffffffu : 0;
}
static uint32_t shift_ror(uint32_t v, uint32_t n, bool *carry)
{
    if (n == 0) return v;
    n &= 31;
    uint32_t r = n ? (v >> n) | (v << (32 - n)) : v;
    *carry = r >> 31;
    return r;
}

/* ------------------------------------------------------------------------ */
/* Special registers (MRS/MSR, ARMv6-M ARM B5.2)                            */
/* ------------------------------------------------------------------------ */
static uint32_t read_special(cpu_t *c, uint32_t sysm)
{
    switch (sysm) {
    case 0: case 1: case 2: case 3: case 5: case 6: case 7: {
        uint32_t v = 0;
        if (!(sysm & 4)) v |= xpsr(c) & 0xf0000000u;      /* APSR */
        if (sysm & 1) v |= c->ipsr;                       /* IPSR */
        return v;
    }
    case 8:  return get_msp(c);
    case 9:  return get_psp(c);
    case 16: return c->primask & 1;
    case 20: return c->control & 3;
    default: return 0;
    }
}

static void write_special(cpu_t *c, uint32_t sysm, uint32_t v)
{
    if (!privileged(c) && sysm > 3) return;      /* unprivileged: only APSR writable */
    switch (sysm) {
    case 0: case 1: case 2: case 3:
        c->n = v >> 31; c->z = v >> 30 & 1; c->c = v >> 29 & 1; c->v = v >> 28 & 1; break;
    case 8:  set_msp(c, v); break;
    case 9:  set_psp(c, v); break;
    case 16: c->primask = v & 1; c->irq_check = true; break;
    case 20:
        if (c->ipsr == 0) {               /* SPSEL only writable in thread mode */
            c->control = v & 3;
            sp_select(c, (v & 2) != 0);
        } else c->control = (c->control & 2) | (v & 1);
        break;
    default: break;
    }
}

/* ------------------------------------------------------------------------ */
/* Instruction execution                                                    */
/* ------------------------------------------------------------------------ */
/* Executes one instruction at c->r[15]; returns cycle count. */
static int execute(cpu_t *c)
{
    uint32_t pc = c->r[15];
    c->wait = 0;
    uint16_t op = fetch16(c, pc);
    if (c->fault) { c->fault = false; raise_hardfault(c, pc, "instruction fetch"); return 1; }

    uint32_t *r = c->r;
    uint32_t pcv = pc + 4;                /* value of PC as an operand */
    uint32_t next = pc + 2;
    int cyc = 1;
    bool carry;
#define REG(n) ((n) == 15 ? pcv : r[n])

    switch (op >> 12) {
    case 0x0: case 0x1: {
        uint32_t sub = (op >> 11) & 3;
        uint32_t rd = op & 7, rm = (op >> 3) & 7, imm5 = (op >> 6) & 31;
        if (sub == 3) {                                   /* ADD/SUB reg/imm3 */
            uint32_t rn = (op >> 3) & 7;
            uint32_t opnd = (op & 0x400) ? (op >> 6 & 7) : r[(op >> 6) & 7];
            if (op & 0x200) r[rd] = add_with_carry(c, r[rn], ~opnd, 1, true);
            else            r[rd] = add_with_carry(c, r[rn], opnd, 0, true);
            break;
        }
        carry = c->c;
        uint32_t v = r[rm], res;
        if (sub == 0)      res = shift_lsl(v, imm5, &carry);
        else if (sub == 1) res = shift_lsr(v, imm5 ? imm5 : 32, &carry);
        else               res = shift_asr(v, imm5 ? imm5 : 32, &carry);
        r[rd] = res; nz(c, res); c->c = carry;
        break;
    }
    case 0x2: case 0x3: {                                 /* MOV/CMP/ADD/SUB imm8 */
        uint32_t rd = (op >> 8) & 7, imm = op & 0xff;
        switch ((op >> 11) & 3) {
        case 0: r[rd] = imm; nz(c, imm); break;
        case 1: add_with_carry(c, r[rd], ~imm, 1, true); break;
        case 2: r[rd] = add_with_carry(c, r[rd], imm, 0, true); break;
        case 3: r[rd] = add_with_carry(c, r[rd], ~imm, 1, true); break;
        }
        break;
    }
    case 0x4:
        if ((op & 0xfc00) == 0x4000) {                    /* data processing */
            uint32_t rdn = op & 7, rm = (op >> 3) & 7, a = r[rdn], b = r[rm], res;
            carry = c->c;
            switch ((op >> 6) & 0xf) {
            case 0x0: res = a & b; r[rdn] = res; nz(c, res); break;                       /* AND */
            case 0x1: res = a ^ b; r[rdn] = res; nz(c, res); break;                       /* EOR */
            case 0x2: res = shift_lsl(a, b & 0xff, &carry); r[rdn] = res; nz(c, res); c->c = carry; break;
            case 0x3: res = shift_lsr(a, b & 0xff, &carry); r[rdn] = res; nz(c, res); c->c = carry; break;
            case 0x4: res = shift_asr(a, b & 0xff, &carry); r[rdn] = res; nz(c, res); c->c = carry; break;
            case 0x5: r[rdn] = add_with_carry(c, a, b, c->c, true); break;                /* ADC */
            case 0x6: r[rdn] = add_with_carry(c, a, ~b, c->c, true); break;               /* SBC */
            case 0x7: res = shift_ror(a, b & 0xff, &carry); r[rdn] = res; nz(c, res); c->c = carry; break;
            case 0x8: nz(c, a & b); break;                                                /* TST */
            case 0x9: r[rdn] = add_with_carry(c, ~b, 0, 1, true); break;                  /* RSB #0 */
            case 0xa: add_with_carry(c, a, ~b, 1, true); break;                           /* CMP */
            case 0xb: add_with_carry(c, a, b, 0, true); break;                            /* CMN */
            case 0xc: res = a | b; r[rdn] = res; nz(c, res); break;                       /* ORR */
            case 0xd: res = a * b; r[rdn] = res; nz(c, res); break;                       /* MUL */
            case 0xe: res = a & ~b; r[rdn] = res; nz(c, res); break;                      /* BIC */
            case 0xf: res = ~b; r[rdn] = res; nz(c, res); break;                          /* MVN */
            }
        } else if ((op & 0xfc00) == 0x4400) {             /* special data / branch */
            uint32_t rm = (op >> 3) & 0xf, rdn = (op & 7) | ((op >> 4) & 8);
            switch ((op >> 8) & 3) {
            case 0:                                       /* ADD (high regs) */
                if (rdn == 15) { next = (REG(rdn) + REG(rm)) & ~1u; cyc = 2; }
                else r[rdn] = REG(rdn) + REG(rm);
                break;
            case 1: add_with_carry(c, REG(rdn), ~REG(rm), 1, true); break;   /* CMP */
            case 2:                                       /* MOV */
                if (rdn == 15) { next = REG(rm) & ~1u; cyc = 2; }
                else if (rdn == 13) r[13] = REG(rm) & ~3u;
                else r[rdn] = REG(rm);
                break;
            case 3: {                                     /* BX / BLX */
                uint32_t t = REG(rm);
                if (op & 0x80) r[14] = next | 1;
                branch_write_pc(c, t);
                next = c->r[15];
                if (c->fault) { c->fault = false; raise_hardfault(c, pc, "BX to ARM state"); return 2; }
                cyc = 2;
                break;
            }
            }
        } else {                                          /* LDR literal */
            uint32_t rt = (op >> 8) & 7;
            r[rt] = mem_read(c, (pcv & ~3u) + (op & 0xffu) * 4, 4);
            cyc = 2;
        }
        break;
    case 0x5: {                                           /* load/store reg offset */
        uint32_t rt = op & 7, a = r[(op >> 3) & 7] + r[(op >> 6) & 7];
        cyc = 2;
        switch ((op >> 9) & 7) {
        case 0: mem_write(c, a, 4, r[rt]); break;
        case 1: mem_write(c, a, 2, r[rt]); break;
        case 2: mem_write(c, a, 1, r[rt]); break;
        case 3: r[rt] = (uint32_t)(int32_t)(int8_t)mem_read(c, a, 1); break;
        case 4: r[rt] = mem_read(c, a, 4); break;
        case 5: r[rt] = mem_read(c, a, 2); break;
        case 6: r[rt] = mem_read(c, a, 1); break;
        case 7: r[rt] = (uint32_t)(int32_t)(int16_t)mem_read(c, a, 2); break;
        }
        break;
    }
    case 0x6: case 0x7: {                                 /* LDR/STR(B) imm5 */
        uint32_t rt = op & 7, rn = (op >> 3) & 7, imm = (op >> 6) & 31;
        bool byte = (op >> 12) == 7, load = op & 0x800;
        uint32_t a = r[rn] + (byte ? imm : imm * 4);
        if (load) r[rt] = mem_read(c, a, byte ? 1 : 4);
        else mem_write(c, a, byte ? 1 : 4, r[rt]);
        cyc = 2;
        break;
    }
    case 0x8: {                                           /* LDRH/STRH imm5 */
        uint32_t rt = op & 7, a = r[(op >> 3) & 7] + ((op >> 6) & 31) * 2;
        if (op & 0x800) r[rt] = mem_read(c, a, 2); else mem_write(c, a, 2, r[rt]);
        cyc = 2;
        break;
    }
    case 0x9: {                                           /* LDR/STR SP-relative */
        uint32_t rt = (op >> 8) & 7, a = r[13] + (op & 0xffu) * 4;
        if (op & 0x800) r[rt] = mem_read(c, a, 4); else mem_write(c, a, 4, r[rt]);
        cyc = 2;
        break;
    }
    case 0xa: {                                           /* ADR / ADD rd, SP, imm */
        uint32_t rd = (op >> 8) & 7, imm = (op & 0xffu) * 4;
        r[rd] = (op & 0x800) ? r[13] + imm : (pcv & ~3u) + imm;
        break;
    }
    case 0xb:                                             /* miscellaneous */
        switch ((op >> 8) & 0xf) {
        case 0x0:                                         /* ADD/SUB SP, imm7 */
            if (op & 0x80) r[13] -= (op & 0x7fu) * 4; else r[13] += (op & 0x7fu) * 4;
            break;
        case 0x2: {
            uint32_t rd = op & 7, m = r[(op >> 3) & 7];
            switch ((op >> 6) & 3) {
            case 0: r[rd] = (uint32_t)(int32_t)(int16_t)m; break;  /* SXTH */
            case 1: r[rd] = (uint32_t)(int32_t)(int8_t)m; break;   /* SXTB */
            case 2: r[rd] = m & 0xffff; break;                     /* UXTH */
            case 3: r[rd] = m & 0xff; break;                       /* UXTB */
            }
            break;
        }
        case 0x4: case 0x5: {                             /* PUSH */
            uint32_t list = (op & 0xff) | ((op & 0x100) ? 1u << 14 : 0);
            uint32_t cnt = (uint32_t)__builtin_popcount(list);
            uint32_t a = r[13] - 4 * cnt;
            for (int i = 0; i < 15; i++)
                if (list >> i & 1) { mem_write(c, a, 4, r[i]); a += 4; }
            if (!c->fault) r[13] -= 4 * cnt;
            cyc = 1 + (int)cnt;
            break;
        }
        case 0x6:
            if ((op & 0xffef) == 0xb662) {                /* CPS */
                if (privileged(c)) c->primask = (op >> 4) & 1;
                c->irq_check = true;
            } else goto undefined;
            break;
        case 0xa: {
            uint32_t rd = op & 7, m = r[(op >> 3) & 7];
            switch ((op >> 6) & 3) {
            case 0: r[rd] = __builtin_bswap32(m); break;                       /* REV */
            case 1: r[rd] = ((m & 0x00ff00ffu) << 8) | ((m >> 8) & 0x00ff00ffu); break; /* REV16 */
            case 3: r[rd] = (uint32_t)(int32_t)(int16_t)(((m & 0xff) << 8) | ((m >> 8) & 0xff)); break; /* REVSH */
            default: goto undefined;
            }
            break;
        }
        case 0xc: case 0xd: {                             /* POP */
            uint32_t list = (op & 0xff) | ((op & 0x100) ? 1u << 15 : 0);
            uint32_t cnt = (uint32_t)__builtin_popcount(list);
            uint32_t a = r[13], vals[16];
            for (int i = 0; i < 16; i++)
                if (list >> i & 1) { vals[i] = mem_read(c, a, 4); a += 4; }
            if (c->fault) break;
            for (int i = 0; i < 15; i++) if (list >> i & 1) r[i] = vals[i];
            r[13] = a;
            cyc = 1 + (int)cnt;
            if (list & 0x8000) {
                branch_write_pc(c, vals[15]);
                next = c->r[15];
                if (c->fault) { c->fault = false; raise_hardfault(c, pc, "POP to ARM state"); return cyc; }
                cyc += 2;
            }
            break;
        }
        case 0xe:                                         /* BKPT */
            if (c->sys->trace) fprintf(stderr, "[core%d] BKPT #%u at %08x\n", c->id, op & 0xff, pc);
            if ((op & 0xff) == 0xab) {                    /* semihosting-style exit */
                rp2040_stop(c->sys, (int)r[0], "BKPT 0xAB exit, r0=%u", r[0]);
            } else {
                /* the Pico SDK's _exit() executes BKPT #0 when main() returns */
                rp2040_stop(c->sys, 0, "core%d BKPT #%u at %08x (program exit or breakpoint)", c->id, op & 0xff, pc);
            }
            cpu_set_pc(c, next);
            return 1;
        case 0xf:                                         /* hints */
            if (op & 0xf) goto undefined;
            switch ((op >> 4) & 0xf) {
            case 0: break;                                /* NOP */
            case 1: break;                                /* YIELD */
            case 2:                                       /* WFE */
                if (c->event_reg) c->event_reg = false;
                else { c->state = CPU_SLEEP; c->sleep_is_wfe = true; c->sys->fast_break = true; }
                cyc = 2;
                break;
            case 3:                                       /* WFI */
                c->state = CPU_SLEEP; c->sleep_is_wfe = false; c->sys->fast_break = true; cyc = 2;
                break;
            case 4: cpu_signal_event(c->sys); break;     /* SEV */
            default: break;
            }
            break;
        default: goto undefined;
        }
        break;
    case 0xc: {                                           /* STM / LDM */
        uint32_t rn = (op >> 8) & 7, list = op & 0xff, a = r[rn];
        uint32_t cnt = (uint32_t)__builtin_popcount(list);
        if (cnt == 0) goto undefined;
        if (op & 0x800) {
            uint32_t vals[8];
            for (int i = 0; i < 8; i++) if (list >> i & 1) { vals[i] = mem_read(c, a, 4); a += 4; }
            if (c->fault) break;
            for (int i = 0; i < 8; i++) if (list >> i & 1) r[i] = vals[i];
            if (!(list >> rn & 1)) r[rn] = a;
        } else {
            for (int i = 0; i < 8; i++) if (list >> i & 1) { mem_write(c, a, 4, r[i]); a += 4; }
            r[rn] = a;
        }
        cyc = 1 + (int)cnt;
        break;
    }
    case 0xd: {                                           /* B<cond> / UDF / SVC */
        uint32_t cond = (op >> 8) & 0xf;
        if (cond == 0xe) goto undefined;                  /* UDF */
        if (cond == 0xf) {                                /* SVC */
            if (exec_priority(c) <= exc_prio(c, EXC_SVCALL)) {
                raise_hardfault(c, pc, "SVC escalation"); return 1;
            }
            cpu_set_pc(c, next);
            exception_entry(c, EXC_SVCALL, next);
            return 3;
        }
        if (cond_pass(c, cond)) {
            next = pcv + (uint32_t)((int32_t)(int8_t)(op & 0xff) * 2);
            cyc = 2;
        }
        break;
    }
    case 0xe:
        if (op & 0x800) goto undefined;                   /* 32-bit prefix 0b11101: none in v6-M */
        next = pcv + (uint32_t)(((int32_t)((uint32_t)op << 21)) >> 20);
        cyc = 2;
        break;
    case 0xf: {                                           /* 32-bit instructions */
        uint16_t op2 = fetch16(c, pc + 2);
        next = pc + 4;
        if ((op & 0xf800) == 0xf000 && (op2 & 0xd000) == 0xd000) {   /* BL */
            uint32_t s = (op >> 10) & 1, j1 = (op2 >> 13) & 1, j2 = (op2 >> 11) & 1;
            uint32_t i1 = !(j1 ^ s), i2 = !(j2 ^ s);
            uint32_t imm = (s << 24) | (i1 << 23) | (i2 << 22) | ((op & 0x3ffu) << 12) | ((op2 & 0x7ffu) << 1);
            int32_t off = ((int32_t)(imm << 7)) >> 7;
            r[14] = next | 1;
            next = next + (uint32_t)off;
            cyc = 3;
        } else if ((op & 0xfff0) == 0xf380 && (op2 & 0xff00) == 0x8800) { /* MSR */
            write_special(c, op2 & 0xff, r[op & 0xf]);
            cyc = 3;
        } else if (op == 0xf3ef && (op2 & 0xf000) == 0x8000) {           /* MRS */
            r[(op2 >> 8) & 0xf] = read_special(c, op2 & 0xff);
            cyc = 3;
        } else if (op == 0xf3bf && (op2 & 0xff00) == 0x8f00) {           /* DSB/DMB/ISB */
            cyc = 3;
        } else {
            goto undefined;
        }
        break;
    }
    default:
    undefined:
        if (c->sys->trace) fprintf(stderr, "[core%d] UNDEFINED %04x at %08x\n", c->id, op, pc);
        raise_hardfault(c, pc, "undefined instruction");
        return 1;
    }
#undef REG

    if (c->fault) {
        c->fault = false;
        raise_hardfault(c, pc, "bus/alignment fault");
        return cyc;
    }
    c->r[15] = next;
    return cyc + c->wait;
}

/* ------------------------------------------------------------------------ */
/* SysTick                                                                  */
/* ------------------------------------------------------------------------ */
static void systick_count(cpu_t *c)
{
    if (c->syst_cvr == 0) {
        c->syst_cvr = c->syst_rvr & 0xffffff;
    } else if (--c->syst_cvr == 0) {
        c->syst_csr |= 1u << 16;
        if (c->syst_csr & 2) { c->exc_pending |= 1ull << EXC_SYSTICK; c->irq_check = true; }
    }
}

/* CLKSOURCE=1: processor clock */
static inline void systick_cycle(cpu_t *c)
{
    if ((c->syst_csr & 5) == 5) systick_count(c);
}

/* CLKSOURCE=0: external reference = 1 us watchdog tick on RP2040 */
void cpu_systick_ref_tick(cpu_t *c)
{
    if ((c->syst_csr & 5) == 1) systick_count(c);
}

/* ------------------------------------------------------------------------ */
/* One clk_sys cycle                                                        */
/* ------------------------------------------------------------------------ */
/* Everything that is not "running core at an instruction boundary with no
   interrupt to look at".  Returns true if an instruction should execute. */
static bool __attribute__((noinline)) cycle_slow(cpu_t *c)
{
    switch (c->state) {
    case CPU_RUN: break;
    case CPU_SLEEP:
        if (cpu_wants_wake(c) || (c->sleep_is_wfe && c->event_reg)) {
            if (c->sleep_is_wfe) c->event_reg = false;
            c->state = CPU_RUN;
            c->irq_check = true;
            break;
        }
        return false;
    case CPU_ROM_WAIT:
        bootrom_core1_wait_step(c);
        return false;
    default:
        return false;
    }
    if (c->irq_check) {
        c->irq_check = false;
        int p, n = pending_exception(c, &p);
        if (n >= 0 && p < exec_priority(c)) {
            exception_entry(c, n, c->r[15]);
            c->stall = 15 - 1;   /* Cortex-M0+ interrupt latency: 15 cycles */
            return false;
        }
    }
    return true;
}

static inline __attribute__((always_inline)) void cycle_body(cpu_t *c)
{
    if (__builtin_expect(c->syst_csr & 1, 0)) systick_cycle(c);
    if (c->stall > 0) { c->stall--; return; }
    if (__builtin_expect(c->state != CPU_RUN || c->irq_check, 0) && !cycle_slow(c)) return;

    uint32_t pc = c->r[15];
    if (__builtin_expect(pc - HLE_BASE < HLE_END - HLE_BASE, 0) && c->sys->hle_rom) {
        if (bootrom_hle_call(c, pc)) return;
    }
    /* An instruction fetch from XIP that misses the cache stalls the core
       before the instruction executes, so its side effects land after the
       miss, as on the real pipeline. */
    if ((pc >> 24) - 0x10u < 4u && !(c->fetch_ok && c->fetch_pc == pc)) {
        rp2040_t *sys = c->sys;
        int w = 0;
        if ((pc >> 3) == sys->xip.last) { sys->xip.ctr_acc++; sys->xip.ctr_hit++; }   /* see xip_cache_access */
        else w = xip_cache_access(sys, pc);
        c->fetch_ok = true; c->fetch_pc = pc;
        if (w) { c->stall = w - 1; return; }
    }
    if (__builtin_expect(c->sys->exec_hash_on, 0)) {
        uint64_t h = c->sys->exec_hash, k = (c->sys->cycles << 33) ^ ((uint64_t)pc << 1) ^ (uint64_t)c->id;
        for (int i = 0; i < 8; i++, k >>= 8) h = (h ^ (k & 0xff)) * 1099511628211ull;
        c->sys->exec_hash = h;
    }
    c->stall = execute(c) - 1;
    c->instructions++;
}

void cpu_cycle(cpu_t *c) { cycle_body(c); }

/* Fast loop for one core while the other is parked and every other block
   is quiet (see fast_run in rp2040.c): cycles [sys->cycles, stop).  Keeps
   sys->cycles and sys->time_ps exact on every cycle and returns early,
   with the cycle in which it happened half done (core 0's slot taken), as
   soon as fast_break is raised.  Stall cycles of an instruction are skipped
   in bulk when SysTick is not counting processor clocks, since nothing
   else can observe them. */
bool cpu_run_alone(cpu_t *c, uint64_t stop)
{
    rp2040_t *sys = c->sys;
    uint64_t cyc = sys->cycles, ppc = sys->ps_per_cycle, t = sys->time_ps;
    while (cyc < stop) {
        if (c->stall > 0 && !(c->syst_csr & 1)) {
            uint64_t k = (uint64_t)c->stall;
            if (k > stop - cyc) k = stop - cyc;
            c->stall -= (int)k; cyc += k; t += k * ppc;
            continue;
        }
        sys->cycles = cyc; sys->time_ps = t;
        cycle_body(c);
        if (sys->fast_break) return true;
        cyc++; t += ppc;
    }
    sys->cycles = cyc; sys->time_ps = t;
    return false;
}

/* ------------------------------------------------------------------------ */
/* Private Peripheral Bus: SysTick, NVIC, SCB (ARMv6-M ARM B3.2-B3.4)       */
/* ------------------------------------------------------------------------ */
uint32_t ppb_read(cpu_t *c, uint32_t off)
{
    switch (off) {
    case 0xe010: { uint32_t v = c->syst_csr; c->syst_csr &= ~(1u << 16); return v; }
    case 0xe014: return c->syst_rvr;
    case 0xe018: return c->syst_cvr;
    case 0xe01c: return 0;                                 /* CALIB: no calibration value */
    case 0xe100: return c->nvic_enable;
    case 0xe180: return c->nvic_enable;
    case 0xe200: case 0xe280: return (uint32_t)(c->exc_pending >> 16);
    case 0xed00: return 0x410cc601u;                     /* CPUID: Cortex-M0+ r0p1 */
    case 0xed04: {                                       /* ICSR */
        int p; int n = pending_exception(c, &p);
        uint32_t v = c->ipsr & 0x3f;
        if (n > 0) v |= (uint32_t)n << 12;
        if (c->exc_pending >> 16) v |= 1u << 22;         /* ISRPENDING */
        if (c->exc_pending & (1ull << EXC_SYSTICK)) v |= 1u << 26;
        if (c->exc_pending & (1ull << EXC_PENDSV)) v |= 1u << 28;
        if (c->exc_pending & (1ull << EXC_NMI)) v |= 1u << 31;
        return v;
    }
    case 0xed08: return c->vtor;
    case 0xed0c: return 0xfa050000u;                     /* AIRCR (VECTKEYSTAT) */
    case 0xed10: return c->scr;
    case 0xed14: return 0x00000208u;                     /* CCR: STKALIGN, UNALIGN_TRP */
    case 0xed1c: return (uint32_t)c->prio[11] << 24;
    case 0xed20: return ((uint32_t)c->prio[14] << 16) | ((uint32_t)c->prio[15] << 24);
    case 0xed24: return (c->exc_pending & (1ull << EXC_SVCALL)) ? 1u << 15 : 0;  /* SHCSR */
    case 0xed90: return 0x00000800u;                     /* MPU_TYPE: 8 regions */
    case 0xed94: return c->mpu_ctrl;
    case 0xed98: return c->mpu_rnr;
    case 0xed9c: return (c->mpu_rbar[c->mpu_rnr] & ~0xffu) | c->mpu_rnr;
    case 0xeda0: return c->mpu_rasr[c->mpu_rnr];
    default:
        if (off >= 0xe400 && off < 0xe420) {
            uint32_t n = 16 + (off - 0xe400);
            return (uint32_t)c->prio[n] | (uint32_t)c->prio[n + 1] << 8 |
                   (uint32_t)c->prio[n + 2] << 16 | (uint32_t)c->prio[n + 3] << 24;
        }
        return 0;
    }
}

void ppb_write(cpu_t *c, uint32_t off, uint32_t v)
{
    c->irq_check = true;
    c->sys->irq_dirty = true;                /* ICPR on an asserted line re-pends it */
    switch (off) {
    case 0xe010: c->syst_csr = (c->syst_csr & (1u << 16)) | (v & 7); break;
    case 0xe014: c->syst_rvr = v & 0xffffff; break;
    case 0xe018: c->syst_cvr = 0; c->syst_csr &= ~(1u << 16); break;
    case 0xe100: c->nvic_enable |= v; break;
    case 0xe180: c->nvic_enable &= ~v; break;
    case 0xe200: c->exc_pending |= (uint64_t)v << 16; break;
    case 0xe280:
        c->exc_pending &= ~((uint64_t)v << 16);
        break;
    case 0xed04:                                         /* ICSR */
        if (v & (1u << 31)) c->exc_pending |= 1ull << EXC_NMI;
        if (v & (1u << 28)) c->exc_pending |= 1ull << EXC_PENDSV;
        if (v & (1u << 27)) c->exc_pending &= ~(1ull << EXC_PENDSV);
        if (v & (1u << 26)) c->exc_pending |= 1ull << EXC_SYSTICK;
        if (v & (1u << 25)) c->exc_pending &= ~(1ull << EXC_SYSTICK);
        break;
    case 0xed08: c->vtor = v & 0xffffff00u; break;
    case 0xed0c:
        if ((v >> 16) == 0x05fa && (v & 4)) {            /* SYSRESETREQ */
            rp2040_stop(c->sys, -1, "SYSRESETREQ");      /* -1: request reboot */
        }
        break;
    case 0xed10: c->scr = v & 0x16; break;
    case 0xed94: c->mpu_ctrl = v & 7; break;
    case 0xed98: c->mpu_rnr = v & 7; break;
    case 0xed9c:
        if (v & 0x10) c->mpu_rnr = v & 7;                /* VALID: update RNR */
        c->mpu_rbar[c->mpu_rnr] = v & ~0xffu;
        break;
    case 0xeda0: c->mpu_rasr[c->mpu_rnr] = v & 0x1307ff3fu; break;
    case 0xed1c: c->prio[11] = (uint8_t)(v >> 24) & 0xc0; break;
    case 0xed20: c->prio[14] = (uint8_t)(v >> 16) & 0xc0; c->prio[15] = (uint8_t)(v >> 24) & 0xc0; break;
    default:
        if (off >= 0xe400 && off < 0xe420) {
            uint32_t n = 16 + (off - 0xe400);
            for (int i = 0; i < 4; i++) c->prio[n + i] = (uint8_t)(v >> (8 * i)) & 0xc0;
        }
        break;
    }
}

void cpu_dump(const cpu_t *c, FILE *f)
{
    fprintf(f, "core%d  pc=%08x lr=%08x sp=%08x xpsr=%08x primask=%u control=%u state=%d\n",
            c->id, c->r[15], c->r[14], c->r[13], xpsr(c), c->primask, c->control, (int)c->state);
    for (int i = 0; i < 13; i++)
        fprintf(f, "  r%-2d=%08x%s", i, c->r[i], (i % 4 == 3) ? "\n" : "");
    fprintf(f, "\n");
}
