/*
 * usb.c - USB 1.1 controller in device mode (DS 4.1) and a virtual
 * full-speed host on the other end of the cable.
 *
 * Device side: the DPRAM layout (SETUP packet, endpoint control and buffer
 * control words, EP0 buffer at 0x100), single and double buffering with
 * buffer select, AVAILABLE / FULL / LENGTH / DATA PID / LAST / STALL
 * handshakes, EP_STALL_ARM for EP0, BUFF_STATUS / BUFF_CPU_SHOULD_HANDLE,
 * SIE_STATUS (write-1-to-clear, also through the CLR alias), INTR / INTE /
 * INTF / INTS, SOF_RD with the DEV_SOF interrupt, EP_ABORT / ABORT_DONE and
 * EP_STATUS_STALL_NAK.  The controller answers only tokens addressed to
 * ADDR_ENDP.
 *
 * Host side: once the firmware enables the controller and the D+ pull-up,
 * the host attaches, waits 100 ms, drives a 10 ms bus reset, then sends a
 * 1 ms SOF every frame and enumerates like a typical PC: GET_DESCRIPTOR
 * (device, 64), SET_ADDRESS, GET_DESCRIPTOR (device, config), SET_CONFIGURATION
 * and, for a CDC-ACM function, SET_LINE_CODING + SET_CONTROL_LINE_STATE
 * (DTR/RTS).  CDC bulk IN data is printed like UART output and bytes queued
 * with usb_host_send() go out on the bulk OUT endpoint.  NAKed transactions
 * are retried; data toggles are tracked and checked on both sides.
 * Transactions are timed from their size on a 12 Mbit/s bus; the bit-level
 * line (NRZI, bit stuffing, CRC) is not drawn.
 */
#include "rp2040.h"
#include <string.h>

/* SIE_STATUS */
#define SS_VBUS      (1u << 0)
#define SS_LINE(x)   ((uint32_t)(x) << 2)
#define SS_SUSPENDED (1u << 4)
#define SS_CONNECTED (1u << 16)
#define SS_SETUP_REC (1u << 17)
#define SS_TRANS_COMPLETE (1u << 18)
#define SS_BUS_RESET (1u << 19)
#define SS_DATA_SEQ  (1u << 31)
#define SS_WC        0xff0e0c10u   /* write-1-to-clear fields (incl. SUSPENDED, RESUME) */

/* buffer control half-word */
#define BC_FULL  (1u << 15)
#define BC_LAST  (1u << 14)
#define BC_PID1  (1u << 13)
#define BC_RESET (1u << 12)
#define BC_STALL (1u << 11)
#define BC_AVAIL (1u << 10)
#define BC_LEN   0x3ffu

/* endpoint control */
#define EC_ENABLE (1u << 31)
#define EC_DOUBLE (1u << 30)
#define EC_INT1   (1u << 29)
#define EC_INT2   (1u << 28)
#define EC_STALLI (1u << 17)
#define EC_NAKI   (1u << 16)

enum { R_ACK, R_NAK, R_STALL, R_TIMEOUT };
enum { H_DETACHED, H_DEBOUNCE, H_RESET, H_RECOVER, H_ENUM, H_RUN, H_FAILED };
enum { CS_SETUP, CS_DATA, CS_STATUS, CS_DONE };

#define BIT_PS 83333ull                    /* 12 Mbit/s */

static uint32_t rd32(rp2040_t *sys, uint32_t o) { uint32_t v; memcpy(&v, &sys->usb_dpram[o], 4); return v; }
static void wr32(rp2040_t *sys, uint32_t o, uint32_t v) { memcpy(&sys->usb_dpram[o], &v, 4); }

void usb_reset(rp2040_t *sys)
{
    usb_t *u = &sys->usb;
    uint8_t q[sizeof u->outq];
    uint32_t rd = u->outq_rd, cnt = u->outq_cnt;
    memcpy(q, u->outq, sizeof q);
    memset(u, 0, sizeof *u);                   /* the host sees the device vanish */
    memcpy(u->outq, q, sizeof q);
    u->outq_rd = rd; u->outq_cnt = cnt;
    u->cdc_comm_if = -1;
    u->hstate = H_DETACHED;
    sys->usb_active = false;
    sys->irq_dirty = true;
}

/* ---------------- interrupts ------------------------------------------- */
static uint32_t intr(rp2040_t *sys)
{
    usb_t *u = &sys->usb;
    uint32_t s = u->sie_status, r = 0;
    if (s & SS_DATA_SEQ)        r |= 1u << 5;
    if (s & (1u << 27))         r |= 1u << 6;
    if (s & (1u << 26))         r |= 1u << 7;
    if (s & (1u << 25))         r |= 1u << 8;
    if (s & (1u << 24))         r |= 1u << 9;
    if (s & SS_TRANS_COMPLETE)  r |= 1u << 3;
    if (u->buf_status)          r |= 1u << 4;
    if (s & SS_VBUS)            r |= 1u << 11;
    if (s & SS_BUS_RESET)       r |= 1u << 12;
    if (u->conn_latch)          r |= 1u << 13;
    if (s & SS_SUSPENDED)       r |= 1u << 14;
    if (s & (1u << 11))         r |= 1u << 15;
    if (s & SS_SETUP_REC)       r |= 1u << 16;
    if (u->sof_latch)           r |= 1u << 17;
    if (u->abort_done)          r |= 1u << 18;
    if (u->stall_nak)           r |= 1u << 19;
    return r;
}

bool usb_irq(rp2040_t *sys)
{
    usb_t *u = &sys->usb;
    return ((intr(sys) | u->intf) & u->inte) != 0;
}

/* ---------------- registers -------------------------------------------- */
static uint32_t reg_read(rp2040_t *sys, uint32_t off)
{
    usb_t *u = &sys->usb;
    switch (off) {
    case 0x00: return u->addr_endp;
    case 0x40: return u->main_ctrl;
    case 0x44: return u->sof_wr;
    case 0x48: u->sof_latch = false; sys->irq_dirty = true; return u->sof_rd;
    case 0x4c: return u->sie_ctrl;
    case 0x50: return u->sie_status;
    case 0x54: return u->int_ep_ctrl;
    case 0x58: return u->buf_status;
    case 0x5c: return u->cpu_handle;
    case 0x60: return u->ep_abort;
    case 0x64: return u->abort_done;
    case 0x68: return u->stall_arm;
    case 0x6c: return u->nak_poll;
    case 0x70: return u->stall_nak;
    case 0x74: return u->muxing;
    case 0x78: return u->pwr;
    case 0x7c: return u->phy_direct;
    case 0x80: return u->phy_override;
    case 0x84: return u->phy_trim;
    case 0x8c: return intr(sys);
    case 0x90: return u->inte;
    case 0x94: return u->intf;
    case 0x98: return (intr(sys) | u->intf) & u->inte;
    default:   return 0;
    }
}

static void update_vbus(usb_t *u)
{
    bool vbus = (u->pwr & 8) ? (u->pwr & 4) != 0 : true;      /* host supplies VBUS */
    u->sie_status = (u->sie_status & ~SS_VBUS) | (vbus ? SS_VBUS : 0);
}

/* op: 0 write, 1 xor, 2 set, 3 clear (DS 2.1.2).  Write-1-to-clear fields
   are cleared by a 1 through the normal, SET or CLR alias. */
void usb_access(rp2040_t *sys, uint32_t off, bool write, uint32_t *val, int op)
{
    usb_t *u = &sys->usb;
    if (!write) { *val = reg_read(sys, off); return; }
    uint32_t v = *val, cur = (op && off != 0x48) ? reg_read(sys, off) : 0, nv;
    switch (op) { case 1: nv = cur ^ v; break; case 2: nv = cur | v; break; case 3: nv = cur & ~v; break; default: nv = v; }
    sys->irq_dirty = true;
    switch (off) {
    case 0x00: u->addr_endp = nv & 0x000f007fu; break;
    case 0x40: u->main_ctrl = nv & 0x80000003u; break;
    case 0x44: u->sof_wr = nv & 0x7ff; break;
    case 0x4c: u->sie_ctrl = nv & 0xff07bfffu; break;
    case 0x50: {
        uint32_t clr = v & SS_WC;                                /* 1s clear, any alias */
        u->sie_status &= ~clr;
        if (v & SS_CONNECTED) u->conn_latch = false;
        break;
    }
    case 0x54: u->int_ep_ctrl = nv & 0xfffe; break;
    case 0x58: u->buf_status &= ~v; break;                       /* WC */
    case 0x60:
        u->ep_abort = nv;
        u->abort_done |= nv;           /* nothing in flight between transactions */
        break;
    case 0x64: u->abort_done &= ~v; break;                       /* WC */
    case 0x68: u->stall_arm = nv & 3; break;
    case 0x6c: u->nak_poll = nv; break;
    case 0x70: u->stall_nak &= ~v; break;                        /* WC */
    case 0x74: u->muxing = nv & 0xf; break;
    case 0x78: u->pwr = nv & 0x3f; update_vbus(u); break;
    case 0x7c: u->phy_direct = nv; break;
    case 0x80: u->phy_override = nv; break;
    case 0x84: u->phy_trim = nv; break;
    case 0x90: u->inte = nv & 0xfffff; break;
    case 0x94: u->intf = nv & 0xfffff; break;
    default: break;
    }
    sys->usb_active = (u->main_ctrl & 1) || u->hstate != H_DETACHED;
}

uint32_t usb_read(rp2040_t *sys, uint32_t off) { return reg_read(sys, off); }
void usb_write(rp2040_t *sys, uint32_t off, uint32_t v) { usb_access(sys, off, true, &v, 0); }

/* ---------------- device-side transaction engine ------------------------ */
static uint32_t ep_ctrl(rp2040_t *sys, int ep, bool in)
{
    if (ep == 0) {
        uint32_t s = sys->usb.sie_ctrl, c = EC_ENABLE;
        if (s & (1u << 30)) c |= EC_DOUBLE;
        if (s & (1u << 29)) c |= EC_INT1;
        if (s & (1u << 28)) c |= EC_INT2;
        if (s & (1u << 27)) c |= EC_NAKI;
        if (s & (1u << 31)) c |= EC_STALLI;
        return c | 0x100;                                        /* buffer at 0x100 */
    }
    return rd32(sys, (uint32_t)ep * 8 + (in ? 0 : 4));
}

static uint32_t bc_off(int ep, bool in) { return 0x80 + (uint32_t)ep * 8 + (in ? 0 : 4); }

static void flag_stall_nak(rp2040_t *sys, int ep, bool in, uint32_t ec, bool stall)
{
    if ((stall && (ec & EC_STALLI)) || (!stall && (ec & EC_NAKI))) {
        sys->usb.stall_nak |= 1u << (ep * 2 + (in ? 0 : 1));
        sys->irq_dirty = true;
    }
}

static bool addressed(rp2040_t *sys, uint8_t addr)
{
    usb_t *u = &sys->usb;
    return (u->main_ctrl & 1) && !(u->main_ctrl & 2) && (u->sie_ctrl & (1u << 16)) &&
           (u->addr_endp & 0x7f) == addr;
}

/* buffer finished: update status / interrupts, advance buffer select */
static void buffer_done(rp2040_t *sys, int ep, bool in, uint32_t ec, int sel, uint32_t half)
{
    usb_t *u = &sys->usb;
    int idx = ep * 2 + (in ? 0 : 1);
    bool irq = (ec & EC_INT1) || ((ec & EC_INT2) && (!(ec & EC_DOUBLE) || sel == 1));
    if (irq) u->buf_status |= 1u << idx;
    if (sel) u->cpu_handle |= 1u << idx; else u->cpu_handle &= ~(1u << idx);
    if (half & BC_LAST) u->sie_status |= SS_TRANS_COMPLETE;
    if (ec & EC_DOUBLE) u->buf_sel[idx] ^= 1;
    sys->irq_dirty = true;
}

static int dev_setup(rp2040_t *sys, uint8_t addr, const uint8_t *pkt)
{
    usb_t *u = &sys->usb;
    if (!addressed(sys, addr)) return R_TIMEOUT;
    memcpy(sys->usb_dpram, pkt, 8);
    u->sie_status |= SS_SETUP_REC;
    u->stall_arm = 0;                          /* EP0 stall is cleared by SETUP */
    u->buf_sel[0] = u->buf_sel[1] = 0;
    sys->irq_dirty = true;
    return R_ACK;
}

static int dev_in(rp2040_t *sys, uint8_t addr, int ep, uint8_t *buf, int *len, int *pid)
{
    usb_t *u = &sys->usb;
    if (!addressed(sys, addr)) return R_TIMEOUT;
    uint32_t ec = ep_ctrl(sys, ep, true);
    if (!(ec & EC_ENABLE)) return R_TIMEOUT;
    int idx = ep * 2, sel = (ec & EC_DOUBLE) ? u->buf_sel[idx] : 0;
    uint32_t bc = rd32(sys, bc_off(ep, true));
    uint32_t half = sel ? bc >> 16 : bc & 0xffff;
    if ((half & BC_STALL) && (ep || (u->stall_arm & 1))) { flag_stall_nak(sys, ep, true, ec, true); return R_STALL; }
    if (!(half & BC_AVAIL) || !(half & BC_FULL)) { flag_stall_nak(sys, ep, true, ec, false); return R_NAK; }
    int n = (int)(half & BC_LEN);
    if (n > 64) n = 64;
    uint32_t base = (ec & 0xffc0) + (uint32_t)sel * 64;
    if (base + (uint32_t)n <= USB_DPRAM_SIZE) memcpy(buf, &sys->usb_dpram[base], (size_t)n);
    *len = n;
    *pid = (half & BC_PID1) ? 1 : 0;
    half &= ~(BC_AVAIL | BC_FULL);
    bc = sel ? (bc & 0xffff) | (half << 16) : (bc & 0xffff0000u) | half;
    wr32(sys, bc_off(ep, true), bc);
    buffer_done(sys, ep, true, ec, sel, half);
    return R_ACK;
}

static int dev_out(rp2040_t *sys, uint8_t addr, int ep, const uint8_t *buf, int len, int pid)
{
    usb_t *u = &sys->usb;
    if (!addressed(sys, addr)) return R_TIMEOUT;
    uint32_t ec = ep_ctrl(sys, ep, false);
    if (!(ec & EC_ENABLE)) return R_TIMEOUT;
    int idx = ep * 2 + 1, sel = (ec & EC_DOUBLE) ? u->buf_sel[idx] : 0;
    uint32_t bc = rd32(sys, bc_off(ep, false));
    uint32_t half = sel ? bc >> 16 : bc & 0xffff;
    if ((half & BC_STALL) && (ep || (u->stall_arm & 2))) { flag_stall_nak(sys, ep, false, ec, true); return R_STALL; }
    if (!(half & BC_AVAIL) || (half & BC_FULL)) { flag_stall_nak(sys, ep, false, ec, false); return R_NAK; }
    if (((half & BC_PID1) ? 1 : 0) != pid) {             /* toggle mismatch: ACK, drop data */
        u->sie_status |= SS_DATA_SEQ;
        sys->irq_dirty = true;
        return R_ACK;
    }
    uint32_t space = half & BC_LEN;
    if ((uint32_t)len > space) { u->sie_status |= 1u << 26; len = (int)space; }   /* RX_OVERFLOW */
    uint32_t base = (ec & 0xffc0) + (uint32_t)sel * 64;
    if (base + (uint32_t)len <= USB_DPRAM_SIZE) memcpy(&sys->usb_dpram[base], buf, (size_t)len);
    half = (half & ~(BC_AVAIL | BC_LEN)) | BC_FULL | (uint32_t)len;
    bc = sel ? (bc & 0xffff) | (half << 16) : (bc & 0xffff0000u) | half;
    wr32(sys, bc_off(ep, false), bc);
    buffer_done(sys, ep, false, ec, sel, half);
    return R_ACK;
}

/* ---------------- host ---------------------------------------------------- */
static uint64_t pkt_ps(int bytes) { return (uint64_t)(bytes + 14) * 8 * BIT_PS; }

static void host_log(rp2040_t *sys, const char *msg)
{
    if (sys->trace) fprintf(stderr, "[usb-host] %s\n", msg);
}

static void start_ctl(usb_t *u, uint8_t rt, uint8_t req, uint16_t val, uint16_t idx, uint16_t len, const uint8_t *out)
{
    u->setup[0] = rt; u->setup[1] = req;
    u->setup[2] = (uint8_t)val; u->setup[3] = (uint8_t)(val >> 8);
    u->setup[4] = (uint8_t)idx; u->setup[5] = (uint8_t)(idx >> 8);
    u->setup[6] = (uint8_t)len; u->setup[7] = (uint8_t)(len >> 8);
    u->ctl_in = (rt & 0x80) != 0;
    u->ctl_len = len;
    u->ctl_got = 0;
    u->ctl_stage = CS_SETUP;
    if (out && len) memcpy(u->data, out, len);
}

/* runs one control-transfer transaction; returns time used */
static uint64_t ctl_tick(rp2040_t *sys, int *result)
{
    usb_t *u = &sys->usb;
    int mps = u->mps0 ? u->mps0 : 8, r, n = 0, pid = 0;
    uint8_t buf[64] = {0};
    *result = -1;
    switch (u->ctl_stage) {
    case CS_SETUP:
        r = dev_setup(sys, u->dev_addr, u->setup);
        if (r != R_ACK) { *result = r; return pkt_ps(11); }
        u->ctl_tog = 1;
        u->ctl_stage = u->ctl_len ? CS_DATA : CS_STATUS;
        return pkt_ps(11);
    case CS_DATA:
        if (u->ctl_in) {
            r = dev_in(sys, u->dev_addr, 0, buf, &n, &pid);
            if (r == R_NAK) { *result = R_NAK; return pkt_ps(0); }
            if (r != R_ACK) { *result = r; return pkt_ps(0); }
            if (pid != u->ctl_tog) { host_log(sys, "EP0 IN data toggle mismatch, packet ignored"); return pkt_ps(n); }
            u->ctl_tog ^= 1;
            int room = u->ctl_len - u->ctl_got;
            memcpy(u->data + u->ctl_got, buf, (size_t)(n < room ? n : room));
            u->ctl_got += n < room ? n : room;
            if (!u->mps0 && u->setup[1] == 6 && u->setup[3] == 1 && u->ctl_got >= 8) mps = u->mps0 = u->data[7];
            if (n < mps || u->ctl_got >= u->ctl_len) u->ctl_stage = CS_STATUS;
            return pkt_ps(n);
        } else {
            int chunk = u->ctl_len - u->ctl_got;
            if (chunk > mps) chunk = mps;
            r = dev_out(sys, u->dev_addr, 0, u->data + u->ctl_got, chunk, u->ctl_tog);
            if (r == R_NAK) { *result = R_NAK; return pkt_ps(chunk); }
            if (r != R_ACK) { *result = r; return pkt_ps(chunk); }
            u->ctl_tog ^= 1;
            u->ctl_got += chunk;
            if (u->ctl_got >= u->ctl_len) u->ctl_stage = CS_STATUS;
            return pkt_ps(chunk);
        }
    case CS_STATUS:
        if (u->ctl_in) r = dev_out(sys, u->dev_addr, 0, buf, 0, 1);
        else { r = dev_in(sys, u->dev_addr, 0, buf, &n, &pid); if (r == R_ACK && n) r = R_STALL; }
        if (r != R_ACK) { *result = r; return pkt_ps(0); }
        u->ctl_stage = CS_DONE;
        *result = R_ACK;
        return pkt_ps(0);
    default:
        *result = R_ACK;
        return 0;
    }
}

static void parse_config(usb_t *u)
{
    int i = 0, cur_if = -1, cur_class = -1;
    u->cdc_comm_if = -1; u->cdc_in = u->cdc_out = 0;
    while (i + 2 <= u->cfg_len) {
        int l = u->cfg[i], t = u->cfg[i + 1];
        if (l < 2) break;
        if (t == 4 && i + 6 < u->cfg_len) {                 /* interface */
            cur_if = u->cfg[i + 2]; cur_class = u->cfg[i + 5];
            if (cur_class == 2 && u->cfg[i + 6] == 2 && u->cdc_comm_if < 0) u->cdc_comm_if = cur_if;
        } else if (t == 5 && i + 5 < u->cfg_len && cur_class == 0x0a) {   /* CDC data endpoints */
            int ea = u->cfg[i + 2], attr = u->cfg[i + 3] & 3, mps = u->cfg[i + 4] | (u->cfg[i + 5] << 8);
            if (attr == 2) {
                if (ea & 0x80) { if (!u->cdc_in) { u->cdc_in = ea & 15; u->cdc_in_mps = mps; } }
                else if (!u->cdc_out) { u->cdc_out = ea & 15; u->cdc_out_mps = mps; }
            }
        }
        i += l;
    }
}

/* enumeration script; returns false when finished */
static bool enum_next(rp2040_t *sys)
{
    usb_t *u = &sys->usb;
    static const uint8_t line_coding[7] = { 0x00, 0xc2, 0x01, 0x00, 0, 0, 8 };   /* 115200 8N1 */
    switch (u->step) {
    case 0: start_ctl(u, 0x80, 6, 0x0100, 0, 64, NULL); return true;
    case 1: start_ctl(u, 0x00, 5, 5, 0, 0, NULL); return true;               /* SET_ADDRESS 5 */
    case 2: start_ctl(u, 0x80, 6, 0x0100, 0, 18, NULL); return true;
    case 3: start_ctl(u, 0x80, 6, 0x0200, 0, 9, NULL); return true;
    case 4: start_ctl(u, 0x80, 6, 0x0200, 0, (uint16_t)u->cfg_len, NULL); return true;
    case 5: start_ctl(u, 0x00, 9, u->cfg[5], 0, 0, NULL); return true;       /* SET_CONFIGURATION */
    case 6:
        if (u->cdc_comm_if < 0) return false;
        start_ctl(u, 0x21, 0x20, 0, (uint16_t)u->cdc_comm_if, 7, line_coding); return true;
    case 7: start_ctl(u, 0x21, 0x22, 3, (uint16_t)u->cdc_comm_if, 0, NULL); return true;   /* DTR | RTS */
    default: return false;
    }
}

static void enum_done(rp2040_t *sys)
{
    usb_t *u = &sys->usb;
    switch (u->step) {
    case 0:
        if (u->ctl_got >= 8) u->mps0 = u->data[7];
        break;
    case 1:
        u->dev_addr = 5;
        u->next_ps += 2000000000ull;              /* SET_ADDRESS recovery: 2 ms */
        break;
    case 2: memcpy(u->devdesc, u->data, 18); break;
    case 3: {
        int tl = u->data[2] | (u->data[3] << 8);
        u->cfg_len = tl > (int)sizeof u->cfg ? (int)sizeof u->cfg : tl;
        break;
    }
    case 4:
        memcpy(u->cfg, u->data, (size_t)u->cfg_len);
        parse_config(u);
        break;
    case 5:
        memset(u->tog, 0, sizeof u->tog);
        u->configured = true;
        if (sys->trace) fprintf(stderr, "[usb-host] configured VID %04x PID %04x%s\n",
                                u->devdesc[8] | (u->devdesc[9] << 8), u->devdesc[10] | (u->devdesc[11] << 8),
                                u->cdc_comm_if >= 0 ? ", CDC-ACM" : "");
        break;
    default: break;
    }
    u->step++;
}

static void detach(rp2040_t *sys)
{
    usb_t *u = &sys->usb;
    if (u->hstate != H_DETACHED) {
        u->sie_status &= ~(SS_CONNECTED | SS_LINE(3));
        u->conn_latch = true;
        sys->irq_dirty = true;
    }
    u->hstate = H_DETACHED;
    u->configured = false;
}

static void run_cdc(rp2040_t *sys, uint64_t *t)
{
    usb_t *u = &sys->usb;
    uint8_t buf[64] = {0};
    int n, pid;
    if (u->cdc_in) {                          /* poll bulk IN until NAK or short packet */
        for (int k = 0; k < 19; k++) {
            int r = dev_in(sys, u->dev_addr, u->cdc_in, buf, &n, &pid);
            *t += pkt_ps(r == R_ACK ? n : 0);
            if (r != R_ACK) break;
            int idx = u->cdc_in * 2;
            if (pid != u->tog[idx]) continue;            /* retransmission: drop */
            u->tog[idx] ^= 1;
            for (int i = 0; i < n; i++) rp2040_uart_out(sys, 0, buf[i]);
            if (n < u->cdc_in_mps) break;
        }
    }
    if (u->cdc_out && u->outq_cnt) {
        int mps = u->cdc_out_mps ? u->cdc_out_mps : 64;
        n = (int)u->outq_cnt < mps ? (int)u->outq_cnt : mps;
        for (int i = 0; i < n; i++) buf[i] = u->outq[(u->outq_rd + (uint32_t)i) % sizeof u->outq];
        int idx = u->cdc_out * 2 + 1;
        int r = dev_out(sys, u->dev_addr, u->cdc_out, buf, n, u->tog[idx]);
        *t += pkt_ps(n);
        if (r == R_ACK) {
            u->tog[idx] ^= 1;
            u->outq_rd = (u->outq_rd + (uint32_t)n) % sizeof u->outq;
            u->outq_cnt -= (uint32_t)n;
        }
    }
}

void usb_host_send(rp2040_t *sys, uint8_t ch)
{
    usb_t *u = &sys->usb;
    if (u->outq_cnt >= sizeof u->outq) return;
    u->outq[(u->outq_rd + u->outq_cnt) % sizeof u->outq] = ch;
    u->outq_cnt++;
}

bool usb_cdc_ready(rp2040_t *sys) { return sys->usb.hstate == H_RUN && sys->usb.cdc_out; }

static void start_frame(rp2040_t *sys)
{
    usb_t *u = &sys->usb;
    u->frame = (u->frame + 1) & 0x7ff;
    u->sof_rd = u->frame;
    u->sof_latch = true;
    u->sof_ps += 1000000000ull;
    sys->irq_dirty = true;
}

void usb_step(rp2040_t *sys)
{
    usb_t *u = &sys->usb;
    uint64_t now = sys->time_ps;
    bool pulled = (u->main_ctrl & 3) == 1 && (u->sie_ctrl & (1u << 16)) && sys->usb_hz;

    if (!pulled) {
        if (u->hstate != H_DETACHED) detach(sys);
        sys->usb_active = (u->main_ctrl & 1) != 0;
        return;
    }
    if (u->hstate >= H_RECOVER && now >= u->sof_ps) start_frame(sys);
    if (now < u->next_ps) return;

    switch (u->hstate) {
    case H_DETACHED:
        u->sie_status |= SS_CONNECTED | SS_LINE(1);           /* J state */
        u->conn_latch = true;
        u->hstate = H_DEBOUNCE;
        u->next_ps = now + 100000000000ull;                   /* 100 ms debounce */
        sys->irq_dirty = true;
        if (sys->usb_hz < 47880000 || sys->usb_hz > 48120000) host_log(sys, "clk_usb is not 48 MHz: the device would not be seen");
        break;
    case H_DEBOUNCE:
        if (sys->usb_hz < 47880000 || sys->usb_hz > 48120000) { u->next_ps = now + 1000000000ull; break; }
        u->sie_status = (u->sie_status & ~SS_LINE(3)) | SS_BUS_RESET;   /* SE0 */
        u->hstate = H_RESET;
        u->next_ps = now + 10000000000ull;                    /* 10 ms reset */
        sys->irq_dirty = true;
        break;
    case H_RESET:
        u->sie_status |= SS_LINE(1);
        u->dev_addr = 0; u->mps0 = 0; u->step = 0; u->fails = 0;
        u->hstate = H_RECOVER;
        u->sof_ps = now;
        u->next_ps = now + 10000000000ull;                    /* 10 ms recovery */
        break;
    case H_RECOVER:
        u->hstate = H_ENUM;
        if (enum_next(sys)) u->next_ps = now;
        break;
    case H_ENUM: {
        int res;
        uint64_t t = ctl_tick(sys, &res);
        u->next_ps = now + t;
        if (res == R_NAK) { u->next_ps += 10000000ull; break; }          /* retry in 10 us */
        if (res == R_STALL || res == R_TIMEOUT) {
            if (++u->fails > 50) { host_log(sys, "enumeration failed"); u->hstate = H_FAILED; break; }
            if (res == R_STALL && u->step >= 6) { u->step++; u->fails = 0; }   /* optional class request */
            if (enum_next(sys)) u->next_ps += 1000000000ull;
            else u->hstate = H_RUN;
            break;
        }
        if (res == R_ACK && u->ctl_stage == CS_DONE) {
            u->fails = 0;
            enum_done(sys);
            if (!enum_next(sys)) u->hstate = H_RUN;
        }
        break;
    }
    case H_RUN: {
        uint64_t t = 0;
        run_cdc(sys, &t);
        u->next_ps = u->sof_ps;                               /* once per frame */
        break;
    }
    default:
        u->next_ps = u->sof_ps;
        break;
    }
    sys->usb_active = true;
}

uint64_t usb_next_event_ps(rp2040_t *sys)
{
    usb_t *u = &sys->usb;
    if (!sys->usb_active) return UINT64_MAX;
    if ((u->main_ctrl & 3) != 1 || !(u->sie_ctrl & (1u << 16))) return UINT64_MAX;
    uint64_t t = u->next_ps;
    if (u->hstate >= H_RECOVER && u->sof_ps < t) t = u->sof_ps;
    return t;
}

/* 0 if usb_step() would act on the next cycle, else the earliest time at
   which it can act. */
uint64_t usb_quiet_until(rp2040_t *sys)
{
    usb_t *u = &sys->usb;
    if (!sys->usb_active) return UINT64_MAX;
    bool pulled = (u->main_ctrl & 3) == 1 && (u->sie_ctrl & (1u << 16)) && sys->usb_hz;
    if (!pulled) return (u->hstate == H_DETACHED && (u->main_ctrl & 1)) ? UINT64_MAX : 0;
    uint64_t t = u->next_ps;
    if (u->hstate >= H_RECOVER && u->sof_ps < t) t = u->sof_ps;
    return t;
}

bool usb_idle(rp2040_t *sys)
{
    usb_t *u = &sys->usb;
    /* the attach state change is the only thing that cannot be scheduled */
    bool pulled = (u->main_ctrl & 3) == 1 && (u->sie_ctrl & (1u << 16));
    return pulled == (u->hstate != H_DETACHED);
}
