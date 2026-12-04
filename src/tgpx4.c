/*
 * Fujitsu MB86235 "TGPx4" - the Model 2C-CRX math coprocessor.
 *
 * Ported from MAME's src/devices/cpu/mb86235/mb86235ops.cpp and mb86235.cpp,
 * license:BSD-3-Clause, copyright-holders: Angelo Salese, ElSemi, Ville Linde,
 * Matthew Daniels. The external memory map is model2c_state's, from
 * src/mame/sega/model2.cpp (BSD-3-Clause). See NOTICE.
 *
 * Where this differs from MAME, it says so at the spot. The differences are
 * all of one kind: the i960 here never blocks, so the coprocessor runs only
 * when the i960 asks for something from it (copro_pump in copro.c's terms),
 * and a poll that is waiting on the i960 ends that run rather than spinning.
 */

#include "model2recomp/tgpx4.h"
#include "model2recomp/bus.h"

#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

/* ST register bits. */
#define AD  0x00000001u
#define AU  0x00000002u
#define AV  0x00000004u
#define AZ  0x00000008u
#define AN  0x00000010u
#define ZC  0x00000100u
#define IL  0x00000200u
#define NR  0x00000400u
#define ZD  0x00000800u
#define RP  0x00004000u
#define LP  0x00008000u
#define MD  0x00010000u
#define MU  0x00020000u
#define MV  0x00040000u
#define MZ  0x00080000u
#define MN  0x00100000u
#define F0  0x10000000u
#define F1  0x20000000u
#define F2  0x40000000u

#define FSET(f) (c.st |= (f))
#define FCLR(f) (c.st &= ~(f))

static inline float    u2f(uint32_t v) { float f; memcpy(&f, &v, 4); return f; }
static inline uint32_t f2u(float f)    { uint32_t v; memcpy(&v, &f, 4); return v; }
#define BIT(x, n) (((x) >> (n)) & 1)

static struct {
    uint32_t pc, delay_pc, ppc;
    uint32_t aa[8], ab[8], ma[8], mb[8], ar[8];
    uint32_t sp, eb, eo, rpc, lpc;
    uint32_t prp, pwp, pr[24];
    uint32_t mod, st;
    uint32_t pcp, pcs[4];
    uint32_t pdr, ddr;
    bool     delay_slot;
    bool     stalled;       /* this instruction read an empty input FIFO */
    uint32_t stall_pc;
    int      icount;
} c;

static uint64_t s_prog[0x1000];
static uint32_t s_dram_a[0x400], s_dram_b[0x400];
static bool     s_running;
static bool     s_yield;        /* stop this run: waiting on the i960 */
static unsigned long s_bad_ops;

/* ---- FIFOs ----
 *
 * MAME's are 8 deep, and a full one halts whichever side is pushing. The
 * i960 here cannot be halted, so the buffers are deep and only the flags the
 * microcode can branch on (IFF, OFF) report the hardware's depth. */
#define FIFO_MAX   8192
#define FIFO_DEPTH 8

typedef struct { uint32_t v[FIFO_MAX]; uint32_t head, tail; } fifo_t;
static fifo_t s_in, s_out;

static uint32_t fifo_count(const fifo_t *f) { return (f->head - f->tail) % FIFO_MAX; }
static bool     fifo_empty(const fifo_t *f) { return f->head == f->tail; }
static void     fifo_clear(fifo_t *f)       { f->head = f->tail = 0; }

static void fifo_put(fifo_t *f, uint32_t v)
{
    uint32_t next = (f->head + 1) % FIFO_MAX;
    if (next == f->tail) return;    /* never in practice; drop rather than wrap */
    f->v[f->head] = v;
    f->head = next;
}

static uint32_t fifo_get(fifo_t *f)
{
    uint32_t v = f->v[f->tail];
    f->tail = (f->tail + 1) % FIFO_MAX;
    return v;
}

/* ---- memory ---- */

/* External bus, 24-bit dword addresses (model2c_state::copro_tgpx4_data_map):
 * buffer RAM at 0x400000, 0x8000 dwords mirrored through 0x7FFFFF; the copro_data ROM
 * at 0x800000-0x9FFFFF. */
static uint32_t ext_read(uint32_t addr)
{
    addr &= 0xFFFFFF;
    if (addr >= 0x400000 && addr < 0x800000)
        return bus_bufferram_read32((addr & 0x7FFF) * 4);
    if (addr >= 0x800000 && addr < 0xA00000)
        return copro_data_word(addr - 0x800000);
    return 0;
}

static void ext_write(uint32_t addr, uint32_t data)
{
    addr &= 0xFFFFFF;
    if (addr >= 0x400000 && addr < 0x800000)
        bus_bufferram_write32((addr & 0x7FFF) * 4, data);
}

static uint32_t read_abus(uint32_t addr)
{
    if ((addr & 0x3FFF) >= 0x400)
        return ext_read((addr & 0x3FFF) + (c.eb & 0xFFC000));
    return s_dram_a[addr & 0x3FF];
}

static uint32_t read_bbus(uint32_t addr) { return s_dram_b[addr & 0x3FF]; }

static void write_abus(uint32_t addr, uint32_t data)
{
    if ((addr & 0x3FFF) >= 0x400)
        ext_write((addr & 0x3FFF) + (c.eb & 0xFFC000), data);
    else
        s_dram_a[addr & 0x3FF] = data;
}

static void write_bbus(uint32_t addr, uint32_t data) { s_dram_b[addr & 0x3FF] = data; }

/* An opcode or operand MAME treats as fatal. Count it and carry on: a wrong
 * answer from the coprocessor is something the game can survive, and the
 * count says it happened. */
static void bad(const char *what, uint32_t v)
{
    if (s_bad_ops++ < 16)
        fprintf(stderr, "[tgpx4] illegal %s %02X at pc=%03X\n", what, v, c.ppc);
}

/* ---- addressing ---- */

static uint32_t decode_ea(uint32_t mode, uint32_t rx, uint32_t ry, uint32_t disp, bool bbus)
{
    uint32_t res;
    /* Circular-buffer size for the bracketed modes, from MOD. */
    uint32_t cmask = 0x1FFu >> (7 - (bbus ? ((c.mod >> 8) & 7) : ((c.mod >> 12) & 7)));

    switch (mode) {
    case 0x00: return c.ar[rx];
    case 0x01: res = c.ar[rx]; if (!c.stalled) c.ar[rx] = (c.ar[rx] + 1) & 0x3FFF; return res;
    case 0x02: res = c.ar[rx]; if (!c.stalled) c.ar[rx] = (c.ar[rx] - 1) & 0x3FFF; return res;
    case 0x03: res = c.ar[rx]; if (!c.stalled) c.ar[rx] = (c.ar[rx] + disp) & 0x3FFF; return res;
    case 0x04: return c.ar[rx] + c.ar[ry];
    case 0x05: res = c.ar[ry]; if (!c.stalled) c.ar[ry] = (c.ar[ry] + 1) & 0x3FFF; return c.ar[rx] + res;
    case 0x06: res = c.ar[ry]; if (!c.stalled) c.ar[ry] = (c.ar[ry] - 1) & 0x3FFF; return c.ar[rx] + res;
    case 0x07: res = c.ar[ry]; if (!c.stalled) c.ar[ry] = (c.ar[ry] + disp) & 0x3FFF; return c.ar[rx] + res;
    case 0x08: return c.ar[rx] + (bbus ? (c.ar[ry] & 0x7F) : (c.ar[ry] >> 7));
    case 0x09: return c.ar[rx] + (bbus ? (c.ar[ry] >> 7) : (c.ar[ry] & 0x7F));
    case 0x0A: return c.ar[rx] + disp;
    case 0x0B: return c.ar[rx] + c.ar[ry] + disp;
    case 0x0D: res = c.ar[ry] & cmask; if (!c.stalled) c.ar[ry] = (c.ar[ry] + 1) & 0x3FFF; return c.ar[rx] + res;
    case 0x0E: res = c.ar[ry] & cmask; if (!c.stalled) c.ar[ry] = (c.ar[ry] - 1) & 0x3FFF; return c.ar[rx] + res;
    case 0x0F: res = c.ar[ry] & cmask; if (!c.stalled) c.ar[ry] = (c.ar[ry] + disp) & 0x3FFF; return c.ar[rx] + res;
    }
    bad("ea mode", mode);
    return 0;
}

/* ---- ALU and multiplier ---- */

static void flags_d(uint32_t v) { FCLR(AN|AZ); if (v & 0x80000000u) FSET(AN); if (v == 0) FSET(AZ); }
static void flags_f(float v)    { FCLR(AN|AZ); if (v < 0.0f) FSET(AN); if (v == 0.0f) FSET(AZ); }
static void flags_i(int32_t v)  { FCLR(AN|AZ); if (v < 0) FSET(AN); if (v == 0) FSET(AZ); }

/* Float to int the way x86 does it, since that is what MAME's int(f) gives on
 * the machines it is checked on: out of range and NaN become INT32_MIN. In C
 * the cast itself would be undefined. */
static int32_t f2i(float f)
{
    if (!(f >= -2147483648.0f && f < 2147483648.0f)) return INT32_MIN;
    return (int32_t)f;
}

static void prp_inc(void) { if (++c.prp >= 24) c.prp = 0; }
static void prp_dec(void) { if (c.prp == 0) c.prp = 24; c.prp--; }
static void pwp_inc(void) { if (++c.pwp >= 24) c.pwp = 0; }

static uint32_t get_prx(uint32_t which)
{
    uint32_t res = c.pr[c.prp];
    switch (which & 7) {
    case 0: break;
    case 1: prp_inc(); break;
    case 2: prp_dec(); break;
    case 3: c.prp = 0; break;
    default: bad("prx", which & 7); break;
    }
    return res;
}

static uint32_t get_constfloat(uint32_t which)
{
    static const float t[8] = { -1.0f, 0.0f, 0.5f, 1.0f, 1.5f, 2.0f, 3.0f, 5.0f };
    return f2u(t[which & 7]);
}

static uint32_t get_constint(uint32_t which)
{
    switch (which & 7) {
    case 0: return 0;
    case 1: return 1;
    case 2: return 0xFFFFFFFFu;
    }
    bad("constint", which);
    return 0;
}

static uint32_t get_alureg(uint32_t which, bool fp)
{
    switch (which >> 3) {
    case 0: return c.aa[which & 7];
    case 1: return c.ab[which & 7];
    case 2: return get_prx(which & 7);
    default: return fp ? get_constfloat(which) : get_constint(which);
    }
}

static uint32_t get_mulreg(uint32_t which, bool fp)
{
    switch (which >> 3) {
    case 0: return c.ma[which & 7];
    case 1: return c.mb[which & 7];
    case 2: return get_prx(which & 7);
    default: return fp ? get_constfloat(which) : get_constint(which);
    }
}

/* ALU and multiplier results both land here: MA, MB, AA, AB. */
static void set_alureg(uint32_t which, uint32_t v)
{
    switch ((which >> 3) & 3) {
    case 0: c.ma[which & 7] = v; break;
    case 1: c.mb[which & 7] = v; break;
    case 2: c.aa[which & 7] = v; break;
    case 3: c.ab[which & 7] = v; break;
    }
}

static void aluop(uint32_t op, uint32_t s1, uint32_t s2, uint32_t imm, uint32_t dst)
{
    switch (op) {
    case 0x00: case 0x01: case 0x02: case 0x03: {     /* FADD FADDZ FSUB FSUBZ */
        float d = (op & 2) ? u2f(s2) - u2f(s1) : u2f(s1) + u2f(s2);
        if (op & 1) { FCLR(ZC); if (d < 0.0f) { FSET(ZC); d = 0.0f; } }
        flags_f(d);
        set_alureg(dst, f2u(d));
        break;
    }
    case 0x04: case 0x06: {                           /* FCMP FABC */
        float d = (op & 2) ? fabsf(u2f(s2)) - fabsf(u2f(s1)) : u2f(s2) - u2f(s1);
        flags_f(d);
        break;
    }
    case 0x05: {                                      /* FABS */
        float d = fabsf(u2f(s1));
        flags_f(d);
        set_alureg(dst, f2u(d));
        break;
    }
    case 0x07:                                        /* NOP */
        break;
    case 0x08: case 0x09: {                           /* FEA FES */
        /* Add to or subtract from the exponent field. MAME masks with
         * 0x7F800000, which keeps the old exponent and drops sign and
         * mantissa, then ORs the new one over it; the operation's own name
         * says the rest of the word is kept and the exponent replaced. */
        uint32_t e = (s1 >> 23) & 0xFF;
        e = ((op & 1) ? e - imm : e + imm) & 0xFF;
        uint32_t r = (s1 & ~0x7F800000u) | (e << 23);
        flags_d(r);
        set_alureg(dst, r);
        break;
    }
    case 0x0A: {                                      /* FRCP */
        float f = u2f(s1);
        FCLR(ZD); if (f == 0.0f) FSET(ZD);
        f = 1.0f / f;
        flags_f(f);
        set_alureg(dst, f2u(f));
        break;
    }
    case 0x0B: {                                      /* FRSQ */
        float f = u2f(s1);
        FCLR(NR); if (f <= 0.0f) FSET(NR);
        f = 1.0f / sqrtf(f);
        flags_f(f);
        set_alureg(dst, f2u(f));
        break;
    }
    case 0x0C: {                                      /* FLOG */
        /* Base-2 log. MAME divides the natural log by log10(2), which is
         * neither; its own comment says log2. */
        float f = u2f(s1);
        FCLR(IL); if (f <= 0.0f) FSET(IL);
        f = log2f(f);
        flags_f(f);
        set_alureg(dst, f2u(f));
        break;
    }
    case 0x0D: {                                      /* CIF */
        float f = (float)(int32_t)s1;
        flags_f(f);
        set_alureg(dst, f2u(f));
        break;
    }
    case 0x0E: {                                      /* CFI */
        int32_t v = f2i(u2f(s1));
        flags_i(v);
        set_alureg(dst, (uint32_t)v);
        break;
    }
    case 0x0F: {                                      /* CFIB: clamp to a byte */
        float f = u2f(s1);
        uint32_t r;
        if (f < 0.0f)               { FSET(AU); r = 0; }
        else if (!(f < 4294967296.0f)) r = 0xFFFFFFFFu;
        else                        r = (uint32_t)f;
        FCLR(AZ); if (r == 0) FSET(AZ);
        if (r > 0xFF) { FSET(AV); r = 0xFF; }
        set_alureg(dst, r);
        break;
    }
    case 0x10: case 0x11: case 0x12: case 0x13: {     /* ADD ADDZ SUB SUBZ */
        int32_t r = (int32_t)((op & 2) ? s2 - s1 : s1 + s2);
        if (op & 1) { FCLR(ZC); if (r < 0) { FSET(ZC); r = 0; } }
        flags_i(r);
        set_alureg(dst, (uint32_t)r);
        break;
    }
    case 0x14:                                        /* CMP */
        flags_i((int32_t)(s2 - s1));
        break;
    case 0x15:                                        /* ABS */
        s1 &= 0x7FFFFFFFu;
        flags_d(s1);
        set_alureg(dst, s1);
        break;
    case 0x16: case 0x17:                             /* ATR ATRZ */
        if (op & 1) { FCLR(ZC); if (s1 & 0x80000000u) { FSET(ZC); s1 = 0; } }
        set_alureg(dst, s1);
        break;
    case 0x18: flags_d(s1 & s2); set_alureg(dst, s1 & s2); break;     /* AND */
    case 0x19: flags_d(s1 | s2); set_alureg(dst, s1 | s2); break;     /* OR  */
    case 0x1A: flags_d(s1 ^ s2); set_alureg(dst, s1 ^ s2); break;     /* XOR */
    case 0x1B: flags_d(~s1);     set_alureg(dst, ~s1);     break;     /* NOT */
    case 0x1C: {                                      /* LSR */
        uint32_t r = imm < 32 ? s1 >> imm : 0;
        flags_d(r); set_alureg(dst, r);
        break;
    }
    case 0x1D: {                                      /* LSL */
        uint32_t r = imm < 32 ? s1 << imm : 0;
        flags_d(r); set_alureg(dst, r);
        break;
    }
    case 0x1E: {                                      /* ASR */
        int32_t v = (int32_t)s1;
        int32_t r = imm < 32 ? (v < 0 ? ~(~v >> imm) : v >> imm) : (v < 0 ? -1 : 0);
        flags_i(r); set_alureg(dst, (uint32_t)r);
        break;
    }
    case 0x1F: {                                      /* ASL */
        int32_t r = (int32_t)(imm < 32 ? s1 << imm : 0);
        flags_i(r); set_alureg(dst, (uint32_t)r);
        break;
    }
    }
}

static void mulop(bool fmul, uint32_t s1, uint32_t s2, uint32_t dst)
{
    if (fmul) {
        float r = u2f(s1) * u2f(s2);
        FCLR(MN|MZ|MD);                 /* MV and MU are sticky */
        if (r < 0.0f) FSET(MN);
        if (r == 0.0f) FSET(MZ);
        if (isinf(r)) FSET(MV);
        if (fabsf(r) < 1.17549435e-38f) FSET(MU);
        if (isnan(r)) FSET(MD);
        set_alureg(dst, f2u(r));
    } else {
        int32_t r = (int32_t)((uint32_t)((int64_t)(int32_t)s1 * (int32_t)s2));
        FCLR(MN|MZ);
        if (r < 0) FSET(MN);
        if (r == 0) FSET(MZ);
        set_alureg(dst, (uint32_t)r);
    }
}

#define GETAOP(x) ((uint32_t)((x) >> 56) & 0x1F)
#define GETAI1(x) ((uint32_t)((x) >> 52) & 0x0F)
#define GETAI2(x) ((uint32_t)((x) >> 47) & 0x1F)
#define GETAO(x)  ((uint32_t)((x) >> 42) & 0x1F)
#define GETMOP(x) ((uint32_t)((x) >> 41) & 0x01)
#define GETMI1(x) ((uint32_t)((x) >> 37) & 0x0F)
#define GETMI2(x) ((uint32_t)((x) >> 32) & 0x1F)
#define GETMO(x)  ((uint32_t)((x) >> 27) & 0x1F)

static bool alu_has_src2(uint32_t op)
{
    if ((op & 0x1C) == 0x1C) return false;     /* shifts and NOT... */
    if ((op & 0x1E) == 0x16) return false;     /* ATR */
    if ((op & 0x0F) == 0x05) return false;     /* ABS, FABS */
    if ((op & 0x18) == 0x08) return false;     /* single-operand float ops */
    return true;
}

static void do_alu1(uint64_t op)
{
    if (c.stalled) return;
    if (BIT(op, 41)) {
        uint32_t a = GETAOP(op);
        uint32_t s1 = get_alureg(GETAI1(op), false);
        uint32_t s2 = alu_has_src2(a) ? get_alureg(GETAI2(op), (a & 0x10) == 0) : 0;
        aluop(a, s1, s2, GETAI2(op), GETAO(op));
    } else {
        bool fm = GETAOP(op) != 0;
        uint32_t s1 = get_mulreg(GETAI1(op), false);
        uint32_t s2 = get_mulreg(GETAI2(op), fm);
        mulop(fm, s1, s2, GETAO(op));
    }
}

static void do_alu2(uint64_t op)
{
    if (c.stalled) return;
    uint32_t a = GETAOP(op);
    uint32_t as1 = get_alureg(GETAI1(op), false);
    uint32_t as2 = alu_has_src2(a) ? get_alureg(GETAI2(op), (a & 0x10) == 0) : 0;
    bool fm = GETMOP(op) != 0;
    uint32_t ms1 = get_mulreg(GETMI1(op), false);
    uint32_t ms2 = get_mulreg(GETMI2(op), fm);
    aluop(a, as1, as2, GETAI2(op), GETAO(op));
    mulop(fm, ms1, ms2, GETMO(op));
}

/* ---- transfers ---- */

static uint32_t get_xreg(uint32_t which)
{
    switch (which >> 3) {
    case 0: return c.ma[which & 7];
    case 1: return c.aa[which & 7];
    case 2:
        switch (which & 7) {
        case 0: return c.eb;
        case 1: return c.eb >> 14;
        case 2: return c.eb & 0x3FFF;
        case 3: return c.eo;
        case 4: return c.sp;
        case 5: return c.st;
        case 6: return c.mod;
        case 7: return c.lpc;
        }
        break;
    case 3: return c.ar[which & 7];
    case 4: return c.mb[which & 7];
    case 5: return c.ab[which & 7];
    case 6:
        switch (which & 7) {
        case 0: return c.pr[c.prp];
        case 1:                                         /* FI */
            if (fifo_empty(&s_in)) {
                /* MAME's FIFO returns zero and stalls the DSP, which then
                 * re-executes this instruction once there is data. */
                c.stalled = true;
                if (!(c.st & RP)) c.stall_pc = c.ppc;
                s_yield = true;
                return 0;
            }
            return fifo_get(&s_in);
        case 4: return c.pdr;
        case 5: return c.ddr;
        case 6: return c.prp;
        case 7: return c.pwp;
        }
        break;
    }
    bad("transfer src", which);
    return 0;
}

static void set_xreg(uint32_t which, uint32_t v)
{
    switch (which >> 3) {
    case 0: c.ma[which & 7] = v; return;
    case 1: c.aa[which & 7] = v; return;
    case 2:
        switch (which & 7) {
        case 0: c.eb = v; return;
        case 1: c.eb = (c.eb & 0x3FFF) | (v << 14); return;
        case 2: c.eb = (c.eb & 0xFFC000) | (v << 14); return;  /* sic, as MAME */
        case 3: c.eo = v; return;
        case 4: c.sp = v; return;
        case 5: c.st = v; return;
        case 6: c.mod = v; return;
        case 7: c.lpc = v; return;
        }
        return;
    case 3: c.ar[which & 7] = v & 0x3FFF; return;
    case 4: c.mb[which & 7] = v; return;
    case 5: c.ab[which & 7] = v; return;
    case 6:
        switch (which & 7) {
        case 0:
            c.pr[c.pwp] = v;
            if (!c.stalled) pwp_inc();
            return;
        case 2: case 3:                                 /* FO0, FO1 */
            fifo_put(&s_out, v);
            return;
        case 4: c.pdr = v; return;
        case 5: c.ddr = v; return;
        case 6: if (v < 24) c.prp = v; else bad("prp value", v); return;
        case 7: if (v < 24) c.pwp = v; else bad("pwp value", v); return;
        }
        break;
    }
    bad("transfer dst", which);
}

static int32_t sext6(uint32_t v) { v &= 0x3F; return (v & 0x20) ? (int32_t)v - 0x40 : (int32_t)v; }

/* Double transfer, type 1. */
static void do_alu2_trans2_1(uint64_t op)
{
    uint32_t sd = (op >> 25) & 3, ares = 0, bres = 0;

    switch (sd) {
    case 0: case 1:
        ares = get_xreg((op >> 20) & 0x1F);
        bres = get_xreg(((op >> 10) & 0xF) | 0x20);
        break;
    case 2:
        ares = read_abus(decode_ea(op & 0xF, (op >> 17) & 7, (op >> 14) & 7, 0, false));
        bres = read_bbus(decode_ea(op & 0xF, (op >> 7) & 7, (op >> 4) & 7, 0, true));
        break;
    default:
        bad("trans2_1 sd", sd);
        break;
    }

    do_alu2(op);

    switch (sd) {
    case 0: case 2:
        set_xreg((op >> 20) & 0x1F, ares);
        set_xreg(((op >> 10) & 0xF) | 0x20, bres);
        break;
    case 1:
        write_abus(decode_ea(op & 0xF, (op >> 17) & 7, (op >> 14) & 7, 0, false), ares);
        write_bbus(decode_ea(op & 0xF, (op >> 7) & 7, (op >> 4) & 7, 0, true), bres);
        break;
    }
}

/* One side of a single transfer that addresses memory: `r` is the 7-bit
 * register field, bit 6 = memory, bit 5 = B bus. */
static uint32_t mem_read7(uint64_t op, uint32_t r, uint32_t disp, uint32_t mask)
{
    bool b = (r & 0x20) != 0;
    uint32_t a = decode_ea(op & 0xF, r & 7, (op >> 4) & 7, disp, b) & mask;
    return b ? read_bbus(a) : read_abus(a);
}

static void mem_write7(uint64_t op, uint32_t r, uint32_t disp, uint32_t mask, uint32_t v)
{
    bool b = (r & 0x20) != 0;
    uint32_t a = decode_ea(op & 0xF, r & 7, (op >> 4) & 7, disp, b) & mask;
    if (b) write_bbus(a, v); else write_abus(a, v);
}

/* Single transfer, type 1 (with both ALU and multiplier). */
static void do_alu2_trans1_1(uint64_t op)
{
    uint32_t disp = (op >> 7) & 0x1F, res;

    if (BIT(op, 26)) {                                  /* external */
        if (BIT(op, 25)) {                              /* ext -> int */
            res = ext_read(c.eb + c.eo);
            do_alu2(op);
            uint32_t dr = (op >> 12) & 0x7F;
            if (dr & 0x40) mem_write7(op, dr, disp, 0x3FF, res);
            else           set_xreg(dr, res);
        } else {                                        /* int -> ext */
            uint32_t sr = (op >> 12) & 0x7F;
            res = (sr & 0x40) ? mem_read7(op, sr, disp, 0x3FF) : get_xreg(sr);
            do_alu2(op);
            ext_write(c.eb + c.eo, res);
        }
        c.eo += (uint32_t)sext6((uint32_t)(op >> 19));
        return;
    }

    uint32_t sr = (op >> 19) & 0x7F;
    if (sr == 0x58)        res = op & 0xFFF;             /* immediate */
    else if (sr & 0x40)    res = mem_read7(op, sr, disp, 0xFFFFFFFFu);
    else                   res = get_xreg(sr);

    do_alu2(op);

    uint32_t dr = (op >> 12) & 0x7F;
    if (dr == 0x58)        bad("trans1_1 dst", dr);
    else if (dr & 0x40)    mem_write7(op, dr, disp, 0xFFFFFFFFu, res);
    else                   set_xreg(dr, res);
}

/* Double transfer, type 2 (ALU or multiplier). */
static void do_alu1_trans2_2(uint64_t op)
{
    uint32_t sda = (op >> 38) & 3, sdb = (op >> 18) & 3, ares = 0, bres = 0;

    switch (sda) {
    case 0: case 1: ares = get_xreg((op >> 33) & 0x1F); break;
    case 2:
        ares = read_abus(decode_ea((op >> 20) & 0xF, (op >> 30) & 7, (op >> 27) & 7, (op >> 24) & 7, false));
        break;
    default: bad("trans2_2 sda", sda); break;
    }
    switch (sdb) {
    case 0: case 1: bres = get_xreg(((op >> 13) & 0x1F) | 0x20); break;
    case 2:
        bres = read_bbus(decode_ea(op & 0xF, (op >> 10) & 7, (op >> 7) & 7, (op >> 4) & 7, true));
        break;
    default: bad("trans2_2 sdb", sdb); break;
    }

    do_alu1(op);

    switch (sda) {
    case 0: case 2: set_xreg((op >> 28) & 0x1F, ares); break;
    case 1:
        write_abus(decode_ea((op >> 20) & 0xF, (op >> 30) & 7, (op >> 27) & 7, (op >> 24) & 7, false), ares);
        break;
    }
    switch (sdb) {
    case 0: case 2: set_xreg(((op >> 8) & 0x1F) | 0x20, bres); break;
    case 1:
        write_bbus(decode_ea(op & 0xF, (op >> 10) & 7, (op >> 7) & 7, (op >> 4) & 7, true), bres);
        break;
    }
}

/* Single transfer, type 2 (ALU or multiplier). */
static void do_alu1_trans1_2(uint64_t op)
{
    uint32_t disp = (op >> 7) & 0x3FFF, res;

    if (BIT(op, 38)) {                                  /* external */
        if (BIT(op, 37)) {                              /* ext -> int */
            res = ext_read(c.eb + c.eo);
            do_alu1(op);
            uint32_t dr = (op >> 24) & 0x7F;
            if (dr & 0x40) mem_write7(op, dr, disp, 0x3FF, res);
            else           set_xreg(dr, res);
        } else {                                        /* int -> ext */
            uint32_t sr = (op >> 24) & 0x7F;
            if (sr == 0x58)     res = op & 0xFFFFFF;
            else if (sr & 0x40) res = mem_read7(op, sr, disp, 0x3FF);
            else                res = get_xreg(sr);
            do_alu1(op);
            ext_write(c.eb + c.eo, res);
        }
        c.eo += (uint32_t)sext6((uint32_t)(op >> 31));
        return;
    }

    uint32_t sr = (op >> 31) & 0x7F;
    if (sr == 0x58)        res = op & 0xFFFFFF;
    else if (sr & 0x40)    res = mem_read7(op, sr, disp, 0xFFFFFFFFu);
    else                   res = get_xreg(sr);

    do_alu1(op);

    uint32_t dr = (op >> 24) & 0x7F;
    if (dr == 0x58)        bad("trans1_2 dst", dr);
    else if (dr & 0x40)    mem_write7(op, dr, disp, 0xFFFFFFFFu, res);
    else                   set_xreg(dr, res);
}

/* Transfer type 3: a 32-bit immediate to a register or memory. */
static void do_trans1_3(uint64_t op)
{
    uint32_t dr = (op >> 19) & 0x7F;
    uint32_t imm = (uint32_t)(op >> 27);
    if (dr & 0x40) mem_write7(op, dr, (op >> 7) & 0xFFF, 0xFFFFFFFFu, imm);
    else           set_xreg(dr, imm);
}

/* ---- control ---- */

static void push_pc(uint32_t v) { c.pcs[c.pcp] = v; c.pcp = (c.pcp + 1) & 3; }
static uint32_t pop_pc(void)    { c.pcp = (c.pcp - 1) & 3; return c.pcs[c.pcp]; }

static uint32_t control_dst(uint64_t op)
{
    uint32_t r = (op >> 6) & 7, addr = 0;
    switch ((op >> 13) & 7) {
    case 0: addr = op & 0xFFF; break;
    case 1: addr = c.ar[r]; break;
    case 2: addr = BIT(op, 11) ? c.ab[r] : c.aa[r]; break;
    case 3: addr = BIT(op, 11) ? c.mb[r] : c.ma[r]; break;
    case 4: addr = read_abus(op & 0x3FF); break;
    case 5: addr = read_bbus(op & 0x3FF); break;
    case 6: addr = read_abus(c.ar[r]); break;
    case 7: addr = read_bbus(c.ar[r]); break;
    }
    if (BIT(op, 12)) {                                  /* PC-relative */
        c.icount--;
        return (c.pc + addr) & 0xFFF;
    }
    return addr & 0xFFF;
}

static bool condition(uint32_t which)
{
    static const uint32_t table[19] = {
        MN, MZ, MV, MU, ZD, NR, IL, ZC, AN, AZ, AV, AU, MD, AD, 0, 0, F0, F1, F2
    };
    if (which < 19) return (c.st & table[which]) != 0;

    /* The FIFO conditions. A condition that is true because the i960 has not
     * caught up yet - nothing to read, no room to write - is the microcode
     * polling for it, and the i960 cannot catch up while this run holds the
     * thread. End the run; the next one starts where this left off. */
    switch (which) {
    case 20: return fifo_count(&s_in) >= FIFO_DEPTH;                  /* IFF */
    case 21: if (fifo_empty(&s_in)) { s_yield = true; return true; }  /* IFE */
             return false;
    case 22: if (fifo_count(&s_out) >= FIFO_DEPTH) { s_yield = true; return true; } /* OFF */
             return false;
    case 23: return fifo_empty(&s_out);                               /* OFE */
    case 24: return false;      /* bit 33 of the input FIFO; Model 2 has none */
    }
    bad("condition", which);
    return false;
}

static void do_alu_control(uint64_t op)
{
    uint32_t cop = (op >> 22) & 0x1F;
    uint32_t ef1 = (op >> 16) & 0x3F;
    uint32_t ef2 = op & 0xFFFF;

    switch (cop) {
    case 0x00: break;                                               /* NOP */
    case 0x01: c.rpc = (ef1 == 0x3F) ? c.ar[(ef2 >> 13) & 7] : ef2; FSET(RP); break; /* REP */
    case 0x02: c.lpc = (ef1 == 0x3F) ? c.ar[(ef2 >> 13) & 7] : ef2; FSET(LP); break; /* SETL */
    case 0x03:                                                      /* CLRF */
        if (ef1 & 1) fifo_clear(&s_in);
        if (ef1 & 2) fifo_clear(&s_out);
        break;
    case 0x04:                                                      /* PUSH */
        c.sp = (c.sp - 1) & 0x3FF;
        write_bbus(c.sp, get_xreg((ef2 >> 6) & 0x3F));
        break;
    case 0x05: break;           /* POP: after the ALU, below */
    case 0x08: c.mod = ef2; break;                                  /* SETM */
    case 0x09: c.mod = (c.mod & ~0x7000u) | ef2; break;             /* SETMCBSA */
    case 0x0A: c.mod = (c.mod & ~0x0E00u) | ef2; break;             /* SETMCBSB */
    case 0x0B: c.mod = (c.mod & ~0x0080u) | ef2; break;             /* SETMRF */
    case 0x0C: c.mod = (c.mod & ~0x0010u) | ef2; break;             /* SETMRDY */
    case 0x0D: c.mod = (c.mod & ~0x0007u) | ef2; break;             /* SETMWAIT */

    case 0x10:                                                      /* DBcc */
        if (condition(ef1)) { c.delay_slot = true; c.delay_pc = control_dst(op); }
        c.icount--;
        break;
    case 0x11:                                                      /* DBNcc */
        if (!condition(ef1)) { c.delay_slot = true; c.delay_pc = control_dst(op); }
        c.icount--;
        break;
    case 0x12:                                                      /* DJMP */
        c.delay_slot = true; c.delay_pc = control_dst(op);
        c.icount--;
        break;
    case 0x13:                                                      /* DBLP */
        if (c.st & LP) { c.delay_slot = true; c.delay_pc = (c.pc + (op & 0xFFF)) & 0xFFF; }
        if (--c.lpc == 1) FCLR(LP);
        break;
    case 0x14: case 0x15: {                                         /* DBBC DBBS */
        bool set = (c.ar[(op >> 13) & 7] >> ((op >> 16) & 0xF)) & 1;
        if (set == (cop == 0x15)) {
            c.delay_slot = true;
            c.delay_pc = (c.pc + (op & 0xFFF)) & 0xFFF;
        }
        c.icount -= 2;
        break;
    }
    case 0x18:                                                      /* DCcc */
        if (condition(ef1)) { c.delay_slot = true; c.delay_pc = control_dst(op); push_pc(c.pc + 1); }
        c.icount--;
        break;
    case 0x19:                                                      /* DCNcc */
        if (!condition(ef1)) { c.delay_slot = true; c.delay_pc = control_dst(op); push_pc(c.pc + 1); }
        c.icount--;
        break;
    case 0x1A:                                                      /* DCALL */
        c.delay_slot = true; c.delay_pc = control_dst(op); push_pc(c.pc + 1);
        break;
    case 0x1B:                                                      /* DRET */
        c.delay_slot = true; c.delay_pc = pop_pc();
        break;
    default:
        bad("control op", cop);
        break;
    }

    if (BIT(op, 63)) do_alu1(op); else do_alu2(op);

    if (cop == 0x05) {                                              /* POP */
        set_xreg((ef2 >> 6) & 0x3F, read_bbus(c.sp));
        c.sp = (c.sp + 1) & 0x3FF;
    }
}

static void execute_op(uint64_t op)
{
    switch ((op >> 61) & 7) {
    case 0: do_alu2_trans2_1(op); break;
    case 1: do_alu2_trans1_1(op); break;
    case 4: do_alu1_trans2_2(op); break;
    case 5: do_alu1_trans1_2(op); break;
    case 2: case 6: do_alu_control(op); break;
    case 7: do_trans1_3(op); break;
    default: bad("opcode type", (uint32_t)((op >> 61) & 7)); break;
    }
}

/* Run until the DSP waits on the i960 or the budget runs out. Returns false
 * on the latter. Mirrors mb86235_device::execute_run's interpreter loop. */
static bool run(int budget)
{
    c.icount = budget;
    s_yield = false;

    while (c.icount > 0) {
        bool restall = c.stalled && !(c.st & RP);
        uint32_t cur = restall ? c.stall_pc : c.pc;
        uint64_t op = s_prog[cur & 0xFFF];
        c.ppc = cur;

        if (c.delay_slot) {
            c.pc = c.delay_pc;
            c.delay_slot = false;
        } else if (!c.stalled) {
            if (c.st & RP) {
                if (--c.rpc == 1) FCLR(RP);
            } else {
                c.pc++;
            }
        }

        c.stalled = false;
        execute_op(op);
        c.icount--;

        if (s_yield) return true;
    }
    return false;
}

/* ---- i960-facing ---- */

void tgpx4_init(void)
{
    memset(&c, 0, sizeof(c));
    memset(s_dram_a, 0, sizeof(s_dram_a));
    memset(s_dram_b, 0, sizeof(s_dram_b));
    fifo_clear(&s_in);
    fifo_clear(&s_out);
    s_running = false;
    s_bad_ops = 0;
}

void tgpx4_upload(uint32_t index, uint32_t data)
{
    uint32_t slot = (index / 2) & 0xFFF;
    if (index & 1)
        s_prog[slot] = (s_prog[slot] & 0xFFFFFFFFull) | ((uint64_t)data << 32);
    else
        s_prog[slot] = (s_prog[slot] & 0xFFFFFFFF00000000ull) | data;
}

void tgpx4_halt(void)
{
    s_running = false;
}

/* MAME only releases the halt line here, so a second upload would resume
 * wherever the first program stopped. Every Model 2C title uploads once, at
 * boot; starting from zero is what that one upload sees in MAME too. */
void tgpx4_boot(void)
{
    uint32_t keep_mod = c.mod;
    memset(&c, 0, sizeof(c));
    c.mod = keep_mod;
    s_running = true;
}

static void pump(void)
{
    if (!s_running) return;
    /* Nothing new to chew on and something already waiting to be read. */
    if (fifo_empty(&s_in) && !fifo_empty(&s_out)) return;

    static unsigned long told;
    if (!run(2000000) && told++ < 8)
        fprintf(stderr, "[tgpx4] budget exhausted at pc=%03X\n", c.ppc);
}

void tgpx4_fifo_push(uint32_t data)
{
    fifo_put(&s_in, data);
}

uint32_t tgpx4_fifo_pop(void)
{
    pump();
    if (fifo_empty(&s_out)) return 0;
    return fifo_get(&s_out);
}

bool tgpx4_output_empty(void)
{
    pump();
    return fifo_empty(&s_out);
}
