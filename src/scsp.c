// license:BSD-3-Clause
// copyright-holders:ElSemi, R. Belmont
// thanks-to: kingshriek
/*
 * Sega/Yamaha YMF292-F (SCSP) emulation, ported to C from MAME's
 * devices/sound/scsp.cpp and devices/sound/scspdsp.cpp. See NOTICE.
 *
 *   By ElSemi. MAME/M1 conversion and cleanup by R. Belmont. Additional code
 *   and bugfixes by kingshriek. DMA rewritten by Angelo Salese.
 *
 * The chip has 32 voices ("slots"). Each plays a sample from sound RAM or
 * takes part in an FM construct, whose waveform still comes from RAM. A
 * 128-step DSP adds effects such as reverb.
 *
 * What changed in the port: the chip is a singleton with C linkage; MAME's
 * emu_timers are countdowns in sample periods, ticked by scsp_sample(); the
 * sound stream is a per-sample call; output gain (MVOL) is applied in the
 * mix; and the noise generator is a local LCG instead of machine().rand().
 * The DMA only ever moves words between the chip and sound RAM here.
 */
#include "model2recomp/scsp.h"

#include <math.h>
#include <string.h>

#define SHIFT       12
#define LFO_SHIFT   8
#define FIX(v)      ((uint32_t)((float)(1 << SHIFT) * (v)))
#define EG_SHIFT    16

typedef int8_t   s8;
typedef int16_t  s16;
typedef int32_t  s32;
typedef int64_t  s64;
typedef uint8_t  u8;
typedef uint16_t u16;
typedef uint32_t u32;

/* ---------------------------------------------------------------- state */

enum { SCSP_ATTACK, SCSP_DECAY1, SCSP_DECAY2, SCSP_RELEASE };

typedef struct {
    int volume;
    int state;
    int step;
    int AR, D1R, D2R, RR, DL;
    u8 EGHOLD;
    u8 LPLINK;
} eg_t;

typedef struct {
    u16 phase;
    u32 phase_step;
    int *table;
    int *scale;
} lfo_t;

typedef struct {
    union { u16 data[0x10]; u8 datab[0x20]; } udata;
    u8 Backwards;
    u8 active;
    u32 cur_addr;
    u32 nxt_addr;
    u32 step;
    eg_t EG;
    lfo_t PLFO;
    lfo_t ALFO;
    int slot;
    s16 Prev;
} slot_t;

typedef struct {
    u32 RBP;
    u32 RBL;
    s16 COEF[64];
    u16 MADRS[32];
    u16 MPRO[128 * 4];
    s32 TEMP[128];
    s32 MEMS[32];
    u32 DEC;
    s32 MIXS[16];
    s16 EXTS[2];
    s16 EFREG[16];
    int Stopped;
    int LastStep;
} dsp_t;

static struct {
    u8 *ram;
    u32 ram_mask;
    scsp_irq_fn irq;

    union { u16 data[0x30 / 2]; u8 datab[0x30]; } udata;
    slot_t Slots[32];
    s16 RINGBUF[128];
    u8 BUFPTR;

    u32 IrqTimA, IrqTimBC, IrqMidi;
    u8 MidiOutStack[32];
    u8 MidiOutW, MidiOutR;
    u8 MidiStack[32];
    u8 MidiW, MidiR;

    s32 EG_TABLE[0x400];
    int LPANTABLE[0x10000];
    int RPANTABLE[0x10000];
    int TimPris[3];
    int TimCnt[3];
    /* Samples until each timer fires; -1 when it is not running. */
    s32 timer_left[3];

    struct { u32 dmea; u16 drga; u16 dtlg; u8 dgate; u8 ddir; } dma;
    u16 mcieb, mcipd;

    int ARTABLE[64], DRTABLE[64];
    dsp_t DSP;
    s16 *RBUFDST;

    int PLFO_TRI[256], PLFO_SQR[256], PLFO_SAW[256], PLFO_NOI[256];
    int ALFO_TRI[256], ALFO_SQR[256], ALFO_SAW[256], ALFO_NOI[256];
    int PSCALES[8][256];
    int ASCALES[8][256];

    u32 rng;
} S;

#define m_udata S.udata

static u32 rnd(void)
{
    S.rng = S.rng * 1103515245u + 12345u;
    return S.rng >> 8;
}

static void irq_cb(u32 level, int asserted)
{
    if (S.irq)
        S.irq((int)level, asserted);
}

/* The chip's own address space: sound RAM, big-endian words. */
static u8 ram_r8(u32 a)  { return S.ram[a & S.ram_mask]; }
static u16 ram_r16(u32 a)
{
    a &= S.ram_mask & ~1u;
    return (u16)((S.ram[a] << 8) | S.ram[a + 1]);
}
static void ram_w16(u32 a, u16 v)
{
    a &= S.ram_mask & ~1u;
    S.ram[a] = (u8)(v >> 8);
    S.ram[a + 1] = (u8)v;
}

static s32 sext(s32 v, int bits)
{
    return (s32)((u32)v << (32 - bits)) >> (32 - bits);
}

static s32 clamp32(s32 v, s32 lo, s32 hi) { return v < lo ? lo : v > hi ? hi : v; }

/* ------------------------------------------------------------ registers */

#define KEYONEX(slot)   ((slot->udata.data[0x0] >> 0x0) & 0x1000)
#define KEYONB(slot)    ((slot->udata.data[0x0] >> 0x0) & 0x0800)
#define SBCTL(slot)     ((slot->udata.data[0x0] >> 0x9) & 0x0003)
#define SSCTL(slot)     ((slot->udata.data[0x0] >> 0x7) & 0x0003)
#define LPCTL(slot)     ((slot->udata.data[0x0] >> 0x5) & 0x0003)
#define PCM8B(slot)     ((slot->udata.data[0x0] >> 0x0) & 0x0010)
#define SA(slot)        (((slot->udata.data[0x0] & 0xF) << 16) | (slot->udata.data[0x1]))
#define LSA(slot)       (slot->udata.data[0x2])
#define LEA(slot)       (slot->udata.data[0x3])
#define D2R(slot)       ((slot->udata.data[0x4] >> 0xB) & 0x001F)
#define D1R(slot)       ((slot->udata.data[0x4] >> 0x6) & 0x001F)
#define EGHOLD(slot)    ((slot->udata.data[0x4] >> 0x0) & 0x0020)
#define AR(slot)        ((slot->udata.data[0x4] >> 0x0) & 0x001F)
#define LPSLNK(slot)    ((slot->udata.data[0x5] >> 0x0) & 0x4000)
#define KRS(slot)       ((slot->udata.data[0x5] >> 0xA) & 0x000F)
#define DL(slot)        ((slot->udata.data[0x5] >> 0x5) & 0x001F)
#define RR(slot)        ((slot->udata.data[0x5] >> 0x0) & 0x001F)
#define STWINH(slot)    ((slot->udata.data[0x6] >> 0x0) & 0x0200)
#define SDIR(slot)      ((slot->udata.data[0x6] >> 0x0) & 0x0100)
#define TL(slot)        ((slot->udata.data[0x6] >> 0x0) & 0x00FF)
#define MDL(slot)       ((slot->udata.data[0x7] >> 0xC) & 0x000F)
#define MDXSL(slot)     ((slot->udata.data[0x7] >> 0x6) & 0x003F)
#define MDYSL(slot)     ((slot->udata.data[0x7] >> 0x0) & 0x003F)
#define OCT(slot)       ((slot->udata.data[0x8] >> 0xB) & 0x000F)
#define FNS(slot)       ((slot->udata.data[0x8] >> 0x0) & 0x03FF)
#define LFORE(slot)     ((slot->udata.data[0x9] >> 0x0) & 0x8000)
#define LFOF(slot)      ((slot->udata.data[0x9] >> 0xA) & 0x001F)
#define PLFOWS(slot)    ((slot->udata.data[0x9] >> 0x8) & 0x0003)
#define PLFOS(slot)     ((slot->udata.data[0x9] >> 0x5) & 0x0007)
#define ALFOWS(slot)    ((slot->udata.data[0x9] >> 0x3) & 0x0003)
#define ALFOS(slot)     ((slot->udata.data[0x9] >> 0x0) & 0x0007)
#define ISEL(slot)      ((slot->udata.data[0xA] >> 0x3) & 0x000F)
#define IMXL(slot)      ((slot->udata.data[0xA] >> 0x0) & 0x0007)
#define DISDL(slot)     ((slot->udata.data[0xB] >> 0xD) & 0x0007)
#define DIPAN(slot)     ((slot->udata.data[0xB] >> 0x8) & 0x001F)
#define EFSDL(slot)     ((slot->udata.data[0xB] >> 0x5) & 0x0007)
#define EFPAN(slot)     ((slot->udata.data[0xB] >> 0x0) & 0x001F)

/* Envelope times in ms */
static const double ARTimes[64] = {100000/*infinity*/,100000/*infinity*/,8100.0,6900.0,6000.0,4800.0,4000.0,3400.0,3000.0,2400.0,2000.0,1700.0,1500.0,
    1200.0,1000.0,860.0,760.0,600.0,500.0,430.0,380.0,300.0,250.0,220.0,190.0,150.0,130.0,110.0,95.0,
    76.0,63.0,55.0,47.0,38.0,31.0,27.0,24.0,19.0,15.0,13.0,12.0,9.4,7.9,6.8,6.0,4.7,3.8,3.4,3.0,2.4,
    2.0,1.8,1.6,1.3,1.1,0.93,0.85,0.65,0.53,0.44,0.40,0.35,0.0,0.0};
static const double DRTimes[64] = {100000/*infinity*/,100000/*infinity*/,118200.0,101300.0,88600.0,70900.0,59100.0,50700.0,44300.0,35500.0,29600.0,25300.0,22200.0,17700.0,
    14800.0,12700.0,11100.0,8900.0,7400.0,6300.0,5500.0,4400.0,3700.0,3200.0,2800.0,2200.0,1800.0,1600.0,1400.0,1100.0,
    920.0,790.0,690.0,550.0,460.0,390.0,340.0,270.0,230.0,200.0,170.0,140.0,110.0,98.0,85.0,68.0,57.0,49.0,43.0,34.0,
    28.0,25.0,22.0,18.0,14.0,12.0,11.0,8.5,7.1,6.1,5.4,4.3,3.6,3.1};

#define MEM4B()     ((m_udata.data[0] >> 0x0) & 0x0200)
#define DAC18B()    ((m_udata.data[0] >> 0x0) & 0x0100)
#define MVOL()      ((m_udata.data[0] >> 0x0) & 0x000F)
#define RBL()       ((m_udata.data[1] >> 0x7) & 0x0003)
#define RBP()       ((m_udata.data[1] >> 0x0) & 0x003F)

#define SCILV0()    ((m_udata.data[0x24/2] >> 0x0) & 0xff)
#define SCILV1()    ((m_udata.data[0x26/2] >> 0x0) & 0xff)
#define SCILV2()    ((m_udata.data[0x28/2] >> 0x0) & 0xff)

#define SCIEX0  0
#define SCIEX1  1
#define SCIEX2  2
#define SCIMID  3
#define SCIDMA  4
#define SCIIRQ  5
#define SCITMA  6
#define SCITMB  7

static const float SDLT[8] = {-1000000.0f,-36.0f,-30.0f,-24.0f,-18.0f,-12.0f,-6.0f,0.0f};

static u16 r16(u32 addr);
static void w16(u32 addr, u16 val);

/* ------------------------------------------------------------------ DSP */

static u16 PACK(s32 val)
{
    int const sign = (val >> 23) & 1;
    u32 temp = (u32)(val ^ (val << 1)) & 0xFFFFFF;
    int exponent = 0;
    for (int k = 0; k < 12; k++) {
        if (temp & 0x800000)
            break;
        temp <<= 1;
        exponent += 1;
    }
    if (exponent < 12)
        val = (val << exponent) & 0x3FFFFF;
    else
        val <<= 11;
    val >>= 11;
    val &= 0x7FF;
    val |= sign << 15;
    val |= exponent << 11;
    return (u16)val;
}

static s32 UNPACK(u16 val)
{
    int const sign = (val >> 15) & 1;
    int exponent = (val >> 11) & 0xF;
    int const mantissa = val & 0x7FF;
    s32 uval = mantissa << 11;
    if (exponent > 11) {
        exponent = 11;
        uval |= sign << 22;
    } else {
        uval |= (sign ^ 1) << 22;
    }
    uval |= sign << 23;
    uval = sext(uval, 24);
    uval >>= exponent;
    return uval;
}

static void dsp_init(dsp_t *d)
{
    memset(d, 0, sizeof(*d));
    d->RBL = 8 * 1024;
    d->Stopped = 1;
}

static void dsp_step(dsp_t *d)
{
    if (d->Stopped)
        return;

    memset(d->EFREG, 0, sizeof(d->EFREG));

    s32 ACC = 0;
    s32 MEMVAL = 0;
    s32 FRC_REG = 0;
    s32 Y_REG = 0;
    u32 ADRS_REG = 0;

    for (int step = 0; step < d->LastStep; ++step) {
        u16 *const IPtr = d->MPRO + (step * 4);

        u32 const TRA   = (IPtr[0] >>  8) & 0x7f;
        u32 const TWT   = (IPtr[0] >>  7) & 0x01;
        u32 const TWA   = (IPtr[0] >>  0) & 0x7f;

        u32 const XSEL  = (IPtr[1] >> 15) & 0x01;
        u32 const YSEL  = (IPtr[1] >> 13) & 0x03;
        u32 const IRA   = (IPtr[1] >>  6) & 0x3f;
        u32 const IWT   = (IPtr[1] >>  5) & 0x01;
        u32 const IWA   = (IPtr[1] >>  0) & 0x1f;

        u32 const TABLE = (IPtr[2] >> 15) & 0x01;
        u32 const MWT   = (IPtr[2] >> 14) & 0x01;
        u32 const MRD   = (IPtr[2] >> 13) & 0x01;
        u32 const EWT   = (IPtr[2] >> 12) & 0x01;
        u32 const EWA   = (IPtr[2] >>  8) & 0x0f;
        u32 const ADRL  = (IPtr[2] >>  7) & 0x01;
        u32 const FRCL  = (IPtr[2] >>  6) & 0x01;
        u32 const SHFT  = (IPtr[2] >>  4) & 0x03;
        u32 const YRL   = (IPtr[2] >>  3) & 0x01;
        u32 const NEGB  = (IPtr[2] >>  2) & 0x01;
        u32 const ZERO  = (IPtr[2] >>  1) & 0x01;
        u32 const BSEL  = (IPtr[2] >>  0) & 0x01;

        u32 const NOFL  = (IPtr[3] >> 15) & 0x01;
        u32 const COEF  = (IPtr[3] >>  9) & 0x3f;

        u32 const MASA  = (IPtr[3] >>  2) & 0x1f;
        u32 const ADREB = (IPtr[3] >>  1) & 0x01;
        u32 const NXADR = (IPtr[3] >>  0) & 0x01;

        s32 INPUTS;
        if (IRA <= 0x1f)
            INPUTS = d->MEMS[IRA];
        else if (IRA <= 0x2F)
            INPUTS = d->MIXS[IRA - 0x20] << 4;
        else if (IRA <= 0x31)
            INPUTS = d->EXTS[IRA - 0x30] << 8;
        else
            return;

        INPUTS = sext(INPUTS, 24);

        if (IWT) {
            d->MEMS[IWA] = MEMVAL;
            if (IRA == IWA)
                INPUTS = MEMVAL;
        }

        s32 B;
        if (!ZERO) {
            if (BSEL)
                B = ACC;
            else
                B = sext(d->TEMP[(TRA + d->DEC) & 0x7f], 24);
            if (NEGB)
                B = 0 - B;
        } else {
            B = 0;
        }

        s32 X;
        if (XSEL)
            X = INPUTS;
        else
            X = sext(d->TEMP[(TRA + d->DEC) & 0x7f], 24);

        s32 Y = 0;
        if (YSEL == 0)
            Y = FRC_REG;
        else if (YSEL == 1)
            Y = d->COEF[COEF] >> 3;
        else if (YSEL == 2)
            Y = (Y_REG >> 11) & 0x1fff;
        else if (YSEL == 3)
            Y = (Y_REG >> 4) & 0x0fff;

        if (YRL)
            Y_REG = INPUTS;

        s32 SHIFTED = 0;
        if (SHFT == 0)
            SHIFTED = clamp32(ACC, -0x00800000, 0x007fffff);
        else if (SHFT == 1)
            SHIFTED = clamp32(ACC * 2, -0x00800000, 0x007fffff);
        else if (SHFT == 2)
            SHIFTED = sext(ACC * 2, 24);
        else if (SHFT == 3)
            SHIFTED = sext(ACC, 24);

        Y = sext(Y, 13);

        s64 const v = ((s64)X * (s64)Y) >> 12;
        ACC = (int)(v + B);

        if (TWT)
            d->TEMP[(TWA + d->DEC) & 0x7f] = SHIFTED;

        if (FRCL) {
            if (SHFT == 3)
                FRC_REG = SHIFTED & 0x0fff;
            else
                FRC_REG = (SHIFTED >> 11) & 0x1fff;
        }

        if (MRD || MWT) {
            u32 ADDR = d->MADRS[MASA];
            if (!TABLE)
                ADDR += d->DEC;
            if (ADREB)
                ADDR += ADRS_REG & 0x0FFF;
            if (NXADR)
                ADDR++;
            if (!TABLE)
                ADDR &= d->RBL - 1;
            else
                ADDR &= 0xffff;
            ADDR += d->RBP << 12;
            ADDR <<= 1;
            if (MRD && (step & 1)) {
                if (NOFL)
                    MEMVAL = ram_r16(ADDR) << 8;
                else
                    MEMVAL = UNPACK(ram_r16(ADDR));
            }
            if (MWT && (step & 1)) {
                if (NOFL)
                    ram_w16(ADDR, (u16)(SHIFTED >> 8));
                else
                    ram_w16(ADDR, PACK(SHIFTED));
            }
        }

        if (ADRL) {
            if (SHFT == 3)
                ADRS_REG = (SHIFTED >> 12) & 0xfff;
            else
                ADRS_REG = INPUTS >> 16;
        }

        if (EWT)
            d->EFREG[EWA] += SHIFTED >> 8;
    }
    --d->DEC;
    memset(d->MIXS, 0, sizeof(d->MIXS));
}

static void dsp_set_sample(dsp_t *d, s32 sample, int SEL)
{
    d->MIXS[SEL] += sample;
}

static void dsp_start(dsp_t *d)
{
    d->Stopped = 0;
    int i;
    for (i = 127; i >= 0; --i) {
        u16 const *const IPtr = d->MPRO + (i * 4);
        if (IPtr[0] || IPtr[1] || IPtr[2] || IPtr[3])
            break;
    }
    d->LastStep = i + 1;
}

/* ------------------------------------------------------------ interrupts */

static u8 DecodeSCI(u8 irq)
{
    u8 SCI = 0;
    SCI |= (SCILV0() & (1 << irq)) ? 1 : 0;
    SCI |= ((SCILV1() & (1 << irq)) ? 1 : 0) << 1;
    SCI |= ((SCILV2() & (1 << irq)) ? 1 : 0) << 2;
    return SCI;
}

static void CheckPendingIRQ(void)
{
    u32 pend = m_udata.data[0x20/2];
    u32 en = m_udata.data[0x1e/2];
    if (S.MidiW != S.MidiR) {
        m_udata.data[0x20/2] |= 8;
        pend |= 8;
    }
    if (!pend)
        return;
    if ((pend & 0x40) && (en & 0x40)) { irq_cb(S.IrqTimA, 1); return; }
    if ((pend & 0x80) && (en & 0x80)) { irq_cb(S.IrqTimBC, 1); return; }
    if ((pend & 0x100) && (en & 0x100)) { irq_cb(S.IrqTimBC, 1); return; }
    if ((pend & 8) && (en & 8)) { irq_cb(S.IrqMidi, 1); return; }

    irq_cb(0, 0);
}

/* The main-CPU interrupt (MCIEB/MCIPD) goes nowhere on a Model 2; MAME's
 * driver leaves it unconnected. The pending bits are still kept so a read
 * sees what the 68000 wrote. */
static void MainCheckPendingIRQ(u16 irq_type)
{
    S.mcipd |= irq_type;
}

static void ResetInterrupts(void)
{
    u32 reset = m_udata.data[0x22/2];

    if (reset & 0x40)
        irq_cb(S.IrqTimA, 0);
    if (reset & 0x180)
        irq_cb(S.IrqTimBC, 0);
    if (reset & 0x8)
        irq_cb(S.IrqMidi, 0);

    CheckPendingIRQ();
}

static void timerA_cb(void)
{
    S.TimCnt[0] = 0xFFFF;
    m_udata.data[0x20/2] |= 0x40;
    m_udata.data[0x18/2] &= 0xff00;
    m_udata.data[0x18/2] |= S.TimCnt[0] >> 8;

    CheckPendingIRQ();
    MainCheckPendingIRQ(0x40);
}

static void timerB_cb(void)
{
    S.TimCnt[1] = 0xFFFF;
    m_udata.data[0x20/2] |= 0x80;
    m_udata.data[0x1a/2] &= 0xff00;
    m_udata.data[0x1a/2] |= S.TimCnt[1] >> 8;

    CheckPendingIRQ();
}

static void timerC_cb(void)
{
    S.TimCnt[2] = 0xFFFF;
    m_udata.data[0x20/2] |= 0x100;
    m_udata.data[0x1c/2] &= 0xff00;
    m_udata.data[0x1c/2] |= S.TimCnt[2] >> 8;

    CheckPendingIRQ();
}

/* ------------------------------------------------------------- envelope */

static int Get_AR(int base, int R)
{
    int Rate = base + (R << 1);
    return S.ARTABLE[clamp32(Rate, 0, 63)];
}

static int Get_DR(int base, int R)
{
    int Rate = base + (R << 1);
    return S.DRTABLE[clamp32(Rate, 0, 63)];
}

static void Compute_EG(slot_t *slot)
{
    int octave = (OCT(slot) ^ 8) - 8;
    int rate;
    if (KRS(slot) != 0xf)
        rate = octave + 2 * KRS(slot) + ((FNS(slot) >> 9) & 1);
    else
        rate = 0;

    slot->EG.volume = 0x17F << EG_SHIFT;
    slot->EG.AR = Get_AR(rate, AR(slot));
    slot->EG.D1R = Get_DR(rate, D1R(slot));
    slot->EG.D2R = Get_DR(rate, D2R(slot));
    slot->EG.RR = Get_DR(rate, RR(slot));
    slot->EG.DL = 0x1f - DL(slot);
    slot->EG.EGHOLD = EGHOLD(slot);
}

static void StopSlot(slot_t *slot, int keyoff);

static int EG_Update(slot_t *slot)
{
    switch (slot->EG.state) {
    case SCSP_ATTACK:
        slot->EG.volume += slot->EG.AR;
        if (slot->EG.volume >= (0x3ff << EG_SHIFT)) {
            if (!LPSLNK(slot)) {
                slot->EG.state = SCSP_DECAY1;
                if (slot->EG.D1R >= (1024 << EG_SHIFT))
                    slot->EG.state = SCSP_DECAY2;
            }
            slot->EG.volume = 0x3ff << EG_SHIFT;
        }
        if (slot->EG.EGHOLD)
            return 0x3ff << (SHIFT - 10);
        break;
    case SCSP_DECAY1:
        slot->EG.volume -= slot->EG.D1R;
        if (slot->EG.volume <= 0)
            slot->EG.volume = 0;
        if (slot->EG.volume >> (EG_SHIFT + 5) <= slot->EG.DL)
            slot->EG.state = SCSP_DECAY2;
        break;
    case SCSP_DECAY2:
        if (D2R(slot) == 0)
            return (slot->EG.volume >> EG_SHIFT) << (SHIFT - 10);
        slot->EG.volume -= slot->EG.D2R;
        if (slot->EG.volume <= 0)
            slot->EG.volume = 0;
        break;
    case SCSP_RELEASE:
        slot->EG.volume -= slot->EG.RR;
        if (slot->EG.volume <= 0) {
            slot->EG.volume = 0;
            StopSlot(slot, 0);
        }
        break;
    default:
        return 1 << SHIFT;
    }
    return (slot->EG.volume >> EG_SHIFT) << (SHIFT - 10);
}

static u32 Step(slot_t *slot)
{
    int octave = (OCT(slot) ^ 8) - 8 + SHIFT - 10;
    u32 Fn = FNS(slot) + (1 << 10);
    if (octave >= 0)
        Fn <<= octave;
    else
        Fn >>= -octave;
    return Fn;
}

/* ------------------------------------------------------------------ LFO */

#define LFIX(v)  ((u32)((float)(1 << LFO_SHIFT) * (v)))
#define DB(v)    LFIX(powf(10.0f, (v) / 20.0f))
#define CENTS(v) LFIX(powf(2.0f, (v) / 1200.0f))

static const float LFOFreq[32] = {
    0.17f,0.19f,0.23f,0.27f,0.34f,0.39f,0.45f,0.55f,0.68f,0.78f,0.92f,1.10f,1.39f,1.60f,1.87f,2.27f,
    2.87f,3.31f,3.92f,4.79f,6.15f,7.18f,8.60f,10.8f,14.4f,17.2f,21.5f,28.7f,43.1f,57.4f,86.1f,172.3f
};
static const float ASCALE[8] = {0.0f,0.4f,0.8f,1.5f,3.0f,6.0f,12.0f,24.0f};
static const float PSCALE[8] = {0.0f,7.0f,13.5f,27.0f,55.0f,112.0f,230.0f,494.0f};

static void LFO_Init(void)
{
    for (int i = 0; i < 256; ++i) {
        int a, p;
        /* Saw */
        a = 255 - i;
        p = i < 128 ? i : i - 256;
        S.ALFO_SAW[i] = a;
        S.PLFO_SAW[i] = p;

        /* Square */
        if (i < 128) { a = 255; p = 127; }
        else         { a = 0;   p = -128; }
        S.ALFO_SQR[i] = a;
        S.PLFO_SQR[i] = p;

        /* Triangle */
        if (i < 128)
            a = 255 - (i * 2);
        else
            a = (i * 2) - 256;
        if (i < 64)
            p = i * 2;
        else if (i < 128)
            p = 255 - i * 2;
        else if (i < 192)
            p = 256 - i * 2;
        else
            p = i * 2 - 511;
        S.ALFO_TRI[i] = a;
        S.PLFO_TRI[i] = p;

        /* Noise */
        a = rnd() & 0xff;
        p = 128 - a;
        S.ALFO_NOI[i] = a;
        S.PLFO_NOI[i] = p;
    }

    for (int s = 0; s < 8; ++s) {
        float limit = PSCALE[s];
        for (int i = -128; i < 128; ++i)
            S.PSCALES[s][i + 128] = CENTS(((limit * (float)i) / 128.0f));
        limit = -ASCALE[s];
        for (int i = 0; i < 256; ++i)
            S.ASCALES[s][i] = DB(((limit * (float)i) / 256.0f));
    }
}

static s32 PLFO_Step(lfo_t *LFO)
{
    LFO->phase += LFO->phase_step;
    int p = LFO->table[LFO->phase >> LFO_SHIFT];
    p = LFO->scale[p + 128];
    return p << (SHIFT - LFO_SHIFT);
}

static s32 ALFO_Step(lfo_t *LFO)
{
    LFO->phase += LFO->phase_step;
    int p = LFO->table[LFO->phase >> LFO_SHIFT];
    p = LFO->scale[p];
    return p << (SHIFT - LFO_SHIFT);
}

static void LFO_ComputeStep(lfo_t *LFO, u32 lfof, u32 lfows, u32 lfos, int alfo)
{
    float step = (float)LFOFreq[lfof] * 256.0f / 44100.0f;
    LFO->phase_step = (u32)((float)(1 << LFO_SHIFT) * step);
    if (alfo) {
        switch (lfows) {
        case 0: LFO->table = S.ALFO_SAW; break;
        case 1: LFO->table = S.ALFO_SQR; break;
        case 2: LFO->table = S.ALFO_TRI; break;
        case 3: LFO->table = S.ALFO_NOI; break;
        }
        LFO->scale = S.ASCALES[lfos];
    } else {
        switch (lfows) {
        case 0: LFO->table = S.PLFO_SAW; break;
        case 1: LFO->table = S.PLFO_SQR; break;
        case 2: LFO->table = S.PLFO_TRI; break;
        case 3: LFO->table = S.PLFO_NOI; break;
        }
        LFO->scale = S.PSCALES[lfos];
    }
}

static void Compute_LFO(slot_t *slot)
{
    if (PLFOS(slot) != 0)
        LFO_ComputeStep(&slot->PLFO, LFOF(slot), PLFOWS(slot), PLFOS(slot), 0);
    if (ALFOS(slot) != 0)
        LFO_ComputeStep(&slot->ALFO, LFOF(slot), ALFOWS(slot), ALFOS(slot), 1);
}

/* ---------------------------------------------------------------- slots */

static void StartSlot(slot_t *slot)
{
    slot->active = 1;
    slot->cur_addr = 0;
    slot->nxt_addr = 1 << SHIFT;
    slot->step = Step(slot);
    Compute_EG(slot);
    slot->EG.state = SCSP_ATTACK;
    slot->EG.volume = 0x17F << EG_SHIFT;
    slot->Prev = 0;
    slot->Backwards = 0;

    Compute_LFO(slot);
}

static void StopSlot(slot_t *slot, int keyoff)
{
    if (keyoff)
        slot->EG.state = SCSP_RELEASE;
    else
        slot->active = 0;
    slot->udata.data[0] &= ~0x800;
}

/* ----------------------------------------------------------------- init */

void scsp_init(uint8_t *ram, uint32_t ram_size, scsp_irq_fn irq)
{
    memset(&S, 0, sizeof(S));
    S.ram = ram;
    S.ram_mask = ram_size - 1;
    S.irq = irq;
    S.rng = 0x1234567u;

    dsp_init(&S.DSP);

    for (int i = 0; i < 0x400; ++i) {
        float envDB = ((float)(3 * (i - 0x3ff))) / 32.0f;
        float scale = (float)(1 << SHIFT);
        S.EG_TABLE[i] = (s32)(powf(10.0f, envDB / 20.0f) * scale);
    }

    for (int i = 0; i < 0x10000; ++i) {
        int iTL  = (i >> 0x0) & 0xff;
        int iPAN = (i >> 0x8) & 0x1f;
        int iSDL = (i >> 0xD) & 0x07;
        float TLv;
        float SegaDB = 0.0f;
        float fSDL;
        float PAN;
        float LPAN, RPAN;

        if (iTL & 0x01) SegaDB -= 0.4f;
        if (iTL & 0x02) SegaDB -= 0.8f;
        if (iTL & 0x04) SegaDB -= 1.5f;
        if (iTL & 0x08) SegaDB -= 3.0f;
        if (iTL & 0x10) SegaDB -= 6.0f;
        if (iTL & 0x20) SegaDB -= 12.0f;
        if (iTL & 0x40) SegaDB -= 24.0f;
        if (iTL & 0x80) SegaDB -= 48.0f;

        TLv = powf(10.0f, SegaDB / 20.0f);

        SegaDB = 0;
        if (iPAN & 0x1) SegaDB -= 3.0f;
        if (iPAN & 0x2) SegaDB -= 6.0f;
        if (iPAN & 0x4) SegaDB -= 12.0f;
        if (iPAN & 0x8) SegaDB -= 24.0f;

        if ((iPAN & 0xf) == 0xf) PAN = 0.0f;
        else PAN = powf(10.0f, SegaDB / 20.0f);

        if (iPAN < 0x10) { LPAN = PAN; RPAN = 1.0f; }
        else             { RPAN = PAN; LPAN = 1.0f; }

        if (iSDL)
            fSDL = powf(10.0f, (SDLT[iSDL]) / 20.0f);
        else
            fSDL = 0.0f;

        S.LPANTABLE[i] = FIX((4.0f * LPAN * TLv * fSDL));
        S.RPANTABLE[i] = FIX((4.0f * RPAN * TLv * fSDL));
    }

    S.ARTABLE[0] = S.DRTABLE[0] = 0;
    S.ARTABLE[1] = S.DRTABLE[1] = 0;
    for (int i = 2; i < 64; ++i) {
        double step, scale;
        double t = ARTimes[i];
        if (t != 0.0) {
            step = (1023 * 1000.0) / (44100.0 * t);
            scale = (double)(1 << EG_SHIFT);
            S.ARTABLE[i] = (int)(step * scale);
        } else {
            S.ARTABLE[i] = 1024 << EG_SHIFT;
        }

        t = DRTimes[i];
        step = (1023 * 1000.0) / (44100.0 * t);
        scale = (double)(1 << EG_SHIFT);
        S.DRTABLE[i] = (int)(step * scale);
    }

    for (int i = 0; i < 32; ++i) {
        S.Slots[i].slot = i;
        S.Slots[i].active = 0;
        S.Slots[i].EG.state = SCSP_RELEASE;
    }

    LFO_Init();
    m_udata.data[0x20/2] = 0;
    S.TimCnt[0] = 0xffff;
    S.TimCnt[1] = 0xffff;
    S.TimCnt[2] = 0xffff;
    S.timer_left[0] = S.timer_left[1] = S.timer_left[2] = -1;
}

/* ------------------------------------------------------ register update */

static void exec_dma(void);

static void UpdateSlotReg(int s, int r)
{
    slot_t *slot = S.Slots + s;
    switch (r & 0x3f) {
    case 0:
    case 1:
        if (KEYONEX(slot)) {
            for (int sl = 0; sl < 32; ++sl) {
                slot_t *s2 = S.Slots + sl;
                if (KEYONB(s2) && s2->EG.state == SCSP_RELEASE)
                    StartSlot(s2);
                if (!KEYONB(s2))
                    StopSlot(s2, 1);
            }
            slot->udata.data[0] &= ~0x1000;
        }
        break;
    case 0x10:
    case 0x11:
        slot->step = Step(slot);
        break;
    case 0xA:
    case 0xB:
        slot->EG.RR = Get_DR(0, RR(slot));
        slot->EG.DL = 0x1f - DL(slot);
        break;
    case 0x12:
    case 0x13:
        Compute_LFO(slot);
        break;
    }
}

/* A timer reloads from its register and fires after prescale * (255 - n)
 * samples: MAME's clock/prescale/(255-n) Hz, in 512-clock sample periods. */
static void arm_timer(int t, u16 reg)
{
    S.TimPris[t] = 1 << ((reg >> 8) & 0x7);
    S.TimCnt[t] = (reg & 0xff) << 8;
    if ((reg & 0xff) != 255)
        S.timer_left[t] = S.TimPris[t] * (255 - (reg & 0xff));
}

static void UpdateReg(int reg)
{
    switch (reg & 0x3f) {
    case 0x2:
    case 0x3:
        S.DSP.RBL = (8 * 1024) << RBL();
        S.DSP.RBP = RBP();
        break;
    case 0x6:
    case 0x7:
        S.MidiOutStack[S.MidiOutW++] = (u8)(m_udata.data[0x6/2] & 0xff);
        S.MidiOutW &= 31;
        break;
    case 8:
    case 9:
        m_udata.data[0x8/2] &= 0xf800;
        break;
    case 0x12:
    case 0x13:
        S.dma.dmea = (m_udata.data[0x12/2] & 0xfffe) | (S.dma.dmea & 0xf0000);
        break;
    case 0x14:
    case 0x15:
        S.dma.dmea = ((m_udata.data[0x14/2] & 0xf000) << 4) | (S.dma.dmea & 0xfffe);
        S.dma.drga = (m_udata.data[0x14/2] & 0x0ffe);
        break;
    case 0x16:
    case 0x17:
        S.dma.dtlg = (m_udata.data[0x16/2] & 0x0ffe);
        S.dma.ddir = (m_udata.data[0x16/2] & 0x2000) >> 13;
        S.dma.dgate = (m_udata.data[0x16/2] & 0x4000) >> 14;
        if (m_udata.data[0x16/2] & 0x1000)
            exec_dma();
        break;
    case 0x18:
    case 0x19:
        arm_timer(0, m_udata.data[0x18/2]);
        break;
    case 0x1a:
    case 0x1b:
        arm_timer(1, m_udata.data[0x1a/2]);
        break;
    case 0x1c:
    case 0x1d:
        arm_timer(2, m_udata.data[0x1c/2]);
        break;
    case 0x1e:
    case 0x1f:
        CheckPendingIRQ();
        break;
    case 0x22:
    case 0x23:
        m_udata.data[0x20/2] &= ~m_udata.data[0x22/2];
        ResetInterrupts();
        /* From real hardware: SCIRE on an expired timer makes it pending
         * again at once. */
        if (S.TimCnt[0] == 0xffff) m_udata.data[0x20/2] |= 0x40;
        if (S.TimCnt[1] == 0xffff) m_udata.data[0x20/2] |= 0x80;
        if (S.TimCnt[2] == 0xffff) m_udata.data[0x20/2] |= 0x100;
        break;
    case 0x24: case 0x25:
    case 0x26: case 0x27:
    case 0x28: case 0x29:
        S.IrqTimA = DecodeSCI(SCITMA);
        S.IrqTimBC = DecodeSCI(SCITMB);
        S.IrqMidi = DecodeSCI(SCIMID);
        break;
    case 0x2a:
    case 0x2b:
        S.mcieb = m_udata.data[0x2a/2];
        MainCheckPendingIRQ(0);
        break;
    case 0x2c:
    case 0x2d:
        if (m_udata.data[0x2c/2] & 0x20)
            MainCheckPendingIRQ(0x20);
        break;
    case 0x2e:
    case 0x2f:
        S.mcipd &= ~m_udata.data[0x2e/2];
        MainCheckPendingIRQ(0);
        break;
    }
}

static void UpdateRegR(int reg)
{
    switch (reg & 0x3f) {
    case 4:
    case 5: {
        u16 v = m_udata.data[0x4/2];
        v &= 0xff00;
        v |= S.MidiStack[S.MidiR];
        if (S.MidiR != S.MidiW) {
            ++S.MidiR;
            S.MidiR &= 31;
        }
        if (S.MidiR == S.MidiW) {
            irq_cb(S.IrqMidi, 0);
            m_udata.data[0x20/2] &= ~8;
        }
        m_udata.data[0x4/2] = v;
        break;
    }
    case 8:
    case 9: {
        u8 MSLC = (m_udata.data[0x8/2] >> 11) & 0x1f;
        slot_t *slot = S.Slots + MSLC;
        u32 SGC = (slot->EG.state) & 3;
        u32 CA = (slot->cur_addr >> (SHIFT + 12)) & 0xf;
        u32 EG = (0x1f - (slot->EG.volume >> (EG_SHIFT + 5))) & 0x1f;
        m_udata.data[0x8/2] = (u16)((CA << 7) | (SGC << 5) | EG);
        break;
    }
    case 0x2a:
    case 0x2b:
        m_udata.data[0x2a/2] = S.mcieb;
        break;
    case 0x2c:
    case 0x2d:
        m_udata.data[0x2c/2] = S.mcipd;
        break;
    }
}

static void w16(u32 addr, u16 val)
{
    addr &= 0xffff;
    if (addr < 0x400) {
        int slot = addr / 0x20;
        addr &= 0x1f;
        S.Slots[slot].udata.data[addr / 2] = val;
        UpdateSlotReg(slot, addr & 0x1f);
    } else if (addr < 0x600) {
        if (addr < 0x430) {
            m_udata.data[(addr & 0x3f) / 2] = val;
            UpdateReg(addr & 0x3f);
        }
    } else if (addr < 0x700) {
        S.RINGBUF[(addr - 0x600) / 2] = (s16)val;
    } else {
        if (addr < 0x780)
            S.DSP.COEF[(addr - 0x700) / 2] = (s16)val;
        else if (addr < 0x7c0)
            S.DSP.MADRS[(addr - 0x780) / 2] = val;
        else if (addr < 0x800)
            S.DSP.MADRS[(addr - 0x7c0) / 2] = val;
        else if (addr < 0xC00) {
            S.DSP.MPRO[(addr - 0x800) / 2] = val;
            if (addr == 0xBF0)
                dsp_start(&S.DSP);
        }
    }
}

static u16 r16(u32 addr)
{
    u16 v = 0;
    addr &= 0xffff;
    if (addr < 0x400) {
        int slot = addr / 0x20;
        addr &= 0x1f;
        v = S.Slots[slot].udata.data[addr / 2];
    } else if (addr < 0x600) {
        if (addr < 0x430) {
            UpdateRegR(addr & 0x3f);
            v = m_udata.data[(addr & 0x3f) / 2];
        }
    } else if (addr < 0x700) {
        v = (u16)S.RINGBUF[(addr - 0x600) / 2];
    } else {
        if (addr < 0x780)
            v = (u16)S.DSP.COEF[(addr - 0x700) / 2];
        else if (addr < 0x7c0)
            v = S.DSP.MADRS[(addr - 0x780) / 2];
        else if (addr < 0x800)
            v = S.DSP.MADRS[(addr - 0x7c0) / 2];
        else if (addr < 0xC00)
            v = S.DSP.MPRO[(addr - 0x800) / 2];
        else if (addr < 0xE00)
            v = (addr & 2) ? (u16)(S.DSP.TEMP[(addr >> 2) & 0x7f] & 0xffff)
                           : (u16)(S.DSP.TEMP[(addr >> 2) & 0x7f] >> 16);
        else if (addr < 0xE80)
            v = (addr & 2) ? (u16)(S.DSP.MEMS[(addr >> 2) & 0x1f] & 0xffff)
                           : (u16)(S.DSP.MEMS[(addr >> 2) & 0x1f] >> 16);
        else if (addr < 0xEC0)
            v = (addr & 2) ? (u16)(S.DSP.MIXS[(addr >> 2) & 0xf] & 0xffff)
                           : (u16)(S.DSP.MIXS[(addr >> 2) & 0xf] >> 16);
        else if (addr < 0xEE0)
            v = (u16)S.DSP.EFREG[(addr - 0xec0) / 2];
        else if (addr < 0xEE4)
            v = (u16)S.DSP.EXTS[(addr - 0xee0) / 2];
    }
    return v;
}

static void exec_dma(void)
{
    u16 tmp_dma[3] = {0, 0, 0};
    int i;

    /* The DMA cannot overwrite its own parameters. */
    if (!S.dma.ddir)
        for (i = 0; i < 3; i++)
            tmp_dma[i] = m_udata.data[(0x12 + (i * 2)) / 2];

    if (S.dma.ddir) {
        for (i = 0; i < S.dma.dtlg; i += 2) {
            ram_w16(S.dma.dmea, S.dma.dgate ? 0 : r16(S.dma.drga));
            S.dma.dmea += 2;
            if (!S.dma.dgate)
                S.dma.drga += 2;
        }
    } else {
        for (i = 0; i < S.dma.dtlg; i += 2) {
            if (S.dma.dgate) {
                w16(S.dma.drga, 0);
            } else {
                w16(S.dma.drga, ram_r16(S.dma.dmea));
                S.dma.dmea += 2;
            }
            S.dma.drga += 2;
        }
    }

    if (!S.dma.ddir)
        for (i = 0; i < 3; i++)
            m_udata.data[(0x12 + (i * 2)) / 2] = tmp_dma[i];

    m_udata.data[0x16/2] &= ~0x1000;
    /* MAME raises the DMA-end interrupt as a HOLD_LINE pulse; nothing on the
     * Model 2 is known to enable it. */
    if (m_udata.data[0x1e/2] & 0x10)
        irq_cb(DecodeSCI(SCIDMA), 1);
}

/* ------------------------------------------------------------ bus side */

uint16_t scsp_read16(uint32_t offset)
{
    return r16(offset & ~1u);
}

void scsp_write16(uint32_t offset, uint16_t data, uint16_t mask)
{
    u16 tmp = r16(offset & ~1u);
    tmp = (u16)((tmp & ~mask) | (data & mask));
    w16(offset & ~1u, tmp);
}

void scsp_midi_in(uint8_t data)
{
    S.MidiStack[S.MidiW++] = data;
    S.MidiW &= 31;
    CheckPendingIRQ();
}

int scsp_midi_in_pending(void)
{
    return (S.MidiW - S.MidiR) & 31;
}

/* ------------------------------------------------------------- samples */

static s32 UpdateSlot(slot_t *slot)
{
    if (SSCTL(slot) == 3)
        return 0;

    s32 sample = 0;
    int step = slot->step;
    u32 addr1, addr2, addr_select;
    u32 *addr[2] = {&addr1, &addr2};
    u32 *slot_addr[2] = {&slot->cur_addr, &slot->nxt_addr};

    if (PLFOS(slot) != 0) {
        step = step * PLFO_Step(&slot->PLFO);
        step >>= SHIFT;
    }

    if (PCM8B(slot)) {
        addr1 = slot->cur_addr >> SHIFT;
        addr2 = slot->nxt_addr >> SHIFT;
    } else {
        addr1 = (slot->cur_addr >> (SHIFT - 1)) & ~1u;
        addr2 = (slot->nxt_addr >> (SHIFT - 1)) & ~1u;
    }

    if (MDL(slot) != 0 || MDXSL(slot) != 0 || MDYSL(slot) != 0) {
        s32 smp = (S.RINGBUF[(S.BUFPTR + MDXSL(slot)) & 63] +
                   S.RINGBUF[(S.BUFPTR + MDYSL(slot)) & 63]) / 2;
        smp <<= 0xA;
        smp >>= 0x1A - MDL(slot);
        if (!PCM8B(slot)) smp <<= 1;
        addr1 += smp;
        addr2 += smp;
    }

    if (SSCTL(slot) == 0) {
        if (PCM8B(slot)) {
            s8 p1 = (s8)ram_r8(SA(slot) + addr1);
            s8 p2 = (s8)ram_r8(SA(slot) + addr2);
            s32 fpart = slot->cur_addr & ((1 << SHIFT) - 1);
            s32 s = (int)(p1 * 256) * ((1 << SHIFT) - fpart) + (int)(p2 * 256) * fpart;
            sample = (s >> SHIFT);
        } else {
            s16 p1 = (s16)ram_r16(SA(slot) + addr1);
            s16 p2 = (s16)ram_r16(SA(slot) + addr2);
            s32 fpart = slot->cur_addr & ((1 << SHIFT) - 1);
            s32 s = (int)p1 * ((1 << SHIFT) - fpart) + (int)p2 * fpart;
            sample = (s >> SHIFT);
        }
    } else if (SSCTL(slot) == 1) {
        sample = (s16)(rnd() & 0xffff);
    } else {
        sample = 0;
    }

    if (SBCTL(slot) & 0x1)
        sample ^= 0x7FFF;
    if (SBCTL(slot) & 0x2)
        sample = (s16)(sample ^ 0x8000);

    if (slot->Backwards)
        slot->cur_addr -= step;
    else
        slot->cur_addr += step;
    slot->nxt_addr = slot->cur_addr + (1 << SHIFT);

    addr1 = slot->cur_addr >> SHIFT;
    addr2 = slot->nxt_addr >> SHIFT;

    if (addr1 >= LSA(slot) && !slot->Backwards) {
        if (LPSLNK(slot) && slot->EG.state == SCSP_ATTACK)
            slot->EG.state = SCSP_DECAY1;
    }

    for (addr_select = 0; addr_select < 2; addr_select++) {
        s32 rem_addr;
        switch (LPCTL(slot)) {
        case 0: /* no loop */
            if (*addr[addr_select] >= LSA(slot) && *addr[addr_select] >= LEA(slot))
                StopSlot(slot, 0);
            break;
        case 1: /* normal loop */
            if (*addr[addr_select] >= LEA(slot)) {
                rem_addr = *slot_addr[addr_select] - (LEA(slot) << SHIFT);
                *slot_addr[addr_select] = (LSA(slot) << SHIFT) + rem_addr;
            }
            break;
        case 2: /* reverse loop */
            if ((*addr[addr_select] >= LSA(slot)) && !slot->Backwards) {
                rem_addr = *slot_addr[addr_select] - (LSA(slot) << SHIFT);
                *slot_addr[addr_select] = (LEA(slot) << SHIFT) - rem_addr;
                slot->Backwards = 1;
            } else if ((*addr[addr_select] < LSA(slot) || (*slot_addr[addr_select] & 0x80000000)) && slot->Backwards) {
                rem_addr = (LSA(slot) << SHIFT) - *slot_addr[addr_select];
                *slot_addr[addr_select] = (LEA(slot) << SHIFT) - rem_addr;
            }
            break;
        case 3: /* ping-pong */
            if (*addr[addr_select] >= LEA(slot)) {
                rem_addr = *slot_addr[addr_select] - (LEA(slot) << SHIFT);
                *slot_addr[addr_select] = (LEA(slot) << SHIFT) - rem_addr;
                slot->Backwards = 1;
            } else if ((*addr[addr_select] < LSA(slot) || (*slot_addr[addr_select] & 0x80000000)) && slot->Backwards) {
                rem_addr = (LSA(slot) << SHIFT) - *slot_addr[addr_select];
                *slot_addr[addr_select] = (LSA(slot) << SHIFT) + rem_addr;
                slot->Backwards = 0;
            }
            break;
        }
    }

    if (!SDIR(slot)) {
        if (ALFOS(slot) != 0) {
            sample = sample * ALFO_Step(&slot->ALFO);
            sample >>= SHIFT;
        }

        if (slot->EG.state == SCSP_ATTACK)
            sample = (sample * EG_Update(slot)) >> SHIFT;
        else
            sample = (sample * S.EG_TABLE[EG_Update(slot) >> (SHIFT - 10)]) >> SHIFT;
    }

    if (!STWINH(slot)) {
        u16 Enc = (u16)((SDIR(slot) ? 0 : TL(slot)) | (0x7 << 0xd));
        *S.RBUFDST = (s16)((sample * S.LPANTABLE[Enc]) >> (SHIFT + 1));
    }

    return sample;
}

static int16_t clamp16(s32 v)
{
    return (int16_t)(v < -32768 ? -32768 : v > 32767 ? 32767 : v);
}

void scsp_sample(int16_t *left, int16_t *right)
{
    /* Timers first: one that runs out during this sample interrupts the
     * 68000 before the next slice of it runs. */
    for (int t = 0; t < 3; t++) {
        if (S.timer_left[t] > 0 && --S.timer_left[t] == 0) {
            S.timer_left[t] = -1;
            if (t == 0) timerA_cb();
            else if (t == 1) timerB_cb();
            else timerC_cb();
        }
    }

    s32 smpl = 0, smpr = 0;

    for (int sl = 0; sl < 32; ++sl) {
        S.RBUFDST = S.RINGBUF + S.BUFPTR;
        if (S.Slots[sl].active) {
            slot_t *slot = S.Slots + sl;
            u16 Enc;

            s32 sample = UpdateSlot(slot);

            Enc = (u16)((TL(slot)) | ((IMXL(slot)) << 0xd));
            dsp_set_sample(&S.DSP, (sample * S.LPANTABLE[Enc]) >> (SHIFT - 2), ISEL(slot));
            Enc = (u16)((TL(slot)) | ((DIPAN(slot)) << 0x8) | ((DISDL(slot)) << 0xd));
            smpl += (sample * S.LPANTABLE[Enc]) >> SHIFT;
            smpr += (sample * S.RPANTABLE[Enc]) >> SHIFT;
        }
        ++S.BUFPTR;
        S.BUFPTR &= 63;
    }

    dsp_step(&S.DSP);

    for (int i = 0; i < 16; ++i) {
        slot_t *slot = S.Slots + i;
        if (EFSDL(slot)) {
            u16 Enc = (u16)(((EFPAN(slot)) << 0x8) | ((EFSDL(slot)) << 0xd));
            smpl += (S.DSP.EFREG[i] * S.LPANTABLE[Enc]) >> SHIFT;
            smpr += (S.DSP.EFREG[i] * S.RPANTABLE[Enc]) >> SHIFT;
        }
    }

    /* EXTS0/1 is the external digital input; nothing drives it on a
     * Model 2, so it contributes silence. */

    /* MAME's output gain: master volume, 0-15. */
    s32 mvol = MVOL();
    *left = clamp16(((smpl >> 2) * mvol) / 15);
    *right = clamp16(((smpr >> 2) * mvol) / 15);
}
