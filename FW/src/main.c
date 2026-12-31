/*
 * AFT haptic driver firmware for STC8G1K08A (SDCC)
 *
 * Generates  y = A1*sin(th) + A2*sin(2*th + phi)  (160Hz + 320Hz by default)
 * with a 16.2 kHz DDS (Timer0, exactly 2 PWM periods) and outputs it as PCA PWM on P5.5 (CCP2_3).
 * System clock: internal IRC 33.1776 MHz (set at ISP).
 * PWM: 10-bit (carrier 32.4 kHz, default) or 8-bit (129.6 kHz, PWM_BITS=8).
 *
 * Target MCU (select with -DMCU_STC8G2K for the test build):
 *   STC8G1K08A (default) : PWM = PCA CCP2_3 on P5.5, AMP_CTRL = P3.1
 *   STC8G2K32S4/64S4     : PWM = 15-bit enhanced PWM31 on P3.1 (10-bit period),
 *                          AMP_CTRL = P3.4 (P5.5 does not exist on this family)
 * The PWM is low-pass filtered and fed to an HT8693 amplifier driving an
 * ALPS AFT14A903A HAPTIC Reactor.
 *
 * Pins (STC8G1K08A SOP8/DFN8)
 *   P3.2  SCL  (I2C slave)
 *   P3.3  SDA  (I2C slave)
 *   P3.1  HT8693 CTRL  (1 = on, ACF off / 0 = shutdown) / ISP TxD
 *   P3.0  ISP RxD
 *   P5.5  PWM out (PCA CCP2_3)
 *   P5.4  unused (RST)
 *
 * I2C register map (7-bit address default 0x5D, auto-increment)
 *   0x00 CMD      W   command (see CMD_xxx), executed at I2C STOP
 *   0x01 AMP1     RW  160Hz amplitude 0-255
 *   0x02 AMP2     RW  320Hz amplitude 0-255  (AMP1+AMP2 > 255 is scaled down)
 *   0x03 PHASE    RW  320Hz phase offset, 0-255 = 0-360 deg
 *   0x04 F1_L     RW  base frequency [0.1 Hz], low byte  (default 1600 = 160.0Hz)
 *   0x05 F1_H     RW  base frequency, high byte          (range 50.0-600.0 Hz)
 *   0x06 RAMP     RW  attack/release time [ms] (0 = instant)
 *   0x07 DUR      RW  burst length [ms] for CMD_PLAY_BURST (1-255)
 *   0x08 STATUS   R   b0 PLAYING, b1 AMP_ON, b2 AMP_READY, b3 PLAY_PENDING
 *   0x09 I2CADDR  RW  new 7-bit address (takes effect with CMD_SAVE)
 *   0x0E FW_VER   R
 *   0x0F DEV_ID   R   0xA7
 *   Registers written in one transaction are applied together at STOP,
 *   parameters first, then CMD.
 */
#include <stdint.h>
#include "stc8g.h"

#ifndef FOSC
#define FOSC 33177600UL            /* must match the IRC frequency set at ISP */
#endif
#ifndef I2C_PULLUP
#define I2C_PULLUP 1               /* 1: enable internal ~4.1k pull-ups on SCL/SDA */
#endif
#ifndef I2C_ADDR_DEFAULT
#define I2C_ADDR_DEFAULT 0x5D
#endif

#define FW_VERSION      0x02
#define DEVICE_ID       0xA7

/* ---- sampling ---- */
#define FS_TARGET       16000UL
/* Timer0 period = exactly 2 (10-bit) PWM periods, so the DDS interrupt is
   phase-locked to the PWM counter and the PWM registers are always written just
   after the counter wraps (never near a reload). */
#define T0_DIV          2048UL
#define T0_RELOAD       (65536UL - T0_DIV)
#define FS_X10          ((FOSC * 10UL + T0_DIV / 2) / T0_DIV)   /* real Fs in 0.1 Hz */
#define SAMPLES_PER_MS  ((uint8_t)((FS_TARGET + 500) / 1000))

#define AMP_STARTUP_MS  300        /* HT8693 needs ~280 ms after leaving shutdown */

/* PWM resolution (carrier = FOSC/2^bits).
   10-bit: 32.4 kHz @33.1776MHz (default)   8-bit: 129.6 kHz */
#ifndef PWM_BITS
#define PWM_BITS 10
#endif
#if defined(MCU_STC8G2K) && PWM_BITS != 10
#error "STC8G2K build supports PWM_BITS=10 only"
#endif
#if defined(MCU_STC8G2K)
/* Enhanced PWM: output high from count 0, low at count T1 (= value).
   T1 is written ~50 clocks after the wrap, so keep it >= ~100:
   +/-443 around 560 -> 117..1003 (1.2 dB less swing than the PCA build). */
#define PWM_MID     560
#define PWM_SHIFT   6
#define PWM_SCALE(s) ((s) - ((s) >> 3))
#elif PWM_BITS == 10
#define PWM_MID     512
#define PWM_SHIFT   6              /* +/-32385 -> +/-506 */
#elif PWM_BITS == 8
#define PWM_MID     128
#define PWM_SHIFT   8              /* +/-32385 -> +/-126 */
#else
#error "PWM_BITS must be 8 or 10"
#endif
#ifndef PWM_SCALE
#define PWM_SCALE(s) (s)
#endif

/* ---- registers ---- */
#define R_CMD     0x00
#define R_AMP1    0x01
#define R_AMP2    0x02
#define R_PHASE   0x03
#define R_F1L     0x04
#define R_F1H     0x05
#define R_RAMP    0x06
#define R_DUR     0x07
#define R_STATUS  0x08
#define R_I2CADDR 0x09
#define R_FWVER   0x0E
#define R_DEVID   0x0F
#define NREG      16

#define ST_PLAYING   0x01
#define ST_AMP_ON    0x02
#define ST_AMP_READY 0x04
#define ST_PENDING   0x08

/* ---- commands (write to 0x00) ---- */
#define CMD_STOP          0x00
#define CMD_PLAY          0x01   /* continuous until STOP */
#define CMD_PLAY_BURST    0x02   /* plays DUR ms then releases */
#define CMD_PRESET_FIRST  0x10   /* 0x10-0x1F: presets (bursts) */
#define CMD_PRESET_LAST   0x1F
#define CMD_AMP_SHUTDOWN  0x5A   /* ramp down, stop, AMP_CTRL = 0 */
#define CMD_AMP_ON        0xA5   /* AMP_CTRL = 1, ready after ~300 ms */
#define CMD_SAVE          0xE0   /* save I2CADDR/F1/RAMP to EEPROM, apply address */
#define CMD_DEFAULTS      0xE1   /* reload factory defaults into registers */

#ifdef MCU_STC8G2K
#define AMP_CTRL  P34
#else
#define AMP_CTRL  P31
#endif

/* quarter sine table, 65 points: round(127*sin(2*pi*k/256)), k = 0..64 */
static __code const uint8_t qsin[65] = {
    0,3,6,9,12,16,19,22,25,28,31,34,37,40,43,46,49,51,54,57,60,63,65,68,71,73,
    76,78,81,83,85,88,90,92,94,96,98,100,102,104,106,107,109,111,112,113,115,
    116,117,118,120,121,122,122,123,124,125,125,126,126,126,127,127,127,127
};

/* presets: amp1, amp2, phase, ramp[ms], dur[ms] */
typedef struct { uint8_t a1, a2, ph, ramp, dur; } preset_t;
static __code const preset_t presets[] = {
    {   0, 255,   0,  0,   8 },   /* 0x10 sharp click (320Hz) */
    {   0, 120,   0,  0,   5 },   /* 0x11 light tick */
    { 255,   0,   0,  2,  30 },   /* 0x12 soft bump (160Hz) */
    { 170,  85,   0,  1,  40 },   /* 0x13 heavy knock (mixed) */
    { 128, 127,  64, 10, 200 },   /* 0x14 rough buzz (mixed, 90 deg) */
};
#define NPRESET (sizeof(presets) / sizeof(presets[0]))

/* ---- I2C slave state ---- */
static volatile __idata uint8_t regs[NREG];
static volatile uint8_t reg_ptr;
static volatile __bit f_dev_addr, f_reg_addr, f_wrote, f_commit, f_cmdw;

/* ---- DDS state (shared with Timer0 ISR) ---- */
static volatile uint16_t acc;      /* phase accumulator, 256 steps = one table turn */
static volatile uint16_t tw;       /* tuning word */
static volatile uint8_t  ph;       /* 320Hz phase offset */
static volatile uint8_t  a1e, a2e; /* effective amplitudes (incl. envelope) */
static volatile __bit    f_tick;   /* 1 ms tick */
static uint8_t tdiv;               /* ISR only */

/* ---- control state (main only) ---- */
static uint8_t  a1n, a2n;          /* normalised amplitudes */
static uint16_t env, env_step;     /* envelope 0..0xFF00 */
static uint16_t burst_ms;          /* 0 = continuous */
static uint16_t amp_timer;
static __bit playing, play_pending, amp_on, amp_ready, shutdown_pending;
static uint8_t  i2c_addr;

/* PWM write.
   STC8G2K: enhanced PWM31 T1 (not buffered; written right after the wrap).
   PCA: reloaded into the compare register at the next PWM period.
        10-bit: XCCAP2H (PCA_PWM2[5:4]) = v[9:8], CCAP2H = v[7:0].
        PCA_PWM2[3:2] (XCCAP2L) is bit 9:8 of the compare value in use right
        now. It must be written back unchanged: clearing it corrupts the duty of
        the current period and gives a loud ~400 Hz tone even at amplitude 0.
        XCCAP2L equals the reload value written by the previous interrupt
        (already reloaded, as there are 2 PWM periods per interrupt). */
#if defined(MCU_STC8G2K)
#define PWM_WRITE(v) do { uint16_t _v = (v); \
    PWM31T1H = (uint8_t)(_v >> 8); \
    PWM31T1L = (uint8_t)_v; } while (0)
#elif PWM_BITS == 10
static uint8_t pwm_hi = (uint8_t)(PWM_MID >> 8);   /* v[9:8] now in XCCAP2L */
#define PWM_WRITE(v) do { uint8_t _h = (uint8_t)((v) >> 8) & 0x03; \
    PCA_PWM2 = 0xC0 | (uint8_t)(_h << 4) | (uint8_t)(pwm_hi << 2); \
    CCAP2H = (uint8_t)(v); \
    pwm_hi = _h; } while (0)
#else
#define PWM_WRITE(v) do { CCAP2H = (uint8_t)(v); } while (0)
#endif

/* ======================= Timer0: DDS @ 16 kHz ======================= */
static uint16_t pwm_next = PWM_MID;   /* value computed in the previous ISR */

void t0_isr(void) __interrupt(INT_TIMER0)
{
    uint8_t i, q, m, a;
    uint16_t p;
    int16_t s;

    /* write first, so the update timing is fixed relative to the PWM period */
    PWM_WRITE(pwm_next);

    acc += tw;

    /* 160 Hz component */
    i = (uint8_t)(acc >> 8);
    q = i & 0x3F;
    m = (i & 0x40) ? qsin[64 - q] : qsin[q];
    a = a1e;
    p = (uint8_t)a * (uint8_t)m;          /* 8x8 -> MUL AB */
    s = (i & 0x80) ? -(int16_t)p : (int16_t)p;

    /* 320 Hz component: index 2*th + phi */
    i = (uint8_t)(acc >> 7) + ph;
    q = i & 0x3F;
    m = (i & 0x40) ? qsin[64 - q] : qsin[q];
    a = a2e;
    p = (uint8_t)a * (uint8_t)m;
    if (i & 0x80) s -= (int16_t)p; else s += (int16_t)p;

    /* |s| <= 255*127 */
    s >>= PWM_SHIFT;
    s = PWM_SCALE(s);
    pwm_next = (uint16_t)(PWM_MID + s);

    if (--tdiv == 0) { tdiv = SAMPLES_PER_MS; f_tick = 1; }
}

/* ======================= I2C slave ======================= */
void i2c_isr(void) __interrupt(INT_I2C)
{
    uint8_t st = I2CSLST;
    uint8_t d, r;

    if (st & 0x40) {                      /* START (also repeated START) */
        I2CSLST &= ~0x40;
        f_dev_addr = 1;
        f_reg_addr = 1;
    } else if (st & 0x20) {               /* byte received */
        I2CSLST &= ~0x20;
        d = I2CRXD;
        if (f_dev_addr) {
            f_dev_addr = 0;               /* device address byte */
        } else if (f_reg_addr) {
            f_reg_addr = 0;               /* register pointer */
            reg_ptr = d;
            I2CTXD = (d < NREG) ? regs[d] : 0xFF;
        } else {                          /* data byte */
            r = reg_ptr;
            if (r <= R_DUR || r == R_I2CADDR) {
                regs[r] = d;
                f_wrote = 1;
                if (r == R_CMD) f_cmdw = 1;
            }
            reg_ptr = r + 1;
        }
    } else if (st & 0x10) {               /* byte transmitted */
        I2CSLST &= ~0x10;
        if (st & 0x02) {                  /* master NAK: end of read */
            I2CTXD = 0xFF;
        } else {
            r = ++reg_ptr;
            I2CTXD = (r < NREG) ? regs[r] : 0xFF;
        }
    } else if (st & 0x08) {               /* STOP */
        I2CSLST &= ~0x08;
        f_dev_addr = 1;
        f_reg_addr = 1;
        if (f_wrote) { f_wrote = 0; f_commit = 1; }
    }
}

/* ======================= EEPROM (IAP) ======================= */
#define EE_MAGIC   0xA7
#define EE_BASE    0x0000          /* first EEPROM sector */
#define IAP_TPS_V  ((uint8_t)((FOSC + 500000UL) / 1000000UL))

static void iap_idle(void)
{
    IAP_CONTR = 0; IAP_CMD = 0; IAP_TRIG = 0;
    IAP_ADDRH = 0x80; IAP_ADDRL = 0;
}

static void iap_cmd(uint8_t cmd, uint16_t addr)
{
    IAP_CONTR = 0x80;              /* IAPEN */
    IAP_TPS = IAP_TPS_V;
    IAP_CMD = cmd;
    IAP_ADDRL = (uint8_t)addr;
    IAP_ADDRH = (uint8_t)(addr >> 8);
    IAP_TRIG = 0x5A;
    IAP_TRIG = 0xA5;
    NOP(); NOP();
}

static uint8_t ee_read(uint16_t addr)
{
    uint8_t d;
    iap_cmd(1, addr);
    d = IAP_DATA;
    iap_idle();
    return d;
}

static void ee_write(uint16_t addr, uint8_t d)
{
    IAP_DATA = d;
    iap_cmd(2, addr);
    iap_idle();
}

static void ee_erase(uint16_t addr)
{
    iap_cmd(3, addr);
    iap_idle();
}

/* layout: magic, addr, f1l, f1h, ramp, sum */
static void ee_save(void)
{
    uint8_t b[5], s = 0, k;
    b[0] = EE_MAGIC; b[1] = i2c_addr; b[2] = regs[R_F1L]; b[3] = regs[R_F1H]; b[4] = regs[R_RAMP];
    for (k = 0; k < 5; k++) s += b[k];
    EA = 0;
    ee_erase(EE_BASE);
    for (k = 0; k < 5; k++) ee_write(EE_BASE + k, b[k]);
    ee_write(EE_BASE + 5, s);
    EA = 1;
}

static void load_defaults(void)
{
    uint8_t k;
    for (k = 0; k < NREG; k++) regs[k] = 0;
    regs[R_AMP1] = 200;
    regs[R_AMP2] = 0;
    regs[R_F1L] = (uint8_t)1600;
    regs[R_F1H] = (uint8_t)(1600 >> 8);
    regs[R_RAMP] = 2;
    regs[R_DUR] = 20;
    regs[R_FWVER] = FW_VERSION;
    regs[R_DEVID] = DEVICE_ID;
}

static void ee_load(void)
{
    uint8_t b[6], s = 0, k;
    for (k = 0; k < 6; k++) b[k] = ee_read(EE_BASE + k);
    for (k = 0; k < 5; k++) s += b[k];
    i2c_addr = I2C_ADDR_DEFAULT;
    if (b[0] == EE_MAGIC && s == b[5] && b[1] >= 0x08 && b[1] <= 0x77) {
        i2c_addr = b[1];
        regs[R_F1L] = b[2];
        regs[R_F1H] = b[3];
        regs[R_RAMP] = b[4];
    }
    regs[R_I2CADDR] = i2c_addr;
}

/* ======================= control ======================= */
static void apply_params(void)
{
    uint8_t a1, a2;
    uint16_t sum, f01, t;

    EA = 0;                         /* snapshot registers */
    a1 = regs[R_AMP1];
    a2 = regs[R_AMP2];
    ph = regs[R_PHASE];
    f01 = regs[R_F1L] | ((uint16_t)regs[R_F1H] << 8);
    t = regs[R_RAMP];
    EA = 1;

    sum = (uint16_t)a1 + a2;
    if (sum > 255) {                /* keep |y| within PWM range */
        a1n = (uint8_t)(((uint16_t)a1 * 255u) / sum);
        a2n = 255 - a1n;
    } else {
        a1n = a1; a2n = a2;
    }

    if (f01 < 500)  f01 = 500;      /* 50.0 Hz */
    if (f01 > 6000) f01 = 6000;     /* 600.0 Hz */
    t = (uint16_t)(((uint32_t)f01 * 65536UL + FS_X10 / 2) / FS_X10);
    ET0 = 0; tw = t; ET0 = 1;

    t = regs[R_RAMP];
    env_step = t ? (uint16_t)(0xFF00u / t) : 0xFF00u;
}

static void amp_enable(void)
{
    if (!amp_on) {
        AMP_CTRL = 1;
        amp_on = 1;
        amp_ready = 0;
        amp_timer = AMP_STARTUP_MS;
    }
    shutdown_pending = 0;
}

static void start_play(uint16_t dur_ms)
{
    burst_ms = dur_ms;
    shutdown_pending = 0;
    if (amp_on && amp_ready) {
        if (!playing && env == 0) { ET0 = 0; acc = 0; ET0 = 1; }
        playing = 1;
        play_pending = 0;
    } else {
        amp_enable();
        play_pending = 1;           /* starts when amp is ready */
    }
}

static void do_cmd(uint8_t c)
{
    uint8_t d;
    if (c == CMD_STOP) {
        playing = 0; play_pending = 0;
    } else if (c == CMD_PLAY) {
        start_play(0);
    } else if (c == CMD_PLAY_BURST) {
        d = regs[R_DUR];
        start_play(d ? d : 1);
    } else if (c >= CMD_PRESET_FIRST && c <= CMD_PRESET_LAST) {
        d = c - CMD_PRESET_FIRST;
        if (d < NPRESET) {
            EA = 0;
            regs[R_AMP1] = presets[d].a1;
            regs[R_AMP2] = presets[d].a2;
            regs[R_PHASE] = presets[d].ph;
            regs[R_RAMP] = presets[d].ramp;
            regs[R_DUR] = presets[d].dur;
            EA = 1;
            apply_params();
            start_play(presets[d].dur);
        }
    } else if (c == CMD_AMP_ON) {
        amp_enable();
    } else if (c == CMD_AMP_SHUTDOWN) {
        playing = 0; play_pending = 0;
        shutdown_pending = 1;       /* AMP_CTRL goes low after release */
    } else if (c == CMD_SAVE) {
        if (!playing && env == 0) {
            d = regs[R_I2CADDR];
            if (d >= 0x08 && d <= 0x77) i2c_addr = d;
            regs[R_I2CADDR] = i2c_addr;
            ee_save();
            I2CSLADR = i2c_addr << 1;
        }
    } else if (c == CMD_DEFAULTS) {
        EA = 0;
        load_defaults();
        regs[R_I2CADDR] = i2c_addr;
        EA = 1;
        apply_params();
    }
}

static void tick_1ms(void)
{
    uint8_t e, st;

    /* amplifier start-up */
    if (amp_on && !amp_ready) {
        if (--amp_timer == 0) {
            amp_ready = 1;
            if (play_pending) start_play(burst_ms);
        }
    }

    /* burst length */
    if (playing && burst_ms) {
        if (--burst_ms == 0) playing = 0;
    }

    /* envelope */
    if (playing) {
        env = (env < 0xFF00u - env_step) ? env + env_step : 0xFF00u;
    } else {
        env = (env > env_step) ? env - env_step : 0;
    }
    e = (uint8_t)(env >> 8);
    a1e = (uint8_t)(((uint16_t)((uint8_t)a1n * (uint8_t)e)) >> 8);
    a2e = (uint8_t)(((uint16_t)((uint8_t)a2n * (uint8_t)e)) >> 8);

    /* shutdown after release */
    if (shutdown_pending && env == 0) {
        AMP_CTRL = 0;
        amp_on = 0; amp_ready = 0;
        shutdown_pending = 0;
    }

    st = 0;
    if (playing || env) st |= ST_PLAYING;
    if (amp_on)         st |= ST_AMP_ON;
    if (amp_ready)      st |= ST_AMP_READY;
    if (play_pending)   st |= ST_PENDING;
    regs[R_STATUS] = st;
}

/* ======================= init ======================= */
static void port_init(void)
{
    AMP_CTRL = 0;                           /* amp in shutdown */
    /* P3.0 quasi-bidir, P3.1 push-pull (STC8G1K08A: AMP_CTRL, STC8G2K: PWM31),
       P3.2/P3.3 open-drain */
    P3M1 = (P3M1 & 0xF0) | 0x0C;
    P3M0 = (P3M0 & 0xF0) | 0x0E;
#ifdef MCU_STC8G2K
    P3M1 &= ~0x10; P3M0 |= 0x10;            /* P3.4 push-pull (AMP_CTRL) */
#else
    P5M1 &= ~0x20; P5M0 |= 0x20;            /* P5.5 push-pull (PWM, CCP2_3) */
#endif
}

#ifdef MCU_STC8G2K
static void pwm_init(void)                  /* enhanced PWM group 3, channel 1 (P3.1) */
{
    uint16_t per = (1u << PWM_BITS) - 1;    /* period 1023 -> FOSC/1024 */
    PWMSET |= 0x08;                         /* ENPWM3 */
    PWM3CKS = 0x00;                         /* SYSclk, no prescaler */
    PWM3CH = (uint8_t)(per >> 8);
    PWM3CL = (uint8_t)per;
    PWM31T2H = 0; PWM31T2L = 0;             /* high at count 0 */
    PWM31T1H = (uint8_t)(PWM_MID >> 8);     /* low at count T1 */
    PWM31T1L = (uint8_t)PWM_MID;
    PWM31HLD = 0;
    PWM31CR = 0xC0;                         /* ENO | INI(high) */
    /* counter is started together with Timer0 in timer0_init() */
}
#else
static void pwm_init(void)
{
    CCON = 0;
    CMOD = 0x08;                            /* PCA clock = SYSclk, no CF int */
    CL = 0; CH = 0;
    /* CCP_S = 10: CCP2 -> P5.5 (CCP0/CCP1 map to P3.2/P3.3 but stay disabled,
       so the I2C pins are not affected; ECI -> P3.1 is an unused input) */
    P_SW1 = (P_SW1 & 0xCF) | 0x20;
    CCAPM0 = 0x00;
    CCAPM1 = 0x00;
    CCAPM2 = 0x42;                          /* ECOM | PWM */
#if PWM_BITS == 10
    PCA_PWM2 = 0xC0 | (((PWM_MID >> 8) & 3) << 4) | (((PWM_MID >> 8) & 3) << 2); /* EBS=11: 10-bit */
#else
    PCA_PWM2 = 0x00;                        /* EBS=00: 8-bit */
#endif
    CCAP2L = (uint8_t)PWM_MID;
    CCAP2H = (uint8_t)PWM_MID;
    /* the counter is started together with Timer0 in timer0_init() */
}
#endif

static void timer0_init(void)
{
    AUXR |= 0x80;                           /* T0 1T mode */
    TMOD &= 0xF0;                           /* mode 0: 16-bit auto reload */
    TL0 = (uint8_t)T0_RELOAD;
    TH0 = (uint8_t)(T0_RELOAD >> 8);
    tdiv = SAMPLES_PER_MS;
    ET0 = 1;
#ifdef MCU_STC8G2K
    PT0 = 1; IPH |= 0x02;                   /* highest: PWM31T1 is not buffered */
    PWMCFG23 |= 0x10;                       /* PWM3CEN: start PWM counter ... */
    TR0 = 1;                                /* ... and Timer0 back to back (phase lock) */
#else
    /* I2C above Timer0: after TXIF (falling edge of the 9th clock) the next byte
       must be in I2CTXD before SCL rises, i.e. within ~5 us at 100 kHz, but
       t0_isr alone takes ~7 us. The PWM registers are buffered, so t0_isr can wait. */
    PT0 = 1; IPH &= (uint8_t)~0x02;         /* Timer0: level 1 */
    IP2 |= 0x40; IP2H |= 0x40;              /* I2C (PI2C/PI2CH): level 3 */
    CR = 1;                                 /* start PCA counter ... */
    TR0 = 1;                                /* ... and Timer0 back to back (phase lock) */
#endif
}

static void i2c_init(void)
{
#ifdef MCU_STC8G2K
    P_SW2 = (P_SW2 & 0xCF) | 0xB0;          /* EAXFR, I2C_S=11: SCL_4/SDA_4 = P3.2/P3.3 */
#else
    P_SW2 = (P_SW2 & 0xCF) | 0x80;          /* EAXFR, I2C_S=00: P3.2/P3.3 */
#endif
#if I2C_PULLUP
    P3PU |= 0x0C;                           /* internal pull-ups on P3.2/P3.3 */
#endif
    I2CCFG = 0x80;                          /* enable, slave mode */
    I2CSLADR = i2c_addr << 1;               /* MA = 0: address compare */
    I2CSLST = 0x00;
    I2CSLCR = 0x78;                         /* START/RX/TX/STOP interrupts */
    f_dev_addr = 1;
    f_reg_addr = 1;
}

void main(void)
{
    P_SW2 |= 0x80;                          /* keep EAXFR on (XSFR access) */
    port_init();
    load_defaults();
    ee_load();
    pwm_init();
    apply_params();
    timer0_init();
    i2c_init();
    EA = 1;

    for (;;) {
        if (f_commit) {
            f_commit = 0;
            apply_params();
            if (f_cmdw) {
                f_cmdw = 0;
                do_cmd(regs[R_CMD]);
            }
        }
        if (f_tick) {
            f_tick = 0;
            tick_1ms();
        }
    }
}
