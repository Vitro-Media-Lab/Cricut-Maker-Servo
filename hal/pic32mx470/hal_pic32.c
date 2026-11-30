/*
 * The core's hardware layer on the Cricut Maker 1's PIC32MX470F512L.
 *
 * Ported from CutcutGo's hal/motor.c, button.c, led.c, timer.c and reset.c
 * (MIT licence, Copyright (c) Damien Cauquil), reworked for a position servo:
 * the motors take a signed duty every control tick instead of being run for
 * eight encoder counts at a time, all five encoders are decoded from one
 * reading of PORTG, and the control loop runs from Timer1.
 *
 * Written against the data sheet and CutcutGo's working code; builds with
 * XC32 v4.45 against the PIC32MX470F512L device pack. Running on the
 * author's machine since 0.1.0: see docs/REFERENCE.md, bring-up results.
 *
 * Interrupt priorities:
 *   7  change notification (encoders): never late, or edges are lost
 *   5  Timer1, the control loop (vc_tick)
 *   4  USB (Harmony's driver, as CutcutGo set it)
 */
#include <xc.h>
#include <sys/attribs.h>
#include <stdint.h>
#include <stdbool.h>
#include "board.h"
#include "hal_pic32.h"
#include "../../core/hal.h"
#include "../../core/vc.h"
#include "../../core/encoder.h"
#include "../../core/config.h"

/* ------------------------------------------------------------------ */
/* Motors                                                              */
/* ------------------------------------------------------------------ */

typedef struct {
    volatile uint32_t *rp1, *rp2;           /* PPS output registers of IN1 and IN2 */
    volatile uint32_t *lat1_set, *lat1_clr; /* IN1 latch */
    volatile uint32_t *lat2_set, *lat2_clr; /* IN2 latch */
    uint32_t bit1, bit2;
    volatile uint32_t *ocrs;
    uint32_t pps;                           /* this motor's OC on its pins */
    int8_t mode;                            /* MODE_* now applied */
} motor_hw_t;

enum { MODE_COAST, MODE_BRAKE, MODE_FWD, MODE_REV };

static motor_hw_t s_m[5] = {
    /* X:  IN1 RD0, IN2 RD1, OC2 */
    { &RPD0R, &RPD1R, &LATDSET, &LATDCLR, &LATDSET, &LATDCLR, 1u << 0, 1u << 1, &OC2RS, 0xB, -1 },
    /* Y:  IN1 RD2, IN2 RF1, OC3 */
    { &RPD2R, &RPF1R, &LATDSET, &LATDCLR, &LATFSET, &LATFCLR, 1u << 2, 1u << 1, &OC3RS, 0xB, -1 },
    /* ZA: IN1 RF12, IN2 RF8, OC5 */
    { &RPF12R, &RPF8R, &LATFSET, &LATFCLR, &LATFSET, &LATFCLR, 1u << 12, 1u << 8, &OC5RS, 0xB, -1 },
    /* ZB: IN1 RB6, IN2 RD5, OC1 (CutcutGo: OC2, shared with X) */
    { &RPB6R, &RPD5R, &LATBSET, &LATBCLR, &LATDSET, &LATDCLR, 1u << 6, 1u << 5, &OC1RS, 0xC, -1 },
    /* accessory: IN1 RD3, IN2 RD11, OC4 */
    { &RPD3R, &RPD11R, &LATDSET, &LATDCLR, &LATDSET, &LATDCLR, 1u << 3, 1u << 11, &OC4RS, 0xB, -1 },
};

static void motor_mode(motor_hw_t *m, int8_t mode)
{
    if (m->mode == mode) return;
    /* Unmap both pins first: each falls back to its latch, never to a moment of full drive. */
    *m->rp1 = 0;
    *m->rp2 = 0;
    switch (mode) {
    case MODE_COAST:
        *m->lat1_clr = m->bit1;
        *m->lat2_clr = m->bit2;
        break;
    case MODE_BRAKE:
        *m->lat1_set = m->bit1;
        *m->lat2_set = m->bit2;
        break;
    case MODE_FWD:              /* IN1 high, IN2 pulsed */
        *m->lat1_set = m->bit1;
        *m->lat2_set = m->bit2;
        *m->rp2 = m->pps;
        break;
    case MODE_REV:              /* IN2 high, IN1 pulsed */
        *m->lat1_set = m->bit1;
        *m->lat2_set = m->bit2;
        *m->rp1 = m->pps;
        break;
    }
    m->mode = mode;
}

void hal_motor_output(int motor, int32_t duty, bool enabled)
{
    if (motor < 0 || motor > 4) return;
    motor_hw_t *m = &s_m[motor];
    if (!enabled) { motor_mode(m, MODE_COAST); return; }
    if (duty == 0) { motor_mode(m, MODE_BRAKE); return; }
    uint32_t mag = (uint32_t)(duty < 0 ? -duty : duty);
    if (mag > DUTY_FULL) mag = DUTY_FULL;
    /* The pulsed pin is high (brake) for OCxRS of PWM_PERIOD counts: the drive share is the rest. */
    uint32_t rs = PWM_PERIOD - (PWM_PERIOD * mag + DUTY_FULL / 2) / DUTY_FULL;
    *m->ocrs = rs;                                   /* takes effect at the next period */
    motor_mode(m, duty > 0 ? MODE_FWD : MODE_REV);
}

static void motors_init(void)
{
    /* Analog off on the bridge inputs that share analog pins (RB6 AN6, RD1-RD3 AN24-AN26). */
    ANSELBCLR = 1u << 6;
    ANSELDCLR = (1u << 1) | (1u << 2) | (1u << 3);
    /* Every input low (coast), as outputs. */
    LATDCLR = (1u << 0) | (1u << 1) | (1u << 2) | (1u << 3) | (1u << 5) | (1u << 11);
    LATFCLR = (1u << 1) | (1u << 8) | (1u << 12);
    LATBCLR = 1u << 6;
    TRISDCLR = (1u << 0) | (1u << 1) | (1u << 2) | (1u << 3) | (1u << 5) | (1u << 11);
    TRISFCLR = (1u << 1) | (1u << 8) | (1u << 12);
    TRISBCLR = 1u << 6;
    for (int i = 0; i < 5; i++) { s_m[i].mode = -1; motor_mode(&s_m[i], MODE_COAST); }

    /* Timer2: the PWM time base, 20 kHz from PBCLK with no prescaler (as CutcutGo). */
    T2CON = 0;
    TMR2 = 0;
    PR2 = PWM_PERIOD - 1;

    /* OC1-OC5 in PWM mode on Timer2, output high (brake share 100 %) until driven. */
    OC1CON = 0; OC1R = PWM_PERIOD; OC1RS = PWM_PERIOD; OC1CONbits.OCTSEL = 0; OC1CONbits.OCM = 0b110; OC1CONbits.ON = 1;
    OC2CON = 0; OC2R = PWM_PERIOD; OC2RS = PWM_PERIOD; OC2CONbits.OCTSEL = 0; OC2CONbits.OCM = 0b110; OC2CONbits.ON = 1;
    OC3CON = 0; OC3R = PWM_PERIOD; OC3RS = PWM_PERIOD; OC3CONbits.OCTSEL = 0; OC3CONbits.OCM = 0b110; OC3CONbits.ON = 1;
    OC4CON = 0; OC4R = PWM_PERIOD; OC4RS = PWM_PERIOD; OC4CONbits.OCTSEL = 0; OC4CONbits.OCM = 0b110; OC4CONbits.ON = 1;
    OC5CON = 0; OC5R = PWM_PERIOD; OC5RS = PWM_PERIOD; OC5CONbits.OCTSEL = 0; OC5CONbits.OCM = 0b110; OC5CONbits.ON = 1;
    T2CONbits.TCKPS = 0;
    T2CONbits.TON = 1;
}

/* ------------------------------------------------------------------ */
/* Encoders                                                            */
/* ------------------------------------------------------------------ */

static inline void decode(uint32_t g)
{
    enc_update(&g_enc[0], (uint8_t)((g >> ENC_SHIFT_0) & 3u));
    enc_update(&g_enc[1], (uint8_t)((g >> ENC_SHIFT_1) & 3u));
    enc_update(&g_enc[2], (uint8_t)((g >> ENC_SHIFT_2) & 3u));
    enc_update(&g_enc[3], (uint8_t)((g >> ENC_SHIFT_3) & 3u));
    enc_update(&g_enc[4], (uint8_t)((g >> ENC_SHIFT_4) & 3u));
}

/*
 * One reading of PORTG for all five channels. CutcutGo read PORTG once per
 * motor and checked CNSTATG between reads; a read clears the change status,
 * so an edge on Y arriving with one on X could be dropped. Here: read, clear
 * the flag, decode, and read again until the pins stop changing, so an edge
 * landing between the read and the flag clear is not lost either.
 */
void __ISR(_CHANGE_NOTICE_VECTOR, IPL7AUTO) hal_cn_isr(void)
{
    uint32_t g = PORTG & ENC_PINS_MASK;
    IFS1CLR = _IFS1_CNGIF_MASK;
    for (int guard = 0; guard < 8; guard++) {
        decode(g);
        uint32_t again = PORTG & ENC_PINS_MASK;
        if (again == g) break;
        g = again;
    }
}

static void encoders_init(void)
{
    ANSELGCLR = (1u << 6) | (1u << 7) | (1u << 8) | (1u << 9);
    TRISGSET = ENC_PINS_MASK;
    CNPDGSET = ENC_PINS_MASK;          /* pull-downs, as CutcutGo (without RG2/RG3) */
    CNPUGCLR = ENC_PINS_MASK;
    uint32_t g = PORTG;
    enc_init(&g_enc[0], (uint8_t)((g >> ENC_SHIFT_0) & 3u));
    enc_init(&g_enc[1], (uint8_t)((g >> ENC_SHIFT_1) & 3u));
    enc_init(&g_enc[2], (uint8_t)((g >> ENC_SHIFT_2) & 3u));
    enc_init(&g_enc[3], (uint8_t)((g >> ENC_SHIFT_3) & 3u));
    enc_init(&g_enc[4], (uint8_t)((g >> ENC_SHIFT_4) & 3u));
    CNENG = ENC_PINS_MASK;
    CNCONGbits.ON = 1;
    (void)PORTG;                        /* sets the mismatch reference */
    IFS1CLR = _IFS1_CNGIF_MASK;
    IPC8bits.CNIP = 7;                  /* EVIC_Initialize later ORs priority 1 in: still 7 */
    IPC8bits.CNIS = 0;
    IEC1SET = _IEC1_CNGIE_MASK;
    /* Ports B, D and F (buttons) do not interrupt: buttons are polled. */
    IEC1CLR = _IEC1_CNBIE_MASK | _IEC1_CNDIE_MASK | _IEC1_CNFIE_MASK;
}

/* ------------------------------------------------------------------ */
/* Control loop and time                                               */
/* ------------------------------------------------------------------ */

static volatile uint32_t s_ms;
static uint32_t s_us_acc, s_us_per_tick;
/* Tick cost in CP0 Count cycles (SYSCLK / 2), and the tick period in the same. */
static volatile uint32_t s_tick_last, s_tick_peak;
static uint32_t s_tick_period;

void __ISR(_TIMER_1_VECTOR, IPL5AUTO) hal_t1_isr(void)
{
    uint32_t c0 = _CP0_GET_COUNT();
    IFS0CLR = _IFS0_T1IF_MASK;
    s_us_acc += s_us_per_tick;
    while (s_us_acc >= 1000u) { s_us_acc -= 1000u; s_ms++; }
    vc_tick();
    uint32_t d = _CP0_GET_COUNT() - c0;
    s_tick_last = d;
    if (d > s_tick_peak) s_tick_peak = d;
}

uint32_t hal_millis(void) { return s_ms; }

void hal_tick_load(uint32_t *last_permille, uint32_t *peak_permille)
{
    uint32_t was = hal_irq_save();
    uint32_t last = s_tick_last, peak = s_tick_peak;
    s_tick_peak = 0;
    hal_irq_restore(was);
    uint32_t per = s_tick_period ? s_tick_period : 1u;
    *last_permille = (uint32_t)(((uint64_t)last * 1000u) / per);
    *peak_permille = (uint32_t)(((uint64_t)peak * 1000u) / per);
}

static void control_timer_init(uint32_t rate_hz)
{
    static const uint16_t pre[4] = {1, 8, 64, 256};
    uint32_t k = 0, pr = PB_FREQ_HZ / rate_hz;
    while (pr > 65536u && k < 3) { k++; pr = PB_FREQ_HZ / (rate_hz * pre[k]); }
    s_us_per_tick = 1000000u / rate_hz;
    s_tick_period = (SYS_FREQ_HZ / 2u) / rate_hz;
    T1CON = 0;
    TMR1 = 0;
    PR1 = pr - 1;
    T1CONbits.TCKPS = k;
    IFS0CLR = _IFS0_T1IF_MASK;
    IPC1bits.T1IP = 5;
    IPC1bits.T1IS = 0;
    IEC0SET = _IEC0_T1IE_MASK;
    T1CONbits.TON = 1;
}

uint32_t hal_irq_save(void)
{
    uint32_t was = (IEC0 & _IEC0_T1IE_MASK) ? 1u : 0u;
    IEC0CLR = _IEC0_T1IE_MASK;
    return was;
}

void hal_irq_restore(uint32_t state)
{
    if (state) IEC0SET = _IEC0_T1IE_MASK;
}

/* ------------------------------------------------------------------ */
/* Buttons and LEDs                                                    */
/* ------------------------------------------------------------------ */

static void panel_init(void)
{
    /* buttons: inputs, digital, no internal pulls (as CutcutGo) */
    ANSELBCLR = (1u << 12) | (1u << 13);
    TRISBSET = (1u << 12) | (1u << 13);
    TRISDSET = 1u << 13;
    TRISFSET = 1u << 3;
    CNPUBCLR = (1u << 12) | (1u << 13);
    CNPUDCLR = 1u << 13;
    CNPUFCLR = 1u << 3;
    /* LEDs: outputs, off */
    ANSELBCLR = (1u << 10) | (1u << 11);
    ANSELECLR = 1u << 4;
    LATBCLR = (1u << 10) | (1u << 11);
    LATECLR = 1u << 4;
    LATFCLR = (1u << 4) | (1u << 5) | (1u << 13);
    TRISBCLR = (1u << 10) | (1u << 11);
    TRISECLR = 1u << 4;
    TRISFCLR = (1u << 4) | (1u << 5) | (1u << 13);
}

uint8_t hal_buttons(void)
{
    uint8_t b = 0;
    if (!(PORTD & (1u << 13))) b |= VC_BTN_LOAD;
    if (!(PORTF & (1u << 3))) b |= VC_BTN_POWER;
    if (PORTB & (1u << 12)) b |= VC_BTN_PAUSE;
    if (PORTB & (1u << 13)) b |= VC_BTN_LOGO;
    return b;
}

static inline void led(volatile uint32_t *set, volatile uint32_t *clr, uint32_t bit, bool on)
{
    if (on) *set = bit; else *clr = bit;
}

void hal_leds(uint8_t mask)
{
    led(&LATFSET, &LATFCLR, 1u << 4, mask & VC_LED_POWER_WHITE);
    led(&LATFSET, &LATFCLR, 1u << 5, mask & VC_LED_POWER_RED);
    led(&LATESET, &LATECLR, 1u << 4, mask & VC_LED_POWER_BLUE);
    led(&LATFSET, &LATFCLR, 1u << 13, mask & VC_LED_LOAD);
    led(&LATBSET, &LATBCLR, 1u << 11, mask & VC_LED_LOGO);
    led(&LATBSET, &LATBCLR, 1u << 10, mask & VC_LED_PAUSE);
}

/* ------------------------------------------------------------------ */
/* Settings flash                                                      */
/* ------------------------------------------------------------------ */

/*
 * Run-time self-programming (data sheet section 5, FRM section 5): the
 * unlock sequence with interrupts off, then WR. The CPU stalls while the
 * flash is busy (page erase 22-29 ms, word 44-59 us), so the core only asks
 * with every motor braked and nothing moving.
 */
static bool nvm_op(uint32_t op)
{
    uint32_t ie = __builtin_disable_interrupts();
    NVMCON = _NVMCON_WREN_MASK | op;
    for (volatile int i = 0; i < 100; i++) {}      /* low-voltage detect start-up, > 6 us */
    NVMKEY = 0x0;
    NVMKEY = 0xAA996655u;
    NVMKEY = 0x556699AAu;
    NVMCONSET = _NVMCON_WR_MASK;
    while (NVMCON & _NVMCON_WR_MASK) {}
    NVMCONCLR = _NVMCON_WREN_MASK;
    if (ie & 1u) __builtin_enable_interrupts();
    return (NVMCON & (_NVMCON_WRERR_MASK | _NVMCON_LVDERR_MASK)) == 0;
}

uint32_t hal_nv_page_size(void) { return NV_PAGE_BYTES; }

const uint8_t *hal_nv_page(int page)
{
    return (const uint8_t *)(NV_BASE_KSEG1 + (uint32_t)(page & 1) * NV_PAGE_BYTES);
}

bool hal_nv_erase(int page)
{
    if (page < 0 || page >= NV_PAGES) return false;
    NVMADDR = NV_BASE_PHYS + (uint32_t)page * NV_PAGE_BYTES;
    return nvm_op(0x4);                              /* page erase */
}

bool hal_nv_program(int page, uint32_t offset, const uint32_t *words, uint32_t nwords)
{
    if (page < 0 || page >= NV_PAGES || (offset & 3u) || offset + nwords * 4u > NV_PAGE_BYTES) return false;
    for (uint32_t i = 0; i < nwords; i++) {
        NVMADDR = NV_BASE_PHYS + (uint32_t)page * NV_PAGE_BYTES + offset + 4u * i;
        NVMDATA = words[i];
        if (!nvm_op(0x1)) return false;              /* word program */
    }
    return true;
}

/* ------------------------------------------------------------------ */
/* Power                                                               */
/* ------------------------------------------------------------------ */

void hal_motors_safe(void)
{
    for (int i = 0; i < 5; i++) { s_m[i].mode = -1; motor_mode(&s_m[i], MODE_COAST); }
}

void hal_power_off(void)
{
    /* As CutcutGo's shutdown: motors off, LEDs off, software reset. The bootloader then waits for the power button. */
    IEC0CLR = _IEC0_T1IE_MASK;
    hal_motors_safe();
    hal_leds(0);
    for (volatile uint32_t i = 0; i < 2000000u; i++) {}   /* let the last USB bytes go */
    __builtin_disable_interrupts();
    SYSKEY = 0x00000000u;
    SYSKEY = 0xAA996655u;
    SYSKEY = 0x556699AAu;
    RSWRSTSET = 1;
    volatile uint32_t dummy = RSWRST;
    (void)dummy;
    for (;;) {}
}

/* ------------------------------------------------------------------ */

void hal_init(void)
{
    motors_init();
    panel_init();
    encoders_init();
    vc_init();                          /* settings from flash, the machine at rest */
    control_timer_init(vc_rate_hz());
}

/* ------------------------------------------------------------------ */
/* The head's two-wire bus and its unidentified lines                  */
/* ------------------------------------------------------------------ */

/*
 * SCL and SDA on RA2 (pin 58) and RA3 (pin 59), per the reverse-engineered schematic (J500
 * pins 3 and 2, the ribbon cable to the carriage). Digital only on this part (ANSELA has
 * neither), and nothing else here uses port A. Open drain by hand: the latch stays 0, and a
 * line is pulled low by making it an output, released by making it an input.
 */
#define I2C_SCL (1u << 2)
#define I2C_SDA (1u << 3)

void hal_i2c_lines(bool scl_released, bool sda_released)
{
    LATACLR = I2C_SCL | I2C_SDA;
    if (scl_released) TRISASET = I2C_SCL; else TRISACLR = I2C_SCL;
    if (sda_released) TRISASET = I2C_SDA; else TRISACLR = I2C_SDA;
}

uint8_t hal_i2c_read(void)
{
    uint32_t p = PORTA;
    return (uint8_t)(((p & I2C_SCL) ? 1u : 0u) | ((p & I2C_SDA) ? 2u : 0u));
}

void hal_i2c_pullups(bool on)
{
    if (on) CNPUASET = I2C_SCL | I2C_SDA; else CNPUACLR = I2C_SCL | I2C_SDA;
}

void hal_delay_us(uint32_t us)
{
    uint32_t c0 = _CP0_GET_COUNT(), n = us * (SYS_FREQ_HZ / 2000000u);
    while (_CP0_GET_COUNT() - c0 < n) { }
}

/*
 * The schematic's UNKNOWN_3 (RB14, pin 43), UNKNOWN_8 (RD8, pin 68) and UNKNOWN_5 (RD9,
 * pin 69): inputs after reset, driven only by $PINS=. RB14 is analog after reset, which reads 0 as a digital input: its
 * analog select is cleared for the read (nothing here samples it as analog).
 */
uint32_t hal_unknown_pins(void)
{
    ANSELBCLR = 1u << 14;              /* direction left alone: driven ones read as driven */
    uint32_t b = PORTB, d = PORTD;
    return ((b >> 14) & 1u) | (((d >> 8) & 1u) << 1) | (((d >> 9) & 1u) << 2);
}

void hal_unknown_drive(uint32_t low, uint32_t high)
{
    /* RB14 */
    if (low & 1u) { LATBCLR = 1u << 14; TRISBCLR = 1u << 14; }
    else if (high & 1u) { LATBSET = 1u << 14; TRISBCLR = 1u << 14; }
    else TRISBSET = 1u << 14;
    /* RD8, RD9 */
    for (int i = 0; i < 2; i++) {
        uint32_t bit = 1u << (8 + i), m = 2u << i;
        if (low & m) { LATDCLR = bit; TRISDCLR = bit; }
        else if (high & m) { LATDSET = bit; TRISDCLR = bit; }
        else TRISDSET = bit;
    }
}

/*
 * Every GPIO of the 100-pin package that this firmware doesn't use and the reverse-engineered
 * schematic doesn't name (and not the oscillator's, USB's or the head bus's). The switch for
 * the carriage's light (the schematic's POWER_TRIGGER, the gate of a P-MOSFET pulled up to
 * 3.3 V) is one of them, or one of RB14, RD8, RD9 (ruled out on the author's machine).
 */
typedef struct { char name[5]; uint8_t port, bit; } spare_t;   /* port 0 A .. 6 G */
static const spare_t s_spare[] = {
    {"RA0", 0, 0}, {"RA1", 0, 1}, {"RA4", 0, 4}, {"RA5", 0, 5}, {"RA6", 0, 6}, {"RA7", 0, 7},
    {"RA9", 0, 9}, {"RA10", 0, 10}, {"RA14", 0, 14}, {"RA15", 0, 15},
    {"RB0", 1, 0}, {"RB1", 1, 1}, {"RB2", 1, 2}, {"RB3", 1, 3}, {"RB4", 1, 4}, {"RB7", 1, 7},
    {"RB8", 1, 8}, {"RB9", 1, 9}, {"RB15", 1, 15},
    {"RC1", 2, 1}, {"RC2", 2, 2}, {"RC3", 2, 3}, {"RC4", 2, 4}, {"RC13", 2, 13}, {"RC14", 2, 14},
    {"RD4", 3, 4}, {"RD6", 3, 6}, {"RD7", 3, 7}, {"RD10", 3, 10}, {"RD12", 3, 12}, {"RD14", 3, 14},
    {"RD15", 3, 15},
    {"RE0", 4, 0}, {"RE1", 4, 1}, {"RE2", 4, 2}, {"RE3", 4, 3}, {"RE5", 4, 5}, {"RE6", 4, 6},
    {"RE7", 4, 7}, {"RE8", 4, 8}, {"RE9", 4, 9},
    {"RF0", 5, 0}, {"RF2", 5, 2},
};
#define N_SPARE ((int)(sizeof s_spare / sizeof s_spare[0]))

/* A port's registers, in words from its ANSEL: CLR +1, SET +2. */
enum { P_ANSEL = 0, P_TRIS = 4, P_PORT = 8, P_LAT = 12, P_CNPU = 20, P_CNPD = 24 };
static volatile uint32_t *port_regs(int port) { return (volatile uint32_t *)&ANSELA + port * 0x40; }

int hal_pin_count(void) { return N_SPARE; }
const char *hal_pin_name(int i) { return i >= 0 && i < N_SPARE ? s_spare[i].name : "?"; }

uint8_t hal_pin_survey(int i)
{
    if (i < 0 || i >= N_SPARE) return 0;
    volatile uint32_t *r = port_regs(s_spare[i].port);
    uint32_t m = 1u << s_spare[i].bit;
    uint32_t ansel = r[P_ANSEL] & m, tris = r[P_TRIS] & m, lat = r[P_LAT] & m;
    uint32_t pu = r[P_CNPU] & m, pd = r[P_CNPD] & m;
    r[P_ANSEL + 1] = m;
    r[P_CNPU + 1] = m;
    r[P_CNPD + 1] = m;
    r[P_TRIS + 2] = m;                       /* an input */
    hal_delay_us(50);
    uint8_t v = (r[P_PORT] & m) ? 1u : 0u;
    r[P_CNPD + 2] = m; hal_delay_us(100);
    if (r[P_PORT] & m) v |= 2u;
    r[P_CNPD + 1] = m;
    r[P_CNPU + 2] = m; hal_delay_us(100);
    if (r[P_PORT] & m) v |= 4u;
    r[P_CNPU + 1] = m;
    /* as it was */
    if (pu) r[P_CNPU + 2] = m;
    if (pd) r[P_CNPD + 2] = m;
    if (!tris) r[P_TRIS + 1] = m;
    if (ansel) r[P_ANSEL + 2] = m;
    if (!tris) v |= 0x10u;
    if (lat) v |= 0x20u;
    return v;
}

static uint8_t s_spare_saved[N_SPARE];      /* bit 0 saved, 1 was an input, 2 latch was high */

void hal_pin_drive(int i, int level)
{
    if (i < 0 || i >= N_SPARE) return;
    volatile uint32_t *r = port_regs(s_spare[i].port);
    uint32_t m = 1u << s_spare[i].bit;
    if (level < 0) {
        if (!(s_spare_saved[i] & 1u)) return;
        if (s_spare_saved[i] & 4u) r[P_LAT + 2] = m; else r[P_LAT + 1] = m;
        if (s_spare_saved[i] & 2u) r[P_TRIS + 2] = m; else r[P_TRIS + 1] = m;
        s_spare_saved[i] = 0;
        return;
    }
    if (!(s_spare_saved[i] & 1u))
        s_spare_saved[i] = (uint8_t)(1u | ((r[P_TRIS] & m) ? 2u : 0u) | ((r[P_LAT] & m) ? 4u : 0u));
    r[P_ANSEL + 1] = m;
    if (level) r[P_LAT + 2] = m; else r[P_LAT + 1] = m;
    r[P_TRIS + 1] = m;                       /* an output */
}

/* The carriage's light: RF2 pulled low switches it on (found on the author's machine with
   $PIN, 15 November 2026). Released, the switch's own pull-up turns it off. */
void hal_light(bool on)
{
    LATFCLR = 1u << 2;
    if (on) TRISFCLR = 1u << 2; else TRISFSET = 1u << 2;
}
