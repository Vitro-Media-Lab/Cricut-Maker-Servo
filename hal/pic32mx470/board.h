/*
 * Cricut Maker 1 ("Champagne") main board: what is wired where.
 *
 * Sources: CutcutGo's hal/config.h, button.h and led.h (MIT, Damien
 * Cauquil), which run on the machine, checked against CutcutGo's reverse-
 * engineered schematic (docs/source/_static/documents/CricutMaker-
 * schematics.pdf) and the PIC32MX470 data sheet (DS60001185G). Where the two
 * disagree it is said below; nothing here has been tested by this firmware.
 *
 *   MCU      PIC32MX470F512L, SYSCLK 96 MHz, PBCLK 48 MHz (clock and
 *            configuration words come from the UF2 bootloader)
 *   drivers  Allegro A4950E (X, Y, accessory) and A4954 dual (both tool
 *            holders), motor supply 12 V. IN1 high + IN2 low drives forward,
 *            the reverse backward, both high brakes (slow decay), both low
 *            coasts and, after 1 ms, sleeps.
 *   PWM      Timer2 at 20 kHz (PR2 = 2400), five output-compare modules in
 *            PWM mode, routed by peripheral pin select to whichever input
 *            of the motor's bridge is pulsed for the direction wanted; the
 *            other input is held high, so the bridge alternates drive and
 *            brake (slow decay) and the drive share is 1 - OC duty.
 */
#ifndef VC_BOARD_H
#define VC_BOARD_H

#define SYS_FREQ_HZ     96000000u
#define PB_FREQ_HZ      48000000u
#define PWM_FREQ_HZ     20000u
#define PWM_PERIOD      (PB_FREQ_HZ / PWM_FREQ_HZ)      /* PR2 + 1 = 2400 counts */

/*
 * Motor channels (index = core motor number; 4 is the accessory).
 * PPS output codes from data sheet table 12-2: 0b1011 selects OC3 on group 1
 * pins (RPD2, RPF1), OC4 on group 2 (RPD3, RPD11), OC5 on group 3 (RPF12,
 * RPF8) and OC2 on group 4 (RPD0, RPD1); 0b1100 selects OC1 on group 4.
 *
 *   core motor      schematic   IN1    IN2    OC   PPS code
 *   0 X carriage    MOTOR2      RD0    RD1    OC2  0b1011
 *   1 Y rollers     MOTOR1      RD2    RF1    OC3  0b1011
 *   2 ZA holder A   MOTOR5      RF12   RF8    OC5  0b1011   (CutcutGo TOOL1)
 *   3 ZB holder B   MOTOR4      RB6    RD5    OC1  0b1100   (CutcutGo TOOL2)
 *   4 accessory     MOTOR3      RD3    RD11   OC4  0b1011   ("gear in tool B")
 *
 * CutcutGo routed holder B to OC2 (code 0b1011 on RB6/RD5), the same module
 * as X, so the two always shared one duty. Its pins are in group 4, where
 * 0b1100 selects OC1, which nothing used: holder B gets OC1 here.
 */

/*
 * Encoders on port G, all five on the change-notification interrupt. State
 * is (B << 1) | A with A the lower pin, as CutcutGo read them.
 *
 *   channel 0  RG0/RG1    X        (P200 IN3/IN4)
 *   channel 1  RG6/RG7    Y        (P200 IN1/IN2)
 *   channel 2  RG8/RG9    accessory, per CutcutGo; the schematic's head
 *                         connector note puts holder A's encoder here
 *   channel 3  RG12/RG13  holder A, per CutcutGo; the schematic note says B
 *   channel 4  RG14/RG15  holder B, per CutcutGo; unlabelled on the schematic
 *
 * Which channel each motor uses is a setting ($260-$263), so a wrong guess
 * is fixed without rebuilding. RG2/RG3 are left alone (on this part they share
 * pins 57 and 56 with USB D+ and D-). The head's two-wire bus is on RA2/RA3
 * (hal_i2c_lines in hal_pic32.c).
 */
#define ENC_PINS_MASK   0xF3C3u   /* RG0,1,6,7,8,9,12,13,14,15 */
#define ENC_SHIFT_0     0
#define ENC_SHIFT_1     6
#define ENC_SHIFT_2     8
#define ENC_SHIFT_3     12
#define ENC_SHIFT_4     14

/*
 * Buttons. Load/unload and power are known to work in CutcutGo (both read
 * low when pressed). Pause and the logo button do nothing in CutcutGo, so
 * their level is a guess (CutcutGo's code treats them as high when pressed);
 * check with '?' (Pn:H and Pn:S) before enabling them in $330.
 *   RD13 load/unload (low)   RF3 power (low; also the USBID pin)
 *   RB12 pause (high?)       RB13 Cricut logo (high?)
 */

/*
 * LEDs, through NPN transistors, high is on. CutcutGo's led.h has RB11 for
 * the logo and RB10 for pause; the schematic has them the other way round.
 *   RF4 power white   RF5 power red   RE4 power blue
 *   RF13 load/unload  RB11 logo       RB10 pause
 */

/* Settings: the last two 4 KB pages of program flash, kept out of the image by the linker script. */
#define NV_BASE_PHYS    0x1D07E000u
#define NV_BASE_KSEG1   0xBD07E000u   /* read uncached, so a fresh write is never seen stale */
#define NV_PAGE_BYTES   4096u

#endif
