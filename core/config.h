/*
 * Compile-time configuration of the portable core.
 *
 * Everything a user may want to change at run time is a $ setting instead
 * (core/settings.c). What is here sizes buffers and names things.
 */
#ifndef VC_CONFIG_H
#define VC_CONFIG_H

#define FW_NAME     "vitro-servo"
#define FW_VERSION  "0.1.7"

/* Logical axes, as G-code sees them. Z is whichever holder T0/T1 selected. */
enum { AX_X = 0, AX_Y = 1, AX_Z = 2, N_AXES = 3 };

/* Servo-controlled motors. ZA is holder A (T0, pens), ZB is holder B (T1, blades). */
enum { M_X = 0, M_Y = 1, M_ZA = 2, M_ZB = 3, N_MOTORS = 4 };

/* Encoder channels the hardware decodes (the accessory gear is channel 4 by default). */
#define N_ENC 5

/*
 * Planner ring size. One slot is always kept empty, so 127 blocks can be
 * queued, which is what CutcutGo's 128-block GRBL planner reported and what
 * Vitro Studio's link assumes when it turns Bf's free count into a used count.
 */
#ifndef PLANNER_SIZE
#define PLANNER_SIZE 128
#endif
#define PLANNER_USABLE (PLANNER_SIZE - 1)

#define LINE_MAX  256   /* longest G-code line accepted */
#define RX_SIZE   1024  /* host to firmware bytes waiting to be parsed */
#define TX_SIZE   2048  /* firmware to host bytes waiting for USB */

/* Q formats used across the core. */
#define Q8   256
#define Q16  65536

/* Full-scale motor command, signed: +-DUTY_FULL is 100 % PWM drive. */
#define DUTY_FULL 32767

#endif
