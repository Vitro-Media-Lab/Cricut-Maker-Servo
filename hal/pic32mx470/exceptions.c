/*
 * General exception handler. Replaces Harmony's config/cutcutgo/exceptions.c,
 * which spun forever with the motors still driven at their last duty. Here
 * every motor is let go first, the power LED turns red, then it waits for a
 * debugger (or the power switch). The cause is kept for the debugger.
 */
#include <xc.h>
#include <stdint.h>
#include "hal_pic32.h"

volatile uint32_t g_exception_code, g_exception_addr;

void __attribute__((noreturn)) _general_exception_handler(void)
{
    g_exception_code = (_CP0_GET_CAUSE() & 0x0000007Cu) >> 2;
    g_exception_addr = _CP0_GET_EPC();
    hal_motors_safe();
    LATFCLR = 1u << 4;      /* power white off */
    LATFSET = 1u << 5;      /* power red on */
    for (;;) {}
}
