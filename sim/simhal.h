/*
 * The hardware layer for the host: motor outputs go to the plant model,
 * flash is a RAM array that refuses to program unerased words (as the PIC32
 * does), buttons and LEDs are variables.
 */
#ifndef VC_SIMHAL_H
#define VC_SIMHAL_H

#include <stdint.h>
#include <stdbool.h>

#define SIM_NV_PAGE 4096u

typedef struct {
    uint32_t ms;                  /* simulated time */
    int32_t duty[5];              /* last hal_motor_output, electrical sense */
    bool enabled[5];
    uint8_t buttons;              /* VC_BTN_* pressed */
    uint8_t leds;
    uint8_t flash[2][SIM_NV_PAGE];
    int erases[2];
    int program_violations;       /* programs of words that were not erased */
    bool fail_next_program;       /* simulate a power cut mid-save */
    bool powered_off;
    int irq_depth;
} simhal_t;

extern simhal_t g_sim;

void simhal_reset(void);   /* everything off, flash erased */

#endif
