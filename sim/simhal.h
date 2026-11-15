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
    /* The head's two-wire bus, with one made-up device on it (i2c_addr 0: none). */
    uint8_t i2c_addr;
    uint8_t i2c_regs[256];
    bool i2c_no_pullups;          /* lines float low until the MCU's pull-ups are on */
    bool i2c_pullups;             /* the MCU's pull-ups */
    bool i2c_scl, i2c_sda;        /* the master's side: released */
    bool i2c_pull;                /* the device pulling SDA low */
    int i2c_state, i2c_bit, i2c_first;
    uint8_t i2c_byte, i2c_reg;
    bool i2c_rw, i2c_master_ack;
    uint32_t unknown_pins;
    uint32_t unknown_low, unknown_high;   /* what the firmware drives */
    /* Four made-up spare pins: pulled high, pulled low, floating, held high; and the light,
       on while the first is driven low. */
    int8_t pin_drive[4];                   /* -1 not driven, else the level */
    bool light;
} simhal_t;

extern simhal_t g_sim;

void simhal_reset(void);   /* everything off, flash erased */

#endif
