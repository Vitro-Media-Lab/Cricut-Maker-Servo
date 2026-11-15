/*
 * What the portable core needs from a platform. Implemented twice: by
 * hal/pic32mx470 for the Cricut Maker, and by sim/simhal.c for the host
 * simulation and tests.
 *
 * Calling contexts:
 *   [tick]  from vc_tick(), the control-loop timer interrupt
 *   [main]  from vc_poll() or vc_init(), the main loop
 */
#ifndef VC_HAL_H
#define VC_HAL_H

#include <stdint.h>
#include <stdbool.h>

/*
 * [tick] Drive a motor. duty is -DUTY_FULL..+DUTY_FULL in the motor's
 * electrical sense: positive is the driver's forward (IN1 high, IN2
 * pulsed), negative is reverse. 0 brakes (both inputs high, slow decay).
 * enabled = false lets the motor coast (both inputs low). Motor index 0..4,
 * where 4 is the accessory channel.
 */
void hal_motor_output(int motor, int32_t duty, bool enabled);

/* [any] Milliseconds since power-on. */
uint32_t hal_millis(void);

/* [main] Raw button levels, already turned into "pressed" bits (VC_BTN_*). */
uint8_t hal_buttons(void);
#define VC_BTN_LOAD   1u
#define VC_BTN_POWER  2u
#define VC_BTN_PAUSE  4u
#define VC_BTN_LOGO   8u

/* [main] Front panel LEDs (VC_LED_*). */
void hal_leds(uint8_t mask);
#define VC_LED_POWER_WHITE 1u
#define VC_LED_POWER_RED   2u
#define VC_LED_POWER_BLUE  4u
#define VC_LED_PAUSE       8u
#define VC_LED_LOGO       16u
#define VC_LED_LOAD       32u

/*
 * [main] Settings storage: NV_PAGES pages of hal_nv_page_size() bytes,
 * memory-mapped for reading. Erase sets every byte to 0xFF. Program writes
 * 32-bit words to erased locations only. Both may stall the CPU (on the
 * PIC32MX a page erase stops everything for up to 29 ms), so the core only
 * calls them with the motors braked and nothing moving.
 */
#define NV_PAGES 2
uint32_t hal_nv_page_size(void);
const uint8_t *hal_nv_page(int page);
bool hal_nv_erase(int page);
bool hal_nv_program(int page, uint32_t offset, const uint32_t *words, uint32_t nwords);

/* [main] Mask and restore the control-loop interrupt around shared updates. */
uint32_t hal_irq_save(void);
void hal_irq_restore(uint32_t state);

/* [main] Power off: what the power button's long press ends with. */
void hal_power_off(void);

/*
 * [main] How much of the control-loop period the last tick took, and the
 * most any tick has taken since the last call, both in tenths of a percent
 * (encoder interrupts that land inside a tick count toward it). The peak
 * starts again after each call. A platform that can't measure says 0.
 */
void hal_tick_load(uint32_t *last_permille, uint32_t *peak_permille);

/*
 * [main] The two-wire (I2C) bus on the ribbon cable to the carriage, where the head's sensor
 * is, driven open drain by hand (core/i2c.c): each line is either pulled low or released
 * (and floats high on its pull-up). The core times the bus itself with hal_delay_us.
 */
void hal_i2c_lines(bool scl_released, bool sda_released);
/* bit 0 SCL, bit 1 SDA, as they read now */
uint8_t hal_i2c_read(void);
/* The MCU's own weak pull-ups on both lines, in case the bus has none of its own. */
void hal_i2c_pullups(bool on);
/* [main] Busy-wait this many microseconds (the control tick still interrupts). */
void hal_delay_us(uint32_t us);
/* [main] Levels of the head connector's lines no one has identified yet, one bit each
   (hal/pic32mx470: bit 0 RB14, bit 1 RD8, bit 2 RD9), read as inputs, left as they are. */
uint32_t hal_unknown_pins(void);
/* [main] Drive them: the lines in `low` pulled low, those in `high` driven high, the rest
   inputs again (the reset state). */
void hal_unknown_drive(uint32_t low, uint32_t high);

/*
 * [main] The MCU pins nothing here uses and the schematic doesn't name (hal/pic32mx470), to
 * find the one that switches the carriage's light. hal_pin_survey reads pin i as an input
 * three ways and puts it back as it was: bit 0 as it floats, bit 1 with the MCU's pull-down,
 * bit 2 with its pull-up; bit 4 set if it was an output, bit 5 if that output was high.
 * hal_pin_drive: 0 low, 1 high, -1 back to how it was before it was first driven.
 */
/* [main] The carriage's light, under its sensor (RF2 low on the Cricut Maker 1). Off at power-up. */
void hal_light(bool on);
int hal_pin_count(void);
const char *hal_pin_name(int i);
uint8_t hal_pin_survey(int i);
void hal_pin_drive(int i, int level);

#endif
