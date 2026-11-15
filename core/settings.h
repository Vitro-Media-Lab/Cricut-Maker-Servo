/*
 * The settings model: every $N value, its range and default, kept as int32
 * scaled by 10^decimals. Numbering follows GRBL where GRBL has the same idea
 * ($10, $11, $100-$132) and uses its own ranges for the servo.
 *
 * Settings live in flash (core/nvstore.c) and survive power-off, unlike
 * CutcutGo's, which were in RAM only.
 */
#ifndef VC_SETTINGS_H
#define VC_SETTINGS_H

#include <stdint.h>
#include <stdbool.h>
#include "config.h"

/* X(name, id, decimals, min, max, default, flags) */
#define SET_FLAG_REBOOT 1   /* takes effect after a reset or power cycle */

/* Defaults for the four servo motors: X, Y, ZA (holder A), ZB (holder B). */
#define SETTINGS_TABLE(X) \
    X(S_STATUS_MASK,   10, 0, 0, 255, 1, 0) \
    X(S_JUNCTION_DEV,  11, 3, 1, 5000, 20, 0) \
    X(S_SOFT_LIMITS,   20, 0, 0, 1, 0, 0) \
    X(S_HOME_LOCATE,   24, 0, 0, 6000, 300, 0) \
    X(S_HOME_SEEK,     25, 0, 10, 6000, 2000, 0) \
    X(S_HOME_PULLOFF,  27, 3, 0, 10000, 1000, 0) \
    X(S_CPM_X,        100, 3, 1000, 10000000, 94080, 0) \
    X(S_CPM_Y,        101, 3, 1000, 10000000, 233120, 0) \
    X(S_CPM_ZA,       102, 3, 1000, 10000000, 89280, 0) \
    X(S_CPM_ZB,       103, 3, 1000, 10000000, 346080, 0) \
    X(S_RATE_X,       110, 0, 10, 60000, 6000, 0) \
    X(S_RATE_Y,       111, 0, 10, 60000, 4500, 0) \
    X(S_RATE_ZA,      112, 0, 10, 60000, 3000, 0) \
    X(S_RATE_ZB,      113, 0, 10, 60000, 1500, 0) \
    X(S_ACC_X,        120, 0, 1, 50000, 800, 0) \
    X(S_ACC_Y,        121, 0, 1, 50000, 500, 0) \
    X(S_ACC_ZA,       122, 0, 1, 50000, 1500, 0) \
    X(S_ACC_ZB,       123, 0, 1, 50000, 1000, 0) \
    X(S_TRAVEL_X,     130, 0, 1, 2000, 330, 0) \
    X(S_TRAVEL_Y,     131, 0, 1, 5000, 640, 0) \
    X(S_DEPTH_Z,      132, 3, 0, 50000, 12000, 0) \
    X(S_BL_X,         140, 3, 0, 5000, 0, 0) \
    X(S_BL_Y,         141, 3, 0, 5000, 0, 0) \
    X(S_BL_ZA,        142, 3, 0, 5000, 0, 0) \
    X(S_BL_ZB,        143, 3, 0, 5000, 0, 0) \
    X(S_BL_SPEED,     144, 0, 1, 1000, 20, 0) \
    X(S_KP_X,         150, 3, 0, 1000000, 2500, 0) \
    X(S_KP_Y,         151, 3, 0, 1000000, 1600, 0) \
    X(S_KP_ZA,        152, 3, 0, 1000000, 1650, 0) \
    X(S_KP_ZB,        153, 3, 0, 1000000, 820, 0) \
    X(S_KI_X,         160, 3, 0, 100000000, 10000, 0) \
    X(S_KI_Y,         161, 3, 0, 100000000, 10000, 0) \
    X(S_KI_ZA,        162, 3, 0, 100000000, 16000, 0) \
    X(S_KI_ZB,        163, 3, 0, 100000000, 4500, 0) \
    X(S_KD_X,         170, 3, 0, 10000000, 11000, 0) \
    X(S_KD_Y,         171, 3, 0, 10000000, 8200, 0) \
    X(S_KD_ZA,        172, 3, 0, 10000000, 8200, 0) \
    X(S_KD_ZB,        173, 3, 0, 10000000, 11000, 0) \
    X(S_KFF_X,        180, 3, 0, 10000000, 3610, 0) \
    X(S_KFF_Y,        181, 3, 0, 10000000, 2950, 0) \
    X(S_KFF_ZA,       182, 3, 0, 10000000, 4570, 0) \
    X(S_KFF_ZB,       183, 3, 0, 10000000, 3470, 0) \
    X(S_KAFF_X,       190, 3, 0, 100000000, 141700, 0) \
    X(S_KAFF_Y,       191, 3, 0, 100000000, 171600, 0) \
    X(S_KAFF_ZA,      192, 3, 0, 100000000, 89600, 0) \
    X(S_KAFF_ZB,      193, 3, 0, 100000000, 68000, 0) \
    X(S_KFC_X,        200, 3, 0, 100000, 6000, 0) \
    X(S_KFC_Y,        201, 3, 0, 100000, 10000, 0) \
    X(S_KFC_ZA,       202, 3, 0, 100000, 8000, 0) \
    X(S_KFC_ZB,       203, 3, 0, 100000, 8000, 0) \
    X(S_IMAX_X,       210, 3, 0, 100000, 20000, 0) \
    X(S_IMAX_Y,       211, 3, 0, 100000, 20000, 0) \
    X(S_IMAX_ZA,      212, 3, 0, 100000, 20000, 0) \
    X(S_IMAX_ZB,      213, 3, 0, 100000, 20000, 0) \
    X(S_UMAX_X,       220, 3, 0, 100000, 80000, 0) \
    X(S_UMAX_Y,       221, 3, 0, 100000, 80000, 0) \
    X(S_UMAX_ZA,      222, 3, 0, 100000, 80000, 0) \
    X(S_UMAX_ZB,      223, 3, 0, 100000, 80000, 0) \
    X(S_DEADBAND_X,   230, 0, 0, 1000, 1, 0) \
    X(S_DEADBAND_Y,   231, 0, 0, 1000, 1, 0) \
    X(S_DEADBAND_ZA,  232, 0, 0, 1000, 1, 0) \
    X(S_DEADBAND_ZB,  233, 0, 0, 1000, 1, 0) \
    X(S_FERR_X,       240, 3, 10, 100000, 2000, 0) \
    X(S_FERR_Y,       241, 3, 10, 100000, 2000, 0) \
    X(S_FERR_ZA,      242, 3, 10, 100000, 2000, 0) \
    X(S_FERR_ZB,      243, 3, 10, 100000, 2000, 0) \
    X(S_POL_X,        250, 0, 0, 3, 0, 0) \
    X(S_POL_Y,        251, 0, 0, 3, 3, 0) \
    X(S_POL_ZA,       252, 0, 0, 3, 1, 0) \
    X(S_POL_ZB,       253, 0, 0, 3, 2, 0) \
    X(S_ENC_X,        260, 0, 0, N_ENC - 1, 0, 0) \
    X(S_ENC_Y,        261, 0, 0, N_ENC - 1, 1, 0) \
    X(S_ENC_ZA,       262, 0, 0, N_ENC - 1, 3, 0) \
    X(S_ENC_ZB,       263, 0, 0, N_ENC - 1, 4, 0) \
    X(S_ENABLE,       300, 0, 0, 15, 0, 0) \
    X(S_RATE_HZ,      301, 0, 250, 4000, 1000, SET_FLAG_REBOOT) \
    X(S_SETTLE_WIN,   302, 0, 0, 1000, 4, 0) \
    X(S_SETTLE_MS,    303, 0, 0, 1000, 15, 0) \
    X(S_Z_WAIT_MS,    304, 0, 0, 10000, 800, 0) \
    X(S_FERR_MS,      305, 0, 1, 5000, 60, 0) \
    X(S_HOME_DUTY,    310, 3, 1000, 100000, 35000, 0) \
    X(S_STALL_MM,     311, 3, 10, 5000, 400, 0) \
    X(S_PRESS_DUTY,   312, 3, 0, 100000, 40000, 0) \
    X(S_ENC_GUESS,    313, 0, 0, 1, 1, 0) \
    X(S_ENC_LIMIT,    314, 0, 0, 100000, 500, 0) \
    X(S_HOLDER_REST,  315, 0, 0, 3, 2, 0) \
    X(S_HOLD_LIFT,    320, 0, 0, 1, 1, 0) \
    X(S_LOAD_MM,      321, 3, 0, 300000, 50000, 0) \
    X(S_UNLOAD_MM,    322, 3, 0, 2000000, 50000, 0) \
    X(S_LOAD_FEED,    323, 0, 10, 60000, 1500, 0) \
    X(S_BTN_ENABLE,   330, 0, 0, 15, 3, 0) \
    X(S_BTN_INVERT,   331, 0, 0, 15, 0, 0) \
    X(S_POWER_MS,     332, 0, 300, 10000, 2000, 0)

#define SET_ENUM(name, id, dec, mn, mx, def, fl) name,
typedef enum { SETTINGS_TABLE(SET_ENUM) S_COUNT } setting_t;
#undef SET_ENUM

typedef struct {
    uint16_t id;
    uint8_t dec;
    uint8_t flags;
    int32_t min, max, def;
} setting_info_t;

extern const setting_info_t g_setting_info[S_COUNT];
extern int32_t g_set[S_COUNT];

/* Per-motor groups are four consecutive entries: S_KP_X + motor, and so on. */
#define SETM(base, m) (g_set[(base) + (m)])

void settings_defaults(void);
/* Index of $id, or -1. */
int settings_find(int id);
/* Set from text ("12.5"). Returns 0, or a GRBL error code (2 bad number, 3 unknown, 33 out of range). */
int settings_set_text(int id, const char *text);
/* "$id=value" into buf (at least 32 bytes), returns its length. */
int settings_format(char *buf, int index);
/* Bumped whenever a value changes; the main loop saves when it moves. */
extern uint32_t g_settings_version;

#endif
