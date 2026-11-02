/*
 * G-code: the subset Vitro Studio and InkCut send, and what GRBL senders
 * commonly add. A cleaned line (upper case, no spaces, no comments) is parsed
 * into gc_line_t, then gc_prepare() works out what it does against the modal
 * state without changing it. The protocol layer commits it with the new
 * state only once the action can run (room in the planner, motion finished),
 * so a line that has to wait has no effect until it runs.
 *
 * Supported: G0 G1 G4 G20 G21 G90 G91 G53, T0 T1, F, accepted and ignored
 * G17 G40 G49 G54 G61 G64 G94 G90.1 G91.1 M2 M3 M4 M5 M7 M8 M9 M30 S N.
 * Not yet: G2/G3 arcs, G92 offsets, G28/G30 (error:20).
 */
#ifndef VC_GCODE_H
#define VC_GCODE_H

#include <stdint.h>
#include <stdbool.h>
#include "config.h"

#define GC_NONE 0xFF

typedef struct {
    uint8_t motion;            /* GC_NONE, 0 (G0), 1 (G1) */
    uint8_t units;             /* GC_NONE, 20, 21 */
    uint8_t distance;          /* GC_NONE, 90, 91 */
    bool dwell;                /* G4 */
    bool g53;                  /* machine coordinates for this line */
    bool has_axis[N_AXES];
    int32_t axis[N_AXES];      /* as written, in 1e-5 of the line's units (21 m range) */
    bool has_f, has_p, has_t;
    int32_t f;                 /* 1e-4 units per minute */
    int32_t p;                 /* 1e-4 seconds */
    int32_t t;
} gc_line_t;

typedef struct {
    bool inches;               /* G20 */
    bool relative;             /* G91 */
    uint8_t motion;            /* 0 or 1 */
    int32_t feed_ums;          /* last F, micrometres per second; 0 = never set */
    uint8_t holder;            /* 0 = A (T0), 1 = B (T1) */
    int32_t pos_um[N_AXES];    /* where the parser thinks the tool is */
} gc_state_t;

typedef enum { ACT_NONE, ACT_MOVE, ACT_DWELL, ACT_TOOL } gc_act_kind_t;

typedef struct {
    gc_act_kind_t kind;
    int32_t target_um[N_AXES];
    int32_t feed_ums;          /* 0 for a rapid (G0) */
    int32_t dwell_ms;
    uint8_t holder;
} gc_action_t;

/* Clean raw text: upper case, no whitespace, no ( ) or ; comments. Returns length. */
int gc_clean(const char *in, char *out, int max);

/* Parse a cleaned line. Returns 0 or a GRBL error code. */
int gc_parse(const char *line, gc_line_t *out);

/*
 * What the line does, given the modal state: fills *act and the state after
 * it (*next). Does not change *cur. Returns 0 or a GRBL error code.
 */
int gc_prepare(const gc_line_t *ln, const gc_state_t *cur, gc_state_t *next, gc_action_t *act);

/* "[GC:G1 G54 G17 G21 G90 G94 M5 M9 T0 F1500 S0]" */
int gc_format_state(char *buf, int max, const gc_state_t *s);

#endif
