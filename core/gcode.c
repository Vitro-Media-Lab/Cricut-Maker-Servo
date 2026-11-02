#include "gcode.h"
#include "numfmt.h"
#include "fixed.h"
#include <string.h>

int gc_clean(const char *in, char *out, int max)
{
    int n = 0;
    bool paren = false;
    for (; *in; in++) {
        char c = *in;
        if (paren) { if (c == ')') paren = false; continue; }
        if (c == '(') { paren = true; continue; }
        if (c == ';') break;
        if (c == ' ' || c == '\t' || c == '\r' || c == '\n') continue;
        if (c >= 'a' && c <= 'z') c = (char)(c - 'a' + 'A');
        if (n < max - 1) out[n++] = c;
    }
    out[n] = 0;
    return n;
}

int gc_parse(const char *line, gc_line_t *g)
{
    memset(g, 0, sizeof *g);
    g->motion = g->units = g->distance = GC_NONE;
    uint32_t seen = 0;   /* letters used once only */

    const char *p = line;
    while (*p) {
        char letter = *p++;
        if (letter < 'A' || letter > 'Z') return 1;
        int32_t v;
        /* Axis words to 1e-5 of the line's units, so 4-decimal input rounds once; the rest to 1e-4. */
        int dec = (letter == 'X' || letter == 'Y' || letter == 'Z') ? 5 : 4;
        if (!parse_fixed(&p, dec, &v)) return 2;

        if (letter == 'G') {
            if (v % 1000 != 0) return 20;
            int code = v / 1000;            /* G number times ten: G91.1 is 911 */
            switch (code) {
            case 0: case 10:
                if (g->motion != GC_NONE) return 21;
                g->motion = (uint8_t)(code / 10);
                break;
            case 40: g->dwell = true; break;
            case 200: case 210:
                if (g->units != GC_NONE) return 21;
                g->units = (uint8_t)(code / 10);
                break;
            case 900: case 910:
                if (g->distance != GC_NONE) return 21;
                g->distance = (uint8_t)(code / 10);
                break;
            case 530: g->g53 = true; break;
            case 170: case 400: case 490: case 540: case 610: case 640: case 940: case 901: case 911:
                break;                       /* accepted, nothing to do */
            default:
                return 20;
            }
            continue;
        }
        if (letter == 'M') {
            if (v % 10000 != 0) return 20;
            switch (v / 10000) {
            case 2: case 30: case 3: case 4: case 5: case 7: case 8: case 9: break;
            default: return 20;
            }
            continue;
        }
        if (letter == 'N' || letter == 'S') continue;

        uint32_t bit = 1u << (letter - 'A');
        if (seen & bit) return 25;
        seen |= bit;
        switch (letter) {
        case 'X': g->has_axis[AX_X] = true; g->axis[AX_X] = v; break;
        case 'Y': g->has_axis[AX_Y] = true; g->axis[AX_Y] = v; break;
        case 'Z': g->has_axis[AX_Z] = true; g->axis[AX_Z] = v; break;
        case 'F': if (v < 0) return 4; g->has_f = true; g->f = v; break;
        case 'P': if (v < 0) return 4; g->has_p = true; g->p = v; break;
        case 'T':
            if (v < 0) return 4;
            if (v % 10000 != 0) return 23;
            g->has_t = true; g->t = v / 10000;
            break;
        default:
            return 20;
        }
    }
    return 0;
}

/* 1e-5 of the line's units to micrometres. */
static int32_t to_um(int32_t v, bool inches)
{
    if (inches) return (int32_t)div_round_i64((int64_t)v * 254, 1000);
    return (int32_t)div_round_i64(v, 100);
}

int gc_prepare(const gc_line_t *ln, const gc_state_t *cur, gc_state_t *next, gc_action_t *act)
{
    *next = *cur;
    memset(act, 0, sizeof *act);
    act->kind = ACT_NONE;

    if (ln->units != GC_NONE) next->inches = (ln->units == 20);
    if (ln->distance != GC_NONE) next->relative = (ln->distance == 91);
    if (ln->motion != GC_NONE) next->motion = ln->motion;
    if (ln->has_f) {
        /* 1e-4 mm/min -> um/s is /600; 1e-4 in/min -> um/s is *254/6000 */
        int64_t f = next->inches ? div_round_i64((int64_t)ln->f * 254, 6000) : div_round_i64(ln->f, 600);
        next->feed_ums = (int32_t)clamp_i64(f, 0, INT32_MAX);
    }

    bool axes = ln->has_axis[AX_X] || ln->has_axis[AX_Y] || ln->has_axis[AX_Z];

    if (ln->has_t) {
        if (axes || ln->dwell) return 24;
        if (ln->t > 1) return 38;
        act->kind = ACT_TOOL;
        act->holder = (uint8_t)ln->t;
        next->holder = (uint8_t)ln->t;
        return 0;
    }
    if (ln->dwell) {
        if (axes) return 24;
        if (!ln->has_p) return 28;
        act->kind = ACT_DWELL;
        act->dwell_ms = ln->p / 10;
        return 0;
    }
    if (!axes) {
        if (ln->has_p) return 36;
        return 0;                 /* modal changes only */
    }
    if (next->motion == 1 && next->feed_ums <= 0) return 22;

    for (int a = 0; a < N_AXES; a++) {
        int32_t t = cur->pos_um[a];
        if (ln->has_axis[a]) {
            int64_t v = to_um(ln->axis[a], next->inches);
            int64_t tt = (next->relative && !ln->g53) ? (int64_t)cur->pos_um[a] + v : v;
            if (tt > 100000000 || tt < -100000000) return 33;   /* 100 m: nonsense */
            t = (int32_t)tt;
        }
        act->target_um[a] = t;
        next->pos_um[a] = t;
    }
    act->kind = ACT_MOVE;
    act->feed_ums = next->motion == 0 ? 0 : next->feed_ums;
    return 0;
}

static int put(char *buf, int n, int max, const char *s)
{
    while (*s && n < max - 1) buf[n++] = *s++;
    buf[n] = 0;
    return n;
}

int gc_format_state(char *buf, int max, const gc_state_t *s)
{
    char num[16];
    int n = 0;
    n = put(buf, n, max, s->motion ? "[GC:G1" : "[GC:G0");
    n = put(buf, n, max, " G54 G17 ");
    n = put(buf, n, max, s->inches ? "G20 " : "G21 ");
    n = put(buf, n, max, s->relative ? "G91 " : "G90 ");
    n = put(buf, n, max, "G94 M5 M9 T");
    fmt_fixed(num, s->holder, 0);
    n = put(buf, n, max, num);
    n = put(buf, n, max, " F");
    /* um/s back to mm/min (or in/min), no decimals, as GRBL prints it */
    int64_t f = s->inches ? div_round_i64((int64_t)s->feed_ums * 60, 25400) : div_round_i64((int64_t)s->feed_ums * 60, 1000);
    fmt_fixed(num, (int32_t)f, 0);
    n = put(buf, n, max, num);
    n = put(buf, n, max, " S0]");
    return n;
}
