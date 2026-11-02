#include "plant.h"
#include "../core/encoder.h"
#include "../core/config.h"
#include <math.h>
#include <string.h>

static const uint8_t AB[4] = {0, 1, 3, 2};

void plant_default(plant_t *p)
{
    memset(p, 0, sizeof *p);
    p->dt = 20e-6;
    /* X: carriage on a belt. Power-on 60 mm right of its left stop. */
    p->ax[0].c = (plant_cfg_t){ 94.08, 300, 0.040, 0.06, 0.02, 0.15, -60, 290, 0, +1, +1, 0, 0, 0, 0 };
    /* Y: mat under the rollers. No stops. */
    p->ax[1].c = (plant_cfg_t){ 233.12, 150, 0.060, 0.10, 0.03, 0.08, -1e9, 1e9, 0, -1, -1, 1, 0, 0, 0 };
    /* Z holder A: top stop 3 mm above power-on, so Z0 after homing is 2 mm above it;
       the paper 5 mm below power-on (Z-7 after homing): a pen at Z-8.5 presses 1.5 mm. */
    p->ax[2].c = (plant_cfg_t){ 89.28, 250, 0.020, 0.08, 0.02, 0.10, -5.0, 3.0, 0, -1, +1, 3, 0, 0, 0 };
    /* Z holder B: top 3 mm above power-on, the material 6.5 mm below (Z-8.5). */
    p->ax[3].c = (plant_cfg_t){ 346.08, 85, 0.020, 0.08, 0.02, 0.10, -6.5, 3.0, 0, +1, -1, 4, 0, 0, 0 };
    /* Accessory gear (not servoed): free. */
    p->ax[4].c = (plant_cfg_t){ 100.0, 200, 0.020, 0.10, 0.02, 0.0, -1e9, 1e9, 0, +1, +1, 2, 0, 0, 0 };
}

void plant_attach(plant_t *p)
{
    for (int i = 0; i < PLANT_CH; i++) {
        plant_axis_t *a = &p->ax[i];
        a->count = (int32_t)floor(a->c.enc_sign * a->xm * a->c.cpm);
        a->emitted = a->count;
        enc_init(&g_enc[a->c.channel], AB[a->count & 3]);
    }
}

static void axis_step(plant_axis_t *a, double dt, int32_t duty, bool en, bool sample_only)
{
    const plant_cfg_t *c = &a->c;
    double m = c->tau / c->v0;
    double u = en ? (double)duty / DUTY_FULL * c->fwd_sign : 0.0;
    double f = en ? u - a->vm / c->v0 : 0.0;
    f -= c->viscous * a->vm / c->v0;
    /* a spring on the load acts whether or not the motor is driven (through the gears, at the motor) */
    if (c->spring_k > 0 && (a->xl - c->spring_from) * c->spring_dir > 0) f -= c->spring_k * (a->xl - c->spring_from);

    if (fabs(a->vm) < 1e-6) {
        if (fabs(f) <= c->coulomb) { a->vm = 0; f = 0; }
        else f -= c->coulomb * (f > 0 ? 1 : -1);
    } else {
        double fc = c->coulomb * (a->vm > 0 ? 1 : -1);
        double v1 = a->vm + (f - fc) / m * dt;
        if ((a->vm > 0 && v1 < 0) || (a->vm < 0 && v1 > 0)) { a->vm = 0; f = 0; }
        else f -= fc;
    }
    a->vm += f / m * dt;
    a->xm += a->vm * dt;

    /* backlash: the roller follows the motor through a dead band */
    double half = c->backlash / 2, xr0 = a->xr;
    if (a->xm - a->xr > half) a->xr = a->xm - half;
    if (a->xr - a->xm > half) a->xr = a->xm + half;
    a->xl += (1.0 - c->slip) * (a->xr - xr0);

    /* hard stops on the load push back through the gears to the motor */
    a->at_stop = false;
    if (a->xl > c->stop_hi) {
        double over = a->xl - c->stop_hi;
        a->xl = c->stop_hi; a->xr -= over;
        if (a->xm > a->xr + half) { a->xm = a->xr + half; if (a->vm > 0) a->vm = 0; }
        a->at_stop = true;
    }
    if (a->xl < c->stop_lo) {
        double over = c->stop_lo - a->xl;
        a->xl = c->stop_lo; a->xr += over;
        if (a->xm < a->xr - half) { a->xm = a->xr - half; if (a->vm < 0) a->vm = 0; }
        a->at_stop = true;
    }

    /* encoder edges to the decoder */
    a->count = (int32_t)floor(c->enc_sign * a->xm * c->cpm);
    enc_t *e = &g_enc[c->channel];
    if (sample_only) {
        if (a->emitted != a->count) { a->emitted = a->count; enc_update(e, AB[a->emitted & 3]); }
    } else {
        while (a->emitted != a->count) {
            a->emitted += a->count > a->emitted ? 1 : -1;
            enc_update(e, AB[a->emitted & 3]);
        }
    }
}

void plant_step(plant_t *p, const int32_t duty[PLANT_CH], const bool enabled[PLANT_CH])
{
    for (int i = 0; i < PLANT_CH; i++) axis_step(&p->ax[i], p->dt, duty[i], enabled[i], p->sample_only);
}
