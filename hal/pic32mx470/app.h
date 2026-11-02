/*
 * The Harmony "application": USB CDC between the host and the core. Named
 * app.h so CutcutGo's generated configuration (definitions.h, tasks.c,
 * initialization.c) can be used unmodified: it calls APP_Initialize() and
 * APP_Tasks(). This directory must come before CutcutGo's src/ on the
 * include path so this app.h is the one found.
 */
#ifndef _APP_H
#define _APP_H

#include <stdint.h>
#include <stdbool.h>
#include <stddef.h>
#include "configuration.h"
#include "definitions.h"

void APP_Initialize(void);
void APP_Tasks(void);

#endif
