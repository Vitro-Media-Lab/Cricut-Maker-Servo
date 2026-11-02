/*
 * Entry point, as Harmony and CutcutGo have it: SYS_Initialize (clock, cache,
 * GPIO, USB stack, APP_Initialize, interrupt controller), then SYS_Tasks for
 * ever (USB device tasks, APP_Tasks). Nothing in the loop ever waits.
 */
#include <stddef.h>
#include <stdbool.h>
#include <stdlib.h>
#include "definitions.h"

int main(void)
{
    SYS_Initialize(NULL);
    while (true) SYS_Tasks();
    return EXIT_FAILURE;
}
