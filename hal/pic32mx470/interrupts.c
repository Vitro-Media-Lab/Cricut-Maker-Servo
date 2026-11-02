/*
 * Interrupt vectors. Replaces CutcutGo's config/cutcutgo/interrupts.c, which
 * routed the change-notification vector to its own motor and button code.
 * USB stays where Harmony and CutcutGo put it (priority 4). The encoder and
 * control-loop vectors are in hal_pic32.c (priorities 7 and 5).
 */
#include "configuration.h"
#include "interrupts.h"
#include "definitions.h"

void DRV_USBFS_USB_Handler(void);

void __ISR(_USB_1_VECTOR, ipl4SOFT) USB_FS_Handler(void)
{
    DRV_USBFS_USB_Handler();
}
