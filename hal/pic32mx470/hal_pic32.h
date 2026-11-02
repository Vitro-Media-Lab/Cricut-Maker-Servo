#ifndef VC_HAL_PIC32_H
#define VC_HAL_PIC32_H

/* Peripherals, encoders, the core (vc_init) and the control timer. From APP_Initialize. */
void hal_init(void);
/* Every bridge input low: motors coast. Safe from an exception handler. */
void hal_motors_safe(void);

#endif
