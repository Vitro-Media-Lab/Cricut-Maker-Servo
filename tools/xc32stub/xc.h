/*
 * A stand-in for XC32's <xc.h>, declaring only the special function
 * registers, bit fields, masks and builtins that hal/pic32mx470/hal_pic32.c
 * and exceptions.c use, so `make checkhal` can compile them with clang for
 * MIPS. It checks the C, not the register names or bit positions: those come
 * from the real device headers when built with XC32. Mask values follow the
 * PIC32MX470 data sheet (DS60001185G) but nothing depends on them here.
 */
#ifndef XC32STUB_XC_H
#define XC32STUB_XC_H
#include <stdint.h>

#define SFR(n) extern volatile uint32_t n
SFR(RPD0R); SFR(RPD1R); SFR(RPD2R); SFR(RPD3R); SFR(RPD5R); SFR(RPD11R);
SFR(RPF1R); SFR(RPF8R); SFR(RPF12R); SFR(RPB6R);
SFR(LATBSET); SFR(LATBCLR); SFR(LATDSET); SFR(LATDCLR); SFR(LATESET); SFR(LATECLR); SFR(LATFSET); SFR(LATFCLR);
SFR(TRISBSET); SFR(TRISBCLR); SFR(TRISDSET); SFR(TRISDCLR); SFR(TRISECLR); SFR(TRISFSET); SFR(TRISFCLR); SFR(TRISGSET);
SFR(ANSELBCLR); SFR(ANSELDCLR); SFR(ANSELECLR); SFR(ANSELGCLR);
SFR(PORTB); SFR(PORTD); SFR(PORTF); SFR(PORTG);
SFR(ANSELA); SFR(LATACLR); SFR(TRISASET); SFR(TRISACLR); SFR(PORTA); SFR(CNPUASET); SFR(CNPUACLR);
SFR(CNPDGSET); SFR(CNPUGCLR); SFR(CNENG); SFR(CNPUBCLR); SFR(CNPUDCLR); SFR(CNPUFCLR);
SFR(OC1CON); SFR(OC2CON); SFR(OC3CON); SFR(OC4CON); SFR(OC5CON);
SFR(OC1R); SFR(OC2R); SFR(OC3R); SFR(OC4R); SFR(OC5R);
SFR(OC1RS); SFR(OC2RS); SFR(OC3RS); SFR(OC4RS); SFR(OC5RS);
SFR(T1CON); SFR(TMR1); SFR(PR1); SFR(T2CON); SFR(TMR2); SFR(PR2);
SFR(IFS0CLR); SFR(IFS1CLR); SFR(IEC0); SFR(IEC0SET); SFR(IEC0CLR); SFR(IEC1SET); SFR(IEC1CLR);
SFR(NVMCON); SFR(NVMCONSET); SFR(NVMCONCLR); SFR(NVMKEY); SFR(NVMADDR); SFR(NVMDATA);
SFR(SYSKEY); SFR(RSWRSTSET); SFR(RSWRST);

typedef struct { uint32_t OCM:3; uint32_t OCTSEL:1; uint32_t OCFLT:1; uint32_t OC32:1; uint32_t :7; uint32_t SIDL:1; uint32_t :1; uint32_t ON:1; } __OCxCONbits_t;
extern volatile __OCxCONbits_t OC1CONbits, OC2CONbits, OC3CONbits, OC4CONbits, OC5CONbits;
typedef struct { uint32_t :1; uint32_t TCS:1; uint32_t TSYNC:1; uint32_t :1; uint32_t TCKPS:2; uint32_t :1; uint32_t TGATE:1; uint32_t :7; uint32_t TON:1; } __TxCONbits_t;
extern volatile __TxCONbits_t T1CONbits, T2CONbits;
typedef struct { uint32_t T1IS:2; uint32_t T1IP:3; uint32_t :27; } __IPC1bits_t;
extern volatile __IPC1bits_t IPC1bits;
typedef struct { uint32_t :8; uint32_t CNIS:2; uint32_t CNIP:3; uint32_t :19; } __IPC8bits_t;
extern volatile __IPC8bits_t IPC8bits;
typedef struct { uint32_t :15; uint32_t ON:1; uint32_t :16; } __CNCONxbits_t;
extern volatile __CNCONxbits_t CNCONGbits;

#define _IFS0_T1IF_MASK   0x00000010u
#define _IEC0_T1IE_MASK   0x00000010u
#define _IFS1_CNGIF_MASK  0x00040000u
#define _IEC1_CNGIE_MASK  0x00040000u
#define _IEC1_CNBIE_MASK  0x00002000u
#define _IEC1_CNDIE_MASK  0x00008000u
#define _IEC1_CNFIE_MASK  0x00020000u
#define _NVMCON_WR_MASK     0x00008000u
#define _NVMCON_WREN_MASK   0x00004000u
#define _NVMCON_WRERR_MASK  0x00002000u
#define _NVMCON_LVDERR_MASK 0x00001000u

#define _TIMER_1_VECTOR 4
#define _CHANGE_NOTICE_VECTOR 33

static inline uint32_t __builtin_disable_interrupts(void) { return 1; }
static inline void __builtin_enable_interrupts(void) {}
static inline uint32_t _CP0_GET_CAUSE(void) { return 0; }
static inline uint32_t _CP0_GET_EPC(void) { return 0; }
static inline uint32_t _CP0_GET_COUNT(void) { return 0; }
#endif
