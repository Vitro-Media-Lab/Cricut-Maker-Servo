/* Stand-in for XC32's <sys/attribs.h>: __ISR(vector, priority) becomes nothing. */
#ifndef XC32STUB_ATTRIBS_H
#define XC32STUB_ATTRIBS_H
#define __ISR(v, ipl)
#endif
