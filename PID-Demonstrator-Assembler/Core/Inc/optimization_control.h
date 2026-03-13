#ifndef OPTIMIZATION_CONTROL_H
#define OPTIMIZATION_CONTROL_H

#include <stdbool.h>
#include <stdint.h>

/* ---- NOINLINE macro ---- */
#if defined(__GNUC__) || defined(__clang__)
  #define NOINLINE __attribute__((noinline))
#else
  #define NOINLINE __declspec(noinline)
#endif
// Global feature flags (defined in optimization_control.c) 
extern volatile bool useAssemblyPID;
extern volatile bool useAssemblyPWM;
extern volatile bool useAssemblyADC;
extern volatile bool useAssemblyTIMER;

// Bundle toggles 
void setAllASM(void);
void setAllC(void);

//* Fair read: one function call in both modes, each doing ONE MMIO read */
NOINLINE uint32_t dwt_read_fair(void);

// Status banners / test hooks 
void sendModeBanner(void);
void sendResetMarkers(void);

// ADC path “priming” used when switching between C and ASM 
void primeADC(void);

#endif /* OPTIMIZATION_CONTROL_H */
