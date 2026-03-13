#ifndef TIMER_H
#define TIMER_H

#include <stdbool.h>
#include <stdint.h>
#include "main.h"

/* ---- NOINLINE macro ---- */
#if defined(__GNUC__) || defined(__clang__)
  #define NOINLINE __attribute__((noinline))
#else
  #define NOINLINE __declspec(noinline)
#endif

/* Public, dispatching API (unchanged) */
bool     timer_init(void);
void     timer_rebase(void);
void     timer_start(void);
uint32_t timer_elapsed_cycles(void);
uint32_t timer_elapsed_us(void);

/* Public DWT wrappers (dispatch C vs ASM via useAssemblyTIMER) */
void     dwt_enable(void);
void     dwt_disable(void);
void     dwt_reset(void);
uint32_t dwt_read(void);

/* C implementations */
void     dwt_enable_c(void);
void     dwt_disable_c(void);
void     dwt_reset_c(void);
uint32_t dwt_read_c(void);

/* Fast C read (single MMIO) */
NOINLINE uint32_t dwt_read_c_fast(void);

/* ASM implementations (timer_asm.s) */
void     dwt_enable_asm(void);
void     dwt_disable_asm(void);
void     dwt_reset_asm(void);
uint32_t dwt_read_asm(void);
/* Fast ASM read (single MMIO) */
uint32_t dwt_read_asm_fast(void);

#endif /* TIMER_H */
