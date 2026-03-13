// bench.h
#pragma once
#include "core_cm3.h"   // DWT, DEMCR
#include <stdint.h>

// Return the current core-cycle counter (DWT->CYCCNT)
static inline uint32_t bench_cycles_now(void) { return DWT->CYCCNT; }

// Optionally gate interrupts to avoid preemption during microbenchmarks
static inline uint32_t bench_begin_mask_irqs(void){
  __disable_irq();
  return bench_cycles_now();
}
static inline uint32_t bench_end_unmask_irqs(uint32_t start){
  uint32_t end = bench_cycles_now();
  __enable_irq();
  return (end - start);
}
