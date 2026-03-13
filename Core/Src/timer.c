#include "timer.h"
#include "optimization_control.h"   // extern volatile bool useAssemblyTIMER;
#include "stm32f1xx_hal.h"
#include "core_cm3.h"

#if defined(__GNUC__) || defined(__clang__)
  #define NOINLINE __attribute__((noinline))
#else
  #define NOINLINE
#endif

extern volatile bool useAssemblyTIMER;

/* Start timestamp and cached clock */
static volatile uint32_t t0 = 0;
static volatile uint32_t clk_cached_hz = 0;

/* =================== C reference =================== */
NOINLINE void dwt_enable_c(void) {
  CoreDebug->DEMCR |= CoreDebug_DEMCR_TRCENA_Msk;
  __DSB(); __ISB();
  DWT->CYCCNT = 0;
  DWT->CTRL  |= DWT_CTRL_CYCCNTENA_Msk;
  __DSB(); __ISB();
}

NOINLINE void dwt_disable_c(void) {
  DWT->CTRL &= ~DWT_CTRL_CYCCNTENA_Msk;
  __DSB(); __ISB();
}

NOINLINE void dwt_reset_c(void) {
  DWT->CYCCNT = 0;
  __DSB(); __ISB();
}

/* Lazy-enable read (kept for general API) */
NOINLINE uint32_t dwt_read_c(void){
  if ((CoreDebug->DEMCR & CoreDebug_DEMCR_TRCENA_Msk)==0) {
    CoreDebug->DEMCR |= CoreDebug_DEMCR_TRCENA_Msk; __DSB(); __ISB();
    DWT->CTRL |= DWT_CTRL_CYCCNTENA_Msk;            __DSB(); __ISB();
  }
  return DWT->CYCCNT;
}

/* FAST read: exactly one MMIO load (for fair bench) */
NOINLINE uint32_t dwt_read_c_fast(void) {
  return DWT->CYCCNT;
}

/* =================== Internal dispatch =================== */
static inline uint32_t dwt_read_dispatch(void) {
  return useAssemblyTIMER ? dwt_read_asm() : dwt_read_c();
}
static inline void dwt_enable_dispatch(void) {
  if (useAssemblyTIMER) dwt_enable_asm(); else dwt_enable_c();
}
static inline void dwt_disable_dispatch(void) {
  if (useAssemblyTIMER) dwt_disable_asm(); else dwt_disable_c();
}
static inline void dwt_reset_dispatch(void) {
  if (useAssemblyTIMER) dwt_reset_asm(); else dwt_reset_c();
}


/* =================== Public wrappers =================== */
void dwt_enable(void)  { dwt_enable_dispatch();  }
void dwt_disable(void) { dwt_disable_dispatch(); }
void dwt_reset(void)   { dwt_reset_dispatch();   }
uint32_t dwt_read(void){ return dwt_read_dispatch(); }

/* =================== Timer API =================== */
bool timer_init(void) {
  dwt_enable_dispatch();

  /* verify CYCCNT increments */
  uint32_t a = dwt_read_dispatch();
  for (volatile int i = 0; i < 64; ++i) __NOP();
  uint32_t b = dwt_read_dispatch();

  SystemCoreClockUpdate();
  clk_cached_hz = SystemCoreClock;

  t0 = dwt_read_dispatch();

  return (b != a);
}

void timer_rebase(void) {
  SystemCoreClockUpdate();
  clk_cached_hz = SystemCoreClock;
  dwt_reset_dispatch();
  t0 = dwt_read_dispatch();
}

void timer_start(void) {
  t0 = dwt_read_dispatch();
}

uint32_t timer_elapsed_cycles(void) {
  uint32_t now = dwt_read_dispatch();
  return (now - t0);
}

uint32_t timer_elapsed_us(void) {
  const uint32_t cyc = timer_elapsed_cycles();
  const uint32_t hz  = clk_cached_hz ? clk_cached_hz : SystemCoreClock;
  return (uint32_t)((uint64_t)cyc * 1000000ULL / (uint64_t)hz);
}
