#ifndef PID_H
#define PID_H

#include "main.h"
#include <stdbool.h>
#include <stdint.h>

/* ---- NOINLINE macro (local, no extra header) ---- */
#if defined(__GNUC__) || defined(__clang__)
  #define NOINLINE __attribute__((noinline))
#else
  #define NOINLINE __declspec(noinline)
#endif

/* ==================== ASM ENTRY POINTS (pid_asm.s) ==================== */
extern int32_t CalculateP(int32_t Kp, int32_t fError);
extern int32_t CalculateI(int32_t fError, int32_t dt, int32_t Ki, int32_t *integral);
extern int32_t AntiWindup(int32_t i, int32_t max, int32_t min);
/* NOTE: ASM D expects inv_dt_q30 (Q30 reciprocal of dt) */
extern int32_t CalculateD(int32_t fError, int32_t fLastError, int32_t inv_dt_q30, int32_t Kd);

/* ==================== C WORKERS (pid.c) — all NOINLINE ==================== */
NOINLINE int32_t CalculateP_c (int32_t Kp, int32_t fError);
NOINLINE int32_t CalculateI_c (int32_t fError, int32_t dt, int32_t Ki, int32_t *integral);
NOINLINE int32_t AntiWindup_c (int32_t i, int32_t max, int32_t min);

/* C D using same math as ASM: ((err-last)*inv_dt_q30)>>30 * Kd */
NOINLINE int32_t CalculateD_c_q30(int32_t fError, int32_t fLastError,
                                  int32_t inv_dt_q30, int32_t Kd);

/* ==================== DISPATCH (front-end) ==================== */
/* Call ONLY these from your loop/ISR. Symmetric call depth, all NOINLINE. */
NOINLINE int32_t PID_P(int32_t Kp, int32_t fError);
NOINLINE int32_t PID_I(int32_t fError, int32_t dt, int32_t Ki, int32_t *integral);
NOINLINE int32_t PID_AntiWindup(int32_t i, int32_t max, int32_t min);
/* dt argument kept for compatibility; D uses cached reciprocal for fairness */
NOINLINE int32_t PID_D(int32_t fError, int32_t fLastError, int32_t dt, int32_t Kd);

/* ==================== DT reciprocal cache ==================== */
/* Call when dt (your integer time step) changes, e.g., on profile/clock switch. */
void PID_SetDtInt(int32_t dt_int);
/* Exposed read-only if needed for diagnostics */
extern int32_t g_inv_dt_q30;

/* ==================== FLOAT HELPERS / WRAPPERS ==================== */
int32_t float_to_int(float value, int scale);
float   int_to_float(int32_t value, int backscale);
float   calcAmp(uint16_t iPoti, int iMaximum, int iSchwellwert);

float   Calculate_P_Term(float Kp, float fError);
float   Calculate_I_Term(float Ki, float fError, float dt, int32_t* integral, bool reset);
float   Calculate_D_Term(float Kd, float fError, float fLastError, float dt);

#endif /* PID_H */
