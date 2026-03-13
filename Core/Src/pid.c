#include "pid.h"
#include "optimization_control.h"
#include <math.h>
#include <stdint.h>

extern volatile bool useAssemblyPID;

/* ==================== Q30 reciprocal cache ==================== */
int32_t g_inv_dt_q30 = 0;

static NOINLINE int32_t inv_q30_from_dt_once(int32_t dt_int) {
  if (dt_int <= 0) return 0;
  int64_t num = (int64_t)1 << 30;                        // Q30 one
  return (int32_t)((num + dt_int/2) / dt_int);           // rounded
}

void PID_SetDtInt(int32_t dt_int) {
  g_inv_dt_q30 = inv_q30_from_dt_once(dt_int);
}

/* ==================== C FALLBACKS (NOINLINE) ==================== */
NOINLINE int32_t CalculateP_c(int32_t Kp, int32_t fError) {
  return Kp * fError;
}

NOINLINE int32_t CalculateI_c(int32_t fError, int32_t dt, int32_t Ki, int32_t *integral) {
  int32_t acc = *integral + (fError * dt);   // one load, one store
  *integral = acc;
  return acc * Ki;
}

NOINLINE int32_t AntiWindup_c(int32_t i, int32_t max, int32_t min) {
  if (i > max) return max;
  if (i < min) return min;
  return i;
}

/* Kept for completeness (not used in fair path) */
NOINLINE int32_t CalculateD_c(int32_t fError, int32_t fLastError, int32_t dt, int32_t Kd) {
  if (dt == 0) return 0;
  int32_t diff = (fError - fLastError) / dt;
  return diff * Kd;
}

/* C D with SAME math as ASM (reciprocal multiply) */
NOINLINE int32_t CalculateD_c_q30(int32_t fError, int32_t fLastError,
                                  int32_t inv_dt_q30, int32_t Kd) {
  int32_t diff = fError - fLastError;
  int64_t prod = (int64_t)diff * (int64_t)inv_dt_q30;  // 64-bit
  int32_t per_s = (int32_t)(prod >> 30);               // Q30 -> int
  return per_s * Kd;
}

/* ==================== DISPATCH (NOINLINE) ==================== */
NOINLINE int32_t PID_P(int32_t Kp, int32_t fError) {
  return useAssemblyPID ? CalculateP(Kp, fError)
                        : CalculateP_c(Kp, fError);
}

NOINLINE int32_t PID_I(int32_t fError, int32_t dt, int32_t Ki, int32_t *integral) {
  return useAssemblyPID ? CalculateI(fError, dt, Ki, integral)
                        : CalculateI_c(fError, dt, Ki, integral);
}

NOINLINE int32_t PID_AntiWindup(int32_t i, int32_t max, int32_t min) {
  return useAssemblyPID ? AntiWindup(i, max, min)
                        : AntiWindup_c(i, max, min);
}

/* Both modes use identical D math now (Q30 reciprocal), with equal call depth */
NOINLINE int32_t PID_D(int32_t fError, int32_t fLastError, int32_t dt_ignored, int32_t Kd) {
	(void)dt_ignored;  
  if (useAssemblyPID) {
    extern int32_t CalculateD(int32_t, int32_t, int32_t, int32_t);
    return CalculateD(fError, fLastError, g_inv_dt_q30, Kd);
  } else {
    return CalculateD_c_q30(fError, fLastError, g_inv_dt_q30, Kd);
  }
}

/* ==================== FLOAT HELPERS / WRAPPERS ==================== */
int32_t float_to_int(float value, int scale) { return (int32_t)(value * scale); }
float   int_to_float(int32_t value, int backscale) { return (float)value / backscale; }

float calcAmp(uint16_t iPoti, int iMaximum, int iSchwellwert) {
  if (iPoti <= iSchwellwert) return 0.0f;
  return (float)(iPoti - iSchwellwert) * iMaximum / (4050 - iSchwellwert);
}

float Calculate_P_Term(float Kp, float fError) {
  int32_t r = PID_P(float_to_int(Kp, 100), float_to_int(fError, 100));
  return int_to_float(r, 10000);
}

float Calculate_I_Term(float Ki, float fError, float dt, int32_t* integral, bool reset) {
  if (reset) *integral = 0;
  int32_t r = PID_I(float_to_int(fError, 100), float_to_int(dt, 100),
                    float_to_int(Ki, 100), integral);
  r = PID_AntiWindup(r, 1800000000, -1800000000);
  return int_to_float(r, 1000000);
}

float Calculate_D_Term(float Kd, float fError, float fLastError, float dt) {
  /* Make sure PID_SetDtInt((int32_t)(dt*100)) was called when dt changed */
  (void)dt; // ignored in fair path
  int32_t r = PID_D(float_to_int(fError,     100),
                    float_to_int(fLastError, 100),
                    0,
                    float_to_int(Kd,         100));
  return int_to_float(r, 100);
}
