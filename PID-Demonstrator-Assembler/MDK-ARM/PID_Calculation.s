/* PID core (Cortex-M3, Thumb, armclang unified syntax)
 * Matches pid.h:
 *   int32_t CalculateP(int32_t Kp, int32_t fError);
 *   int32_t CalculateI(int32_t fError, int32_t dt, int32_t Ki, int32_t *integral);
 *   int32_t AntiWindup(int32_t i, int32_t max, int32_t min);
 *   int32_t CalculateD(int32_t fError, int32_t fLastError, int32_t dt, int32_t Kd);
 *
 * Fixed-point expectations:
 *   - Kp, Ki, Kd scaled by 100
 *   - fError, fLastError scaled by 100
 *   - dt scaled by 100 (seconds * 100)
 *   - I-term returns integral*Ki (scale 1,000,000);  clamp & /1e6 in C
 */

    .syntax unified
    .cpu cortex-m3
    .thumb

/* -------------------------------------------------------------------------- */
/* int32_t CalculateP(int32_t Kp, int32_t fError) */
/* r0=Kp, r1=fError -> r0=Kp*fError */
    .global CalculateP
    .thumb_func
CalculateP:
    mul     r0, r0, r1
    bx      lr

/* -------------------------------------------------------------------------- */
/* int32_t CalculateI(int32_t fError, int32_t dt, int32_t Ki, int32_t *integral)
 * r0=fError, r1=dt, r2=Ki, r3=&integral
 * integral += fError*dt; return integral*Ki
 */
    .global CalculateI
    .thumb_func
CalculateI:
    push    {r4,lr}
    mul     r4, r0, r1        /* r4 = fError*dt (scale 10,000) */
    ldr     r0, [r3]          /* r0 = *integral */
    add     r0, r0, r4        /* r0 = integral + fError*dt */
    str     r0, [r3]          /* *integral = r0 */
    mul     r0, r0, r2        /* r0 = integral * Ki (scale 1,000,000) */
    pop     {r4,lr}
    bx      lr

/* -------------------------------------------------------------------------- */
/* int32_t AntiWindup(int32_t i, int32_t max, int32_t min)
 * r0=i, r1=max, r2=min  -> clamp to [min, max]
 */
    .global AntiWindup
    .thumb_func
AntiWindup:
    cmp     r0, r1
    bgt     1f
    cmp     r0, r2
    blt     2f
    bx      lr
1:  mov     r0, r1
    bx      lr
2:  mov     r0, r2
    bx      lr

/* -------------------------------------------------------------------------- */
/* int32_t CalculateD(int32_t fError, int32_t fLastError, int32_t dt, int32_t Kd)
 * r0=fError, r1=fLastError, r2=dt, r3=Kd
 * diff = (fError - fLastError)
 * if dt==0: return 0
 * d = (diff / dt) * Kd   [uses SDIV, Cortex-M3 has it]
 */
    .global CalculateD
    .thumb_func
CalculateD:
    push    {r4,lr}
    subs    r4, r0, r1        /* r4 = fError - fLastError (scale 100) */
    cmp     r2, #0
    beq     3f                /* dt==0 -> return 0 */
    sdiv    r0, r4, r2        /* r0 = (diff / dt) (scale cancels to ~1) */
    mul     r0, r0, r3        /* r0 *= Kd (scale 100) */
    pop     {r4,lr}
    bx      lr
3:  movs    r0, #0
    pop     {r4,lr}
    bx      lr
