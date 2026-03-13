    .syntax unified
    .cpu cortex-m3
    .thumb

    .global readADC
    .type   readADC, %function

    /* New official ASM name + legacy alias */
    .global moving_average_rolling
    .type   moving_average_rolling, %function
    .global calcMovingAverage
    .type   calcMovingAverage, %function

    /* C/ABI helpers */
    .extern ADC_Start_DMA_c
    .extern HAL_ADC_Stop_DMA
    .extern __aeabi_uidiv
    .extern __aeabi_ui2f

    .text

/* ------------------------------------------------------------------------- */
/* void readADC(ADC_HandleTypeDef* hadc, uint32_t* pData, uint32_t Length,
 *              volatile bool* isFinished);
 * r0=hadc, r1=pData, r2=Length, r3=isFinished
 */
    /* r0 = hadc, r1 = pData, r2 = Length, r3 = isFinished */
.thumb_func
readADC:
    push    {r4,r5,lr}
    mov     r4, r3              /* r4 = isFinished* */
    mov     r5, r0              /* r5 = hadc */

    /* *isFinished = 0 */
    movs    r3, #0
    strb    r3, [r4]

    /* Stop+Start DMA via C helper to keep HAL semantics identical */
    bl      ADC_Start_DMA_c

1:  ldrb    r0, [r4]            /* poll flag (volatile) */
    cbz     r0, 2f
    b       3f
2:  wfi                          /* <— sleep instead of hot spin */
    b       1b

3:  mov     r0, r5
    bl      HAL_ADC_Stop_DMA
    pop     {r4,r5,lr}
    bx      lr


/* ------------------------------------------------------------------------- */
/* float moving_average_rolling(uint16_t* arrayMW, int16_t newValue, int* index,
 *                              int arrayLength, uint32_t* pRunningSum,
 *                              int16_t min, int16_t max)
 *
 * r0=array, r1=newValue, r2=index*, r3=len
 * [sp,#0] = pRunningSum (uint32_t*)
 * [sp,#4] = min (int16_t promoted to int)
 * [sp,#8] = max (int16_t promoted to int)
 */
    .thumb_func
moving_average_rolling:
calcMovingAverage:              /* legacy alias shares the same entry */
    push    {r4-r7,lr}

    /* Load stack args first (order matters) */
    ldr     r12, [sp, #20]      /* r12 = pRunningSum */
    ldr     r4,  [sp, #24]      /* r4  = min */
    ldr     r5,  [sp, #28]      /* r5  = max */

    /* Load idx and len */
    ldr     r6, [r2]            /* r6 = idx */
    mov     r7, r3              /* r7 = len */

    /* Validate idx; cold path reseeds (recompute sum from buffer, place new at idx=0) */
    cmp     r6, #0
    blt     .Lreseed
    cmp     r6, r7
    bhs     .Lreseed

    /* ---- Hot path: O(1) rolling update using *pRunningSum ---- */
    ldr     r3, [r12]                           /* r3 = running_sum */
    ldrh    lr, [r0, r6, lsl #1]                /* old = array[idx] */
    subs    r3, r3, lr

    uxth    r1, r1
    strh    r1, [r0, r6, lsl #1]                /* array[idx] = new */

    adds    r3, r3, r1
    str     r3, [r12]                           /* *pRunningSum = new sum */

    /* idx++ with wrap */
    adds    r6, r6, #1
    cmp     r6, r7
    it      cs
    movcs   r6, #0
    str     r6, [r2]

    b       .Lavg_and_return

/* ---- Cold start / re-seed: compute sum once, set idx=0, write new at idx ---- */
.Lreseed:
    movs    r3,  #0                              /* r3 = sum */
    movs    lr,  #0                              /* lr = k */
.Lsum_loop:
    cmp     lr, r7
    bhs     .Lsum_done
    ldrh    r1, [r0, lr, lsl #1]
    adds    r3, r3, r1
    adds    lr, lr, #1
    b       .Lsum_loop
.Lsum_done:
    /* place new at buf[0], adjust sum accordingly, idx=0 */
    uxth    r1, r1              /* keep r1 as newValue (16-bit) */
    ldrh    r6, [r0]            /* old @ 0 */
    subs    r3, r3, r6
    strh    r1, [r0]            /* buf[0] = new */
    adds    r3, r3, r1
    str     r3, [r12]           /* *pRunningSum = sum */
    movs    r6, #0
    str     r6, [r2]            /* *index = 0 */

.Lavg_and_return:
    /* avg = (*pRunningSum) / len (guard len==0) */
    cmp     r7, #0
    beq     .Lavg_zero

    /* r3 currently has sum in hot path; reload from *pRunningSum to be safe */
    ldr     r0, [r12]           /* r0 = sum */
    mov     r1, r7              /* r1 = len */
    bl      __aeabi_uidiv       /* r0 = sum / len */
    b       .Lclamp

.Lavg_zero:
    movs    r0, #0

/* Clamp to [min,max] and convert to float */
.Lclamp:
    cmp     r0, r4
    bge     1f
    mov     r0, r4
    b       2f
1:
    cmp     r0, r5
    ble     2f
    mov     r0, r5
2:
    bl      __aeabi_ui2f

    pop     {r4-r7,lr}
    bx      lr
