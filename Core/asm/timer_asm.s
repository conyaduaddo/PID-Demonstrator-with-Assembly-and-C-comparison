/* Timer (DWT CYCCNT) ASM helpers for Cortex-M3 (STM32F1)
   Exports:
     void     dwt_enable_asm(void);
     void     dwt_disable_asm(void);
     void     dwt_reset_asm(void);
     uint32_t dwt_read_asm(void);        // lazy enable like C (keeps safety checks)
     uint32_t dwt_read_asm_fast(void);   // FAST steady-state read (assumes DWT enabled)
*/

    .syntax unified
    .cpu cortex-m3
    .thumb
    .align 2

/* MMIO addresses and bits */
    .equ DEMCR,       0xE000EDFC     /* CoreDebug->DEMCR */
    .equ TRCENA_BIT,  0x01000000     /* bit 24 */
    .equ DWT_CTRL,    0xE0001000
    .equ DWT_CYCCNT,  0xE0001004

/* -------------------- enable -------------------- */
    .global dwt_enable_asm
    .type   dwt_enable_asm, %function
    .thumb_func
dwt_enable_asm:
    /* DEMCR |= TRCENA */
    LDR   r0, =DEMCR
    LDR   r1, [r0]
    LDR   r2, =TRCENA_BIT
    ORR   r1, r1, r2
    STR   r1, [r0]
    ISB

    /* DWT->CYCCNT = 0; DWT->CTRL |= 1 */
    LDR   r0, =DWT_CYCCNT
    MOVS  r1, #0
    STR   r1, [r0]

    LDR   r0, =DWT_CTRL
    LDR   r1, [r0]
    ORR   r1, r1, #1
    STR   r1, [r0]
    ISB
    BX    lr

/* -------------------- disable -------------------- */
    .global dwt_disable_asm
    .type   dwt_disable_asm, %function
    .thumb_func
dwt_disable_asm:
    /* DWT->CTRL &= ~1 */
    LDR   r0, =DWT_CTRL
    LDR   r1, [r0]
    BIC   r1, r1, #1
    STR   r1, [r0]
    BX    lr

/* -------------------- reset -------------------- */
    .global dwt_reset_asm
    .type   dwt_reset_asm, %function
    .thumb_func
dwt_reset_asm:
    LDR   r0, =DWT_CYCCNT
    MOVS  r1, #0
    STR   r1, [r0]
    BX    lr

/* --------------- read (lazy enable like C) --------------- */
    .global dwt_read_asm
    .type   dwt_read_asm, %function
    .thumb_func
dwt_read_asm:
    /* If TRCENA is clear, set TRCENA and enable CYCCNT (no zeroing) */
    LDR   r1, =DEMCR
    LDR   r0, [r1]
    LDR   r2, =TRCENA_BIT
    TST   r0, r2
    BNE   1f
    ORR   r0, r0, r2
    STR   r0, [r1]
    ISB

    LDR   r1, =DWT_CTRL
    LDR   r0, [r1]
    ORR   r0, r0, #1
    STR   r0, [r1]
    ISB
1:
    LDR   r0, =DWT_CYCCNT
    LDR   r0, [r0]
    BX    lr

/* ----------- FAST read (already enabled) ----------- */
    .global dwt_read_asm_fast
    .type   dwt_read_asm_fast, %function
    .thumb_func
dwt_read_asm_fast:
    LDR   r0, =DWT_CYCCNT
    LDR   r0, [r0]
    BX    lr
