.syntax unified
.cpu cortex-m3
.thumb

/* TIM_TypeDef offset for CCR3 is 0x3C on STM32F1 (TIMx base + 0x3C) */
.equ TIM_CCR3_OFFS, 0x3C

.global PWM_SetPulse_asm
.thumb_func
/* void PWM_SetPulse_asm(TIM_HandleTypeDef* htim, uint16_t pulse) */
/* r0 = &htim, r1 = pulse */
PWM_SetPulse_asm:
    ldr     r2, [r0]                     // r2 = htim->Instance
    strh    r1, [r2, #TIM_CCR3_OFFS]     // CCR3 = pulse (halfword write)
    bx      lr
