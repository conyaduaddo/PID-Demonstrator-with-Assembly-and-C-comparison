/*
 * adc.h
 * Header for ADC helper and moving-average (rolling-sum) functions.
 */
#ifndef ADC_H_
#define ADC_H_

#include "main.h"
#include <stdbool.h>
#include <stdint.h>

/* This header declares the neutral dispatcher, which switches between C and ASM
   based on the global feature flag controlled elsewhere. That flag is declared
   volatile in optimization_control.h, so keep the same type here. */
#ifdef __cplusplus
extern "C" {
#endif

/* Feature toggle comes from optimization_control.* */
extern volatile bool useAssemblyADC;

/* --- C implementations (reference) --- */
void  readADC_c(ADC_HandleTypeDef* hadc, uint32_t* pData, uint32_t Length, volatile bool* isFinished);

/* Rolling-sum moving average (C). Note the running-sum pointer. */
float moving_average_rolling_c(uint16_t* arrayMW, int16_t newValue,
                               int* index, int arrayLength, uint32_t* pRunningSum,
                               int16_t min, int16_t max);

/* --- ASM implementations (optimized) --- */
void  readADC(ADC_HandleTypeDef* hadc, uint32_t* pData, uint32_t Length, volatile bool* isFinished);

/* Rolling-sum moving average (ASM) — same signature for apples-to-apples. */
float moving_average_rolling(uint16_t* arrayMW, int16_t newValue,
                             int* index, int arrayLength, uint32_t* pRunningSum,
                             int16_t min, int16_t max);

/* --- Neutral dispatcher: call *this* from main.c --- */
static inline float moving_average_rolling_neutral(uint16_t* arrayMW, int16_t newValue,
                                                   int* index, int arrayLength, uint32_t* pRunningSum,
                                                   int16_t min, int16_t max)
{
    return useAssemblyADC
         ? moving_average_rolling(arrayMW, newValue, index, arrayLength, pRunningSum, min, max)   /* ASM */
         : moving_average_rolling_c(arrayMW, newValue, index, arrayLength, pRunningSum, min, max);/* C   */
}

#ifdef __cplusplus
}
#endif

#endif /* ADC_H_ */
