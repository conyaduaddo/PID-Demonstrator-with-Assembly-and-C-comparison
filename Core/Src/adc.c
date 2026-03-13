#include "adc.h"
#include <stdint.h>

/* unchanged */
void ADC_Start_DMA_c(ADC_HandleTypeDef* hadc, uint32_t* pData, uint32_t Length) {
    HAL_ADC_Stop_DMA(hadc);
    HAL_ADC_Start_DMA(hadc, pData, Length);
}

/* unchanged */
void readADC_c(ADC_HandleTypeDef* hadc, uint32_t* pData, uint32_t Length, volatile bool* isFinished)
{
    *isFinished = false;
    HAL_ADC_Stop_DMA(hadc);
    HAL_ADC_Start_DMA(hadc, pData, Length);

    while (!(*isFinished)) {
        __WFI();                // <— sleep until any IRQ (DMA complete will wake us)
    }

    HAL_ADC_Stop_DMA(hadc);
}

/* O(1) rolling-sum, per-stream state via (*index, *pRunningSum) */
float moving_average_rolling_c(uint16_t* arrayMW, int16_t newValue,
                               int* index, int arrayLength, uint32_t* pRunningSum,
                               int16_t min, int16_t max)
{
    if (arrayLength <= 0) return 0.0f;

    int idx = *index;
    if (idx < 0 || idx >= arrayLength) idx = 0;

    /* update rolling sum */
    uint32_t sum = *pRunningSum;
    sum -= arrayMW[idx];
    arrayMW[idx] = (uint16_t)newValue;
    sum += arrayMW[idx];
    *pRunningSum = sum;

    /* ring index */
    idx = (idx + 1 == arrayLength) ? 0 : (idx + 1);
    *index = idx;

    /* avg (integer), clamp, convert */
    uint32_t avg = (arrayLength != 0) ? (sum / (uint32_t)arrayLength) : 0u;
    if ((int32_t)avg < (int32_t)min) avg = (uint32_t)min;
    if ((int32_t)avg > (int32_t)max) avg = (uint32_t)max;
    return (float)avg;
}
