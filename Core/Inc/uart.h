#ifndef UART_H
#define UART_H

#include "stm32f1xx_hal.h"
#include <stddef.h>

#ifdef __cplusplus
extern "C" {
#endif

// Text/CSV transmit helpers 
void sendUART(char* text);
void sendFloatsAsCSV(float* values, int numValues, int afterpoint);

#ifdef __cplusplus
}
#endif

#endif /* UART_H */
