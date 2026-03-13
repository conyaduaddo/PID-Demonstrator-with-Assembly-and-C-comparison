#include "optimization_control.h"
#include "uart.h"
#include "main.h"          // HAL types/APIs (HAL_Delay, ADC handle, etc.)
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>         // for snprintf
#include <string.h>
#include "timer.h"
#if defined(__GNUC__) || defined(__clang__)
  #define NOINLINE __attribute__((noinline))
#else
  #define NOINLINE
#endif

// Define the global flags exactly once here 
volatile bool useAssemblyPID = false;
volatile bool useAssemblyPWM = false;
volatile bool useAssemblyADC = false;
volatile bool useAssemblyTIMER= false;

void setAllASM(void) {
    useAssemblyPID = true;
    useAssemblyPWM = true;
    useAssemblyADC = true;
		useAssemblyTIMER = true;
}

void setAllC(void) {
    useAssemblyPID = false;
    useAssemblyPWM = false;
    useAssemblyADC = false;
		useAssemblyTIMER = false;
}

void sendModeBanner(void) {
    char msg[64];
    
    snprintf(msg, sizeof(msg), "MODE: PID=%s PWM=%s ADC=%s TIM=%s\r\n",
             useAssemblyPID ? "ASM" : "C",
             useAssemblyPWM ? "ASM" : "C",
             useAssemblyADC ? "ASM" : "C",
						 useAssemblyTIMER ? "ASM" : "C");
    sendUART(msg);
}

// Host reset markers for apples-to-apples comparisons.
//Python listens for these to clear buffers & restart timing.
void sendResetMarkers(void) {
    sendUART("RESET: neutral\r\n");
    HAL_Delay(5);
    sendUART("RESET: start\r\n");
}

/* Fair bench read: one call in both modes, each doing one MMIO read */
NOINLINE uint32_t dwt_read_fair(void) {
  return useAssemblyTIMER ? dwt_read_asm_fast() : dwt_read_c_fast();
}

// Safely “prime” the ADC path when switching btn C and ASM.
// We stop any ongoing DMA, clear the finish flag, and leave the ADC idle.
//The next readADC/readADC_c call will start a fresh DMA transfer. 
void primeADC(void) {
    extern ADC_HandleTypeDef hadc1;
    extern volatile bool     isADCFinished;
    extern volatile uint16_t ADC_Values[6];

    __disable_irq();
    HAL_ADC_Stop_DMA(&hadc1);
    isADCFinished = false;
    __enable_irq();

    
    (void)ADC_Values; // suppress unused warning if not referenced here
}
