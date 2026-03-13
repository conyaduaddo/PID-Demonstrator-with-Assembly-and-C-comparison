#ifndef PWM_H
#define PWM_H
#include "main.h"

void PWM_Start(TIM_HandleTypeDef* htim);
void PWM_SetPulse(TIM_HandleTypeDef* htim, uint16_t pulse);
void PWM_SetFromAngle(TIM_HandleTypeDef* htim, float angle);

//ASM fast path gives a direct CCR3 write 
void PWM_SetPulse_asm(TIM_HandleTypeDef* htim, uint16_t pulse);

float convert_Poti_to_Angle(uint16_t Input_Poti, int16_t min_Pot_Value, int16_t max_Pot_Value);
#endif
