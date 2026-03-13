#include "pwm.h"

extern TIM_HandleTypeDef htim2;


// Start the PWM timer (HAL path) 
void PWM_Start(TIM_HandleTypeDef* htim) {
    HAL_TIM_PWM_Start(htim, TIM_CHANNEL_3);
}

// Set the PWM pulse for the servo (HAL path) 
void PWM_SetPulse(TIM_HandleTypeDef* htim, uint16_t pulse) {
		 
    __HAL_TIM_SET_COMPARE(htim, TIM_CHANNEL_3, pulse);
}

// Set PWM pulse based on an angle (0-180) 
void PWM_SetFromAngle(TIM_HandleTypeDef* htim, float angle) {
		
    uint16_t pulse = (uint16_t)(1250.0f - angle * (1000.0f / 180.0f));
    PWM_SetPulse(htim, pulse);
}

// Map potentiometer ADC to angle (0–180°) using measured min/max 
float convert_Poti_to_Angle(uint16_t Input_Poti, int16_t min_Pot_Value, int16_t max_Pot_Value) {
    if (Input_Poti <= min_Pot_Value) return 0.0f;
    if (Input_Poti >= max_Pot_Value) return 180.0f;
    return ((float)(Input_Poti - min_Pot_Value) * 180.0f) / (float)(max_Pot_Value - min_Pot_Value);
}
