#pragma once
#include <stdint.h>
#include <stdbool.h>

#ifdef __cplusplus
extern "C" {
#endif

//Basic bring-up (init SSD1306 and draw a tiny banner)
void OLED_UI_Init(void);

//Manual start of the 15s C + 15s ASM run (I also auto-start this when RUN is entered)
void OLED_UI_StartABTest(void);

//Tell the UI whether we’re in RUN (plots + A/B) or TUNING (K knobs + bars)
void OLED_UI_SetRunMode(bool is_running);

//Pause OLED drawing while the Python live plot is active (saves I2C time)
void OLED_UI_SetSuspended(bool suspend);

// push one sample from the main loop (I just cache the latest and do the rest at ~10 Hz)
void OLED_UI_PushRT(float soll_deg, float ist_deg,
                    float cycle_us, float power_mW, float err_deg,
                    float kp, float ki, float kd);

//Periodic UI task (call roughly at 10 Hz; I gate it internally on HAL_GetTick)
void OLED_UI_Task_10Hz(void);

#ifdef __cplusplus
}
#endif
