#pragma once
#include <stdint.h>
#include <stdbool.h>

#ifdef __cplusplus
extern "C" {
#endif

/* Call once at boot */
void control_modes_init(void);


/* MCU-only (no motion) */
void control_modes_set_mcu_only(bool on);
bool control_modes_mcu_only(void);

/* Scripted step: arm a one-shot step to target_deg (0..180) */
void control_modes_arm_step(float target_deg);
void control_modes_disarm_step(void);
bool control_modes_step_armed(void);
bool control_modes_step_armed(void);
float control_modes_neutral_deg(void);
/* Decide command angle each tick.
   - pot_deg: angle from your potentiometer pipeline
   - in_run : RUN (true) vs TUNING (false)
   - now_ms : HAL_GetTick()
   - just_reset_zero : true for one tick right after you perform a neutral reset
Returns: the commanded angle for this sample (deg), honoring MCU-only/step. */
float control_modes_command(float pot_deg,
                            bool in_run,
                            uint32_t now_ms,
                            bool just_reset_zero);

#ifdef __cplusplus
}
#endif
