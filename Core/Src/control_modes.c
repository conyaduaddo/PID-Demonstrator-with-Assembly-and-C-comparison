#include "control_modes.h"
#include <math.h>

/* Config */
#ifndef CM_NEUTRAL_DEG
#define CM_NEUTRAL_DEG  0.0f
#endif

#ifndef CM_STEP_ARM_HOLD_MS
#define CM_STEP_ARM_HOLD_MS  300u  /* wait this after reset before issuing step */
#endif

#ifndef CM_STEP_LATCH_MS
#define CM_STEP_LATCH_MS  15000u   /* hold 150° for this long after firing */
#endif

static uint32_t g_step_hold_until_ms = 0;
static volatile bool  g_mcu_only = false;
static volatile bool  g_step_armed = false;
static float          g_step_target_deg = 150.0f;

/* When we see just_reset_zero=true, we start a short arm-hold window and then do the step once */
static uint32_t       g_step_ready_after_ms = 0;
static bool           g_step_done = false;

void control_modes_init(void){
    g_mcu_only = false;
    g_step_armed = false;
    g_step_target_deg = 150.0f;
    g_step_ready_after_ms = 0;
    g_step_done = false;
	g_step_hold_until_ms = 0; 
}

void control_modes_set_mcu_only(bool on){ g_mcu_only = on; }
bool control_modes_mcu_only(void){ return g_mcu_only; }

void control_modes_arm_step(float target_deg){
    if (target_deg < 0.0f) target_deg = 0.0f;
    if (target_deg > 180.0f) target_deg = 180.0f;
    g_step_target_deg = target_deg;
    g_step_armed = true;
    g_step_done  = false;
	
    /* we’ll set g_step_ready_after_ms when we are told a neutral reset just occurred */
}

void control_modes_disarm_step(void){
    g_step_armed = false;
    g_step_done  = false;
    g_step_ready_after_ms = 0;
		g_step_hold_until_ms = 0;   
}

bool control_modes_step_armed(void){ return g_step_armed && !g_step_done; }

/* Helper: on the tick *immediately after* a neutral reset, start the short wait window. */
static inline void cm_note_reset(uint32_t now_ms){
    g_step_ready_after_ms = now_ms + (uint32_t)CM_STEP_ARM_HOLD_MS;
    g_step_done = false;
		g_step_hold_until_ms = 0;
}

/* Core policy */
float control_modes_command(float pot_deg, bool in_run, uint32_t now_ms, bool just_reset_zero)
{
    if (just_reset_zero) {
        cm_note_reset(now_ms);
    }

    if (!in_run) return pot_deg;
    if (g_mcu_only) return CM_NEUTRAL_DEG;

    /* If a previous step is currently being held, keep returning target */
    if (g_step_hold_until_ms != 0u) {
        if ((int32_t)(now_ms - g_step_hold_until_ms) < 0) {
            return g_step_target_deg;           // still in the hold window
        } else {
            g_step_hold_until_ms = 0;           // hold over ? back to normal
            g_step_armed = false;               // fully consume the step
            g_step_done  = true;
        }
    }

    /* Ready to fire? */
    if (g_step_armed && !g_step_done) {
        if (g_step_ready_after_ms != 0u &&
            (int32_t)(now_ms - g_step_ready_after_ms) >= 0) {
            g_step_done = true;                         // consume the arm
            g_step_hold_until_ms = now_ms + (uint32_t)CM_STEP_LATCH_MS; // NEW
            return g_step_target_deg;                   // start hold at 150°
        }
        return CM_NEUTRAL_DEG;  // waiting window ? hold neutral
    }

    return pot_deg;  // normal operation
}

float control_modes_neutral_deg(void) { return CM_NEUTRAL_DEG; }