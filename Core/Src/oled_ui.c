#include <string.h>
#include <math.h>
#include <stdio.h>
#include <stdbool.h>

#include "main.h"
#include "i2c.h"
#include "ssd1306.h"
#include "ssd1306_fonts.h"
#include "oled_ui.h"

// To enable me flip between C and ASM versions
extern void setAllC(void);
extern void setAllASM(void);
extern void sendModeBanner(void);

// Call this so the servo re-centers when we switch modes (same behavior as UART path)
extern void PID_RequestNeutralReset(void);

// pretty chill constants; 
#define UI_HZ                  10u      // screen refresh rate
#define PHASE_SECS             15u      // C and ASM window each
#define S10                    (UI_HZ * PHASE_SECS)  // 150 points per phase
#define TOP_Y                  10       // top margin for full plot
#define FULL_H                 40       // height of live plot box
#define MINI_H                 14       // mini plots height on summary
#define MISS_THRESH_US         220.0f   // loose "deadline miss" line for stats

// rolling stats for cycle time, power and RMS error (simple Welford for mean/std)
typedef struct {
  uint32_t n;
  float mean_cyc;
  float m2_cyc;
  float max_cyc;
  float pwr_sum;
  float err2_sum;
  float kp, ki, kd;
  uint32_t miss;
} stats_t;

static inline void stat_add(stats_t* s, float cyc_us, float pwr_mW, float err_deg) {
  s->n++;
  float d = cyc_us - s->mean_cyc;
  s->mean_cyc += d / (float)s->n;
  s->m2_cyc   += d * (cyc_us - s->mean_cyc);
  if (cyc_us > s->max_cyc) s->max_cyc = cyc_us;
  s->pwr_sum  += pwr_mW;
  s->err2_sum += err_deg * err_deg;
  if (cyc_us > MISS_THRESH_US) s->miss++;
}
static inline float stat_std(const stats_t* s) {
  if (s->n < 2) return 0.0f;
  return sqrtf(s->m2_cyc / (float)(s->n - 1));
}
static inline float stat_mean_power(const stats_t* s) {
  return s->n ? (s->pwr_sum / (float)s->n) : 0.0f;
}
static inline float stat_rms_err(const stats_t* s) {
  return s->n ? sqrtf(s->err2_sum / (float)s->n) : 0.0f;
}

// A/B phase machine (idle -> C -> ASM -> done)
typedef enum { PHASE_IDLE=0, PHASE_C=1, PHASE_ASM=2, PHASE_DONE=3 } phase_t;
static phase_t s_phase = PHASE_IDLE;
static uint16_t s_tick_in_phase  = 0;      // how many points we’ve buffered
static uint32_t s_run_ms_in_phase = 0;     // counts only in RUN mode

// I keep separate blocks for stats and traces for each phase
static stats_t s_statC = {0}, s_statA = {0};
static uint8_t s_yIstC[S10],  s_ySollC[S10];
static uint8_t s_yIstA[S10],  s_ySollA[S10];

// latest sample the main loop pushed
static float s_soll=0, s_ist=0, s_cyc=0, s_pwr=0, s_err=0, s_kp=0, s_ki=0, s_kd=0;

// flags: RUN/TUNING and optional suspend (when PC live plot is active)
static bool s_is_running = false;
static bool s_suspended = false;
static bool s_drawn_suspend_banner = false;

// map degrees to Y (big plot)
static inline uint8_t map_deg_to_fullY(float deg) {
  if (deg < 0) deg = 0; if (deg > 180) deg = 180;
  const float H = (float)FULL_H;
  float y = (H - 1.0f) - (deg / 180.0f) * (H - 1.0f);
  return (uint8_t)(y + 0.5f);
}
// turn back into degrees (just for summary downscale)
static inline float fullY_to_deg(uint8_t y_full) {
  const float H = (float)FULL_H;
  float y = (float)y_full;
  float deg = ((H - 1.0f) - y) * 180.0f / (H - 1.0f);
  if (deg < 0) deg = 0; if (deg > 180) deg = 180;
  return deg;
}
// map to smaller mini-plot Y
static inline uint8_t map_deg_to_miniY(float deg) {
  if (deg < 0) deg = 0; if (deg > 180) deg = 180;
  const float H = (float)MINI_H;
  float y = (H - 1.0f) - (deg / 180.0f) * (H - 1.0f);
  return (uint8_t)(y + 0.5f);
}

// quick printf-ish helpers with fixed decimals so I don’t pull in heavy formats everywhere
static void fmt_fixed1(char* out, size_t n, float v) {
  int neg = (v < 0.0f); if (neg) v = -v;
  int x10 = (int)(v * 10.0f + 0.5f);
  int ip  = x10 / 10;
  int fp  = x10 % 10;
  if (neg) (void)snprintf(out, n, "-%d.%d", ip, fp);
  else     (void)snprintf(out, n,  "%d.%d", ip, fp);
}
static void fmt_fixed0(char* out, size_t n, float v) {
  int neg = (v < 0.0f); if (neg) v = -v;
  int ip  = (int)(v + 0.5f);
  if (neg) (void)snprintf(out, n, "-%d", ip);
  else     (void)snprintf(out, n,  "%d", ip);
}

// tiny line and rectangle primitives for quick plotting
static void vline(int x, int y0, int y1){
  if (x<0 || x>=128) return;
  if (y0>y1){int t=y0;y0=y1;y1=t;}
  if (y1<0 || y0>63) return;
  if (y0<0) y0=0; if (y1>63) y1=63;
  for (int y=y0; y<=y1; ++y) ssd1306_DrawPixel((uint8_t)x,(uint8_t)y, White);
}
static void rect(int x0,int y0,int x1,int y1){
  for(int x=x0;x<=x1;x++){ ssd1306_DrawPixel(x,y0,White); ssd1306_DrawPixel(x,y1,White); }
  for(int y=y0;y<=y1;y++){ ssd1306_DrawPixel(x0,y,White); ssd1306_DrawPixel(x1,y,White); }
}

// basic hello screen
void OLED_UI_Init(void) {
  ssd1306_Init();
  ssd1306_Fill(Black);
  ssd1306_SetCursor(0,0);
  ssd1306_WriteString("PID DEMO", Font_6x8, White);
  ssd1306_UpdateScreen();
}

// if PC live plot is on, I pause OLED updates and show a small note (once)
void OLED_UI_SetSuspended(bool suspend) {
  if (suspend == s_suspended) return;
  s_suspended = suspend;
  s_drawn_suspend_banner = false; // redraw the note next time
}

// switch between TUNING (knobs/bars) and RUN (plots + A/B)
void OLED_UI_SetRunMode(bool is_running) {
  bool prev_running = s_is_running;
  s_is_running = is_running;

  if (!s_is_running) {
    // drop state so we don’t show stale summary next time
    s_phase = PHASE_IDLE;
    s_tick_in_phase   = 0;
    s_run_ms_in_phase = 0;
    return;
  }

  // first time entering RUN (or after “done”), just start a fresh A/B
  if (!prev_running || s_phase == PHASE_DONE || s_phase == PHASE_IDLE) {
    OLED_UI_StartABTest();
  }
}

// start the C 15s -> ASM 15s flow and re-center the servo (same as UART behavior)
void OLED_UI_StartABTest(void) {
  memset(&s_statC, 0, sizeof s_statC);
  memset(&s_statA, 0, sizeof s_statA);
  s_phase = PHASE_C;
  s_tick_in_phase = 0;
  s_run_ms_in_phase = 0;

  setAllC();
  sendModeBanner();
  PID_RequestNeutralReset();
}

// I just stash the last sample here and do all drawing in the 10 Hz task
void OLED_UI_PushRT(float soll_deg, float ist_deg,
                    float cycle_us, float power_mW, float err_deg,
                    float kp, float ki, float kd) {
  s_soll = soll_deg; s_ist = ist_deg; s_cyc = cycle_us;
  s_pwr  = power_mW; s_err = err_deg; s_kp = kp; s_ki = ki; s_kd = kd;

  if (!s_is_running) return;

  stats_t* S = NULL;
  if (s_phase == PHASE_C)        S = &s_statC;
  else if (s_phase == PHASE_ASM) S = &s_statA;
  if (S) { stat_add(S, cycle_us, power_mW, err_deg); S->kp=kp; S->ki=ki; S->kd=kd; }
}

// TUNING screen: show Kp/Ki/Kd, numeric Soll/Ist, and two fat bars (S:/I:)
static void draw_tuning(void) {
  ssd1306_Fill(Black);
  ssd1306_SetCursor(0,0);  ssd1306_WriteString("TUNING", Font_6x8, White);

  char kp[8], ki[8], kd[8];
  fmt_fixed1(kp,sizeof kp,s_kp);
  fmt_fixed1(ki,sizeof ki,s_ki);
  fmt_fixed1(kd,sizeof kd,s_kd);

  ssd1306_SetCursor(0,8);   ssd1306_WriteString("Kp ",Font_6x8,White); ssd1306_WriteString(kp,Font_6x8,White);
  ssd1306_SetCursor(60,8);  ssd1306_WriteString("Ki ",Font_6x8,White); ssd1306_WriteString(ki,Font_6x8,White);
  ssd1306_SetCursor(0,16);  ssd1306_WriteString("Kd ",Font_6x8,White); ssd1306_WriteString(kd,Font_6x8,White);

  char so[8], is[8];
  fmt_fixed1(so,sizeof so,s_soll);
  fmt_fixed1(is,sizeof is,s_ist);
  ssd1306_SetCursor(0,28);  ssd1306_WriteString("Soll ",Font_6x8,White); ssd1306_WriteString(so,Font_6x8,White);
  ssd1306_SetCursor(64,28); ssd1306_WriteString("Ist ", Font_6x8,White); ssd1306_WriteString(is,Font_6x8,White);

  int wSoll = (int)((s_soll/180.0f)*116.0f + 0.5f); if (wSoll<0) wSoll=0; if (wSoll>116) wSoll=116;
  int wIst  = (int)((s_ist /180.0f)*116.0f + 0.5f); if (wIst <0) wIst =0; if (wIst >116) wIst =116;

  ssd1306_SetCursor(0,40); ssd1306_WriteString("S:",Font_6x8,White);
  ssd1306_SetCursor(0,50); ssd1306_WriteString("I:",Font_6x8,White);

  for (int x=0; x<wSoll; ++x){ ssd1306_DrawPixel(12+x, 40, White); ssd1306_DrawPixel(12+x, 41, White); }
  for (int x=0; x<wIst;  ++x){ ssd1306_DrawPixel(12+x, 50, White); ssd1306_DrawPixel(12+x, 51, White); }

  ssd1306_UpdateScreen();
}

// live plot page for a phase (“C RUN” or “ASM RUN”)
static void draw_phase_live(const char* name, uint8_t* yIst, uint8_t* ySoll, uint16_t n) {
  ssd1306_Fill(Black);

  // title + time left in this phase (only counts in RUN)
  ssd1306_SetCursor(0,0); ssd1306_WriteString((char*)name, Font_6x8, White);
  uint32_t ms_left = (PHASE_SECS*1000u > s_run_ms_in_phase)
                   ? (PHASE_SECS*1000u - s_run_ms_in_phase) : 0u;
  char buf[16]; snprintf(buf, sizeof buf, "t:%lus", (unsigned long)(ms_left/1000u));
  ssd1306_SetCursor(96,0); ssd1306_WriteString(buf, Font_6x8, White);

  // frame + traces (Ist as vertical segments, Soll as fat dot)
  rect(0, TOP_Y, 127, TOP_Y + FULL_H);
  if (n>1){
    for (int x=0; x<128; ++x) {
      uint16_t i0 = (uint16_t)(( (uint32_t)x     * n ) / 128u);
      uint16_t i1 = (uint16_t)(( (uint32_t)(x+1) * n ) / 128u);
      if (i1 >= n) i1 = n-1;
      int yA = TOP_Y + yIst[i0];
      int yB = TOP_Y + yIst[i1];
      vline(x, yA, yB);
      int ys = TOP_Y + ySoll[i0];
      ssd1306_DrawPixel(x, ys-1, White);
      ssd1306_DrawPixel(x, ys,   White);
      ssd1306_DrawPixel(x, ys+1, White);
    }
  }

  // keep the bottom line compact so everything fits
  char a[8], b[8], c[8], m[8], p[8];
  fmt_fixed1(a,sizeof a,s_kp); fmt_fixed1(b,sizeof b,s_ki); fmt_fixed1(c,sizeof c,s_kd);
  ssd1306_SetCursor(0,52);
  ssd1306_WriteString("K ", Font_6x8, White);
  ssd1306_WriteString(a,  Font_6x8, White);
  ssd1306_WriteString("/",Font_6x8, White);
  ssd1306_WriteString(b,  Font_6x8, White);
  ssd1306_WriteString("/",Font_6x8, White);
  ssd1306_WriteString(c,  Font_6x8, White);

  stats_t* S = (s_phase==PHASE_ASM)? &s_statA : &s_statC;
  fmt_fixed1(m,sizeof m,S->mean_cyc);
  fmt_fixed0(p,sizeof p,stat_mean_power(S));
  ssd1306_SetCursor(0,60);
  ssd1306_WriteString("us:", Font_6x8, White); ssd1306_WriteString(m, Font_6x8, White);
  ssd1306_WriteString(" P:", Font_6x8, White); ssd1306_WriteString(p, Font_6x8, White);

  ssd1306_UpdateScreen();
}

// summary page after both phases; two tiny plots + compact diffs
static void draw_summary(void) {
  ssd1306_Fill(Black);

  ssd1306_SetCursor(0,0); ssd1306_WriteString("A/B RESULT", Font_6x8, White);

  int y0 = 12;
  rect(0, y0, 127, y0+MINI_H);
  rect(0, y0+MINI_H+2, 127, y0+2*MINI_H+2);

  // quick compress: sample 150 pts into 128 columns and map to mini height
  for (int x=0; x<128; ++x){
    uint16_t i = (uint16_t)(( (uint32_t)x * S10 ) / 128u);
    if (i >= S10) i = S10-1;

    uint8_t yC  = map_deg_to_miniY(fullY_to_deg(s_yIstC[i]));
    uint8_t yCs = map_deg_to_miniY(fullY_to_deg(s_ySollC[i]));
    ssd1306_DrawPixel(x, y0 + yC,  White);
    ssd1306_DrawPixel(x, y0 + yCs, White);

    uint8_t yA  = map_deg_to_miniY(fullY_to_deg(s_yIstA[i]));
    uint8_t yAs = map_deg_to_miniY(fullY_to_deg(s_ySollA[i]));
    ssd1306_DrawPixel(x, y0+MINI_H+2 + yA,  White);
    ssd1306_DrawPixel(x, y0+MINI_H+2 + yAs, White);
  }

  // three short lines with means and deltas (fits on 128x64)
  char mc[8], ma[8], rc[8], ra[8], pc[8], pa[8], dcyc[8], derr[8], dpwr[8];
  fmt_fixed0(mc,sizeof mc, s_statC.mean_cyc);
  fmt_fixed0(ma,sizeof ma, s_statA.mean_cyc);
  fmt_fixed0(rc,sizeof rc, stat_rms_err(&s_statC));
  fmt_fixed0(ra,sizeof ra, stat_rms_err(&s_statA));
  fmt_fixed0(pc,sizeof pc, stat_mean_power(&s_statC));
  fmt_fixed0(pa,sizeof pa, stat_mean_power(&s_statA));
  fmt_fixed0(dcyc,sizeof dcyc, s_statA.mean_cyc - s_statC.mean_cyc);
  fmt_fixed0(derr,sizeof derr, stat_rms_err(&s_statA) - stat_rms_err(&s_statC));
  fmt_fixed0(dpwr,sizeof dpwr, stat_mean_power(&s_statA) - stat_mean_power(&s_statC));

  ssd1306_SetCursor(0, 44); ssd1306_WriteString("C us:",Font_6x8,White); ssd1306_WriteString(mc,Font_6x8,White);
                             ssd1306_WriteString(" R:", Font_6x8,White); ssd1306_WriteString(rc,Font_6x8,White);
                             ssd1306_WriteString(" P:", Font_6x8,White); ssd1306_WriteString(pc,Font_6x8,White);
  ssd1306_SetCursor(0, 52); ssd1306_WriteString("A us:",Font_6x8,White); ssd1306_WriteString(ma,Font_6x8,White);
                             ssd1306_WriteString(" R:", Font_6x8,White); ssd1306_WriteString(ra,Font_6x8,White);
                             ssd1306_WriteString(" P:", Font_6x8,White); ssd1306_WriteString(pa,Font_6x8,White);
  ssd1306_SetCursor(0, 60); ssd1306_WriteString("d us:",Font_6x8,White); ssd1306_WriteString(dcyc,Font_6x8,White);
                             ssd1306_WriteString(" dR:", Font_6x8,White); ssd1306_WriteString(derr,Font_6x8,White);
                             ssd1306_WriteString(" dP:", Font_6x8,White); ssd1306_WriteString(dpwr,Font_6x8,White);

  ssd1306_UpdateScreen();
}

// this is the 10 Hz “brain” of the OLED; call it regularly from main’s while(1)
void OLED_UI_Task_10Hz(void) {
  static uint32_t last_ms = 0;
  uint32_t now = HAL_GetTick();
  if ((now - last_ms) < 100) return;
  last_ms = now;

  // if PC live plot is on, I just leave a small note and stop updating
  if (s_suspended) {
    if (!s_drawn_suspend_banner) {
      ssd1306_Fill(Black);
      ssd1306_SetCursor(0, 0);
      ssd1306_WriteString("PC live plot active", Font_6x8, White);
      ssd1306_SetCursor(0, 10);
      ssd1306_WriteString("OLED paused", Font_6x8, White);
      ssd1306_UpdateScreen();
      s_drawn_suspend_banner = true;
    }
    return;
  }

  if (!s_is_running) {
    // not running -> show the tuning UI so it’s easy to dial K and check S/I
    draw_tuning();
    return;
  }

  // in RUN, push current point into the active phase buffer and draw
  uint8_t yf = map_deg_to_fullY(s_ist);
  uint8_t ys = map_deg_to_fullY(s_soll);

  if (s_phase == PHASE_C) {
    if (s_tick_in_phase < S10){ s_yIstC[s_tick_in_phase] = yf; s_ySollC[s_tick_in_phase] = ys; s_tick_in_phase++; }
    draw_phase_live("C RUN", s_yIstC, s_ySollC, s_tick_in_phase);
    s_run_ms_in_phase += 100u;
    if (s_run_ms_in_phase >= PHASE_SECS*1000u) {
      s_phase = PHASE_ASM;
      s_tick_in_phase = 0;
      s_run_ms_in_phase = 0;
      setAllASM();
      sendModeBanner();
      PID_RequestNeutralReset();
    }
    return;
  }

  if (s_phase == PHASE_ASM) {
    if (s_tick_in_phase < S10){ s_yIstA[s_tick_in_phase] = yf; s_ySollA[s_tick_in_phase] = ys; s_tick_in_phase++; }
    draw_phase_live("ASM RUN", s_yIstA, s_ySollA, s_tick_in_phase);
    s_run_ms_in_phase += 100u;
    if (s_run_ms_in_phase >= PHASE_SECS*1000u) s_phase = PHASE_DONE;
    return;
  }

  if (s_phase == PHASE_DONE) {
    draw_summary();
    return;
  }

  // just in case we fall through to idle
  ssd1306_Fill(Black);
  ssd1306_SetCursor(0,0); ssd1306_WriteString("RUN", Font_6x8, White);
  rect(0, TOP_Y, 127, TOP_Y + FULL_H);
  int y = TOP_Y + yf; vline(127, y-2, y+2);
  ssd1306_UpdateScreen();
}
