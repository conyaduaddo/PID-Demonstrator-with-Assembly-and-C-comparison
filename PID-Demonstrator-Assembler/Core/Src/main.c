/* USER CODE BEGIN Header */ 
/**
  ******************************************************************************
  * @file           : main.c
  * @brief          : Main program body
  ******************************************************************************
  */
/* USER CODE END Header */

/* Includes ------------------------------------------------------------------*/
#include "main.h"

/* Private includes -----------------------------------------------------------*/
/* USER CODE BEGIN Includes */

#include <stdio.h>
#include <string.h>
#include <stdbool.h>
#include <stdint.h>
#include <math.h>

#include "adc.h"
#include "pid.h"
#include "pwm.h"
#include "uart.h"
#include "optimization_control.h"
#include "timer.h"
#include "i2c.h"
#include "oled_ui.h"
/* NEW: control-mode helpers (MCU-only + scripted step) */
#include "control_modes.h"

/* USER CODE END Includes */

/* Private typedef -----------------------------------------------------------*/
/* USER CODE BEGIN PTD */
// nothing special here
/* USER CODE END PTD */

/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */
//
#define ADC_REF_VOLTAGE_V    3.3f    // STM32 ADC reference
#define SHUNT_RESISTOR_OHM   0.1f    // 
#define VRAIL_VOLTS_FIXED    5.0f    // 
#define LENGTH               10      // moving average length

// smoothing/tuning
#define DEAD_BAND_DEG        0.30f     // ignore tiny steps
#define ERR_BAND_DEG         0.50f     // consider near-zero for I-freeze
#define SLEW_DEG_PER_S       600.0f    // 600°/s  => 12° per 20ms
#define D_TAU_S              0.030f    // D low-pass time const ~30ms
#define SAT_LOW_DEG           5.0f
#define SAT_HIGH_DEG        175.0f

#define SOLL_ADC_MIN        0
#define SOLL_ADC_MAX        2496

// host heartbeat ... if Python sends 'H' about every 200ms, OLED will be paused
#define HOST_HB_TIMEOUT_MS   600u      // allow for some jitter

/* >>> how long to visibly hold at 0° after any neutral reset (ms) */
#define NEUTRAL_HOLD_MS         150u
/* USER CODE END PD */

/* Private macro -------------------------------------------------------------*/
/* USER CODE BEGIN PM */
// none
/* USER CODE END PM */

/* Private variables ---------------------------------------------------------*/
ADC_HandleTypeDef hadc1;
DMA_HandleTypeDef hdma_adc1;
TIM_HandleTypeDef htim2;
UART_HandleTypeDef huart2;

/* USER CODE BEGIN PV */
// ADC DMA buffer and flag
volatile uint16_t ADC_Values[6];
volatile bool     isADCFinished = false;

// calibration min/max for Ist pot
int16_t iMin_Istwert = 0, iMax_Istwert = 0;

/* NEW: remember the raw ADC codes measured at ~0° and ~180° during calibration */
static int16_t g_cal_raw0   = 0;
static int16_t g_cal_raw180 = 0;

// small RX buffer (1 byte at a time is enough for our key commands)
static uint8_t uart_rx_buffer[1];

// moving average buffers
static uint16_t aIstwertMA[LENGTH]  = {0};
static uint16_t aSollwertMA[LENGTH] = {0};
static uint16_t aP_MA[LENGTH]       = {0};
static uint16_t aI_MA[LENGTH]       = {0};
static uint16_t aD_MA[LENGTH]       = {0};
// NEW: power (shunt) MA buffer 
static uint16_t aPwr_MA[LENGTH]     = {0};

static int indexIstwert = 0, indexSollwert = 0;
static int index_P = 0, index_I = 0, index_D = 0;

// O(1) rolling-average state: running sums for each buffer (legacy helper) === */
static uint32_t sum_Ist  = 0;
static uint32_t sum_Soll = 0;
static uint32_t sum_P    = 0;
static uint32_t sum_I    = 0;
static uint32_t sum_D    = 0;

// rolling-sum state for fair MA API (C/ASM) 
static uint32_t rs_sum_Ist  = 0, rs_sum_Soll = 0, rs_sum_P = 0, rs_sum_I = 0, rs_sum_D = 0;
// rolling-sum state for power 
static uint32_t rs_sum_Pwr = 0;

static int      rs_idx_Ist  = 0, rs_idx_Soll = 0, rs_idx_P = 0, rs_idx_I = 0, rs_idx_D = 0;
// rolling-index for power 
static int      rs_idx_Pwr  = 0;

// keep filtered K pots around so they don’t snap to zero when leaving tuning
static uint16_t iPoti_P_filt = 2000;
static uint16_t iPoti_I_filt = 2000;
static uint16_t iPoti_D_filt = 2000;

// clock profile request (set in IRQ, handled in main loop)
static volatile uint8_t g_pendingClockProfile = 0;
/* SHARED RESET TRIGGER (OLED + Python):
   This flag is the single “phase/clock reset” request, used by both the OLED
   (to present a clean phase banner) AND the Python live plot (which watches
   the reset markers / zero hold to rebase time). */
static volatile bool g_requestResetNeutral = false;

// PWM “frame-latched” command; I copy to CCR on update interrupt
volatile uint16_t g_cmdPulse = 1250;   // ticks

// last command + filtered D term
static float g_lastCmdDeg = 90.0f;
static float g_dFilt = 0.0f;

// heartbeat state so OLED can auto-suspend when PC live plot is running
static volatile uint32_t g_lastHeartbeatMs = 0;
static volatile bool     g_heartbeatSeen   = false;

/* Bench state: true while a micro-bench is running */
static volatile bool g_in_bench = false;
static volatile bool g_gate_pwm_ok = true;

//lightweight-ISR flags 
typedef enum {
  REQ_NONE = 0,
  REQ_BENCH_PID,
  REQ_BENCH_PWM,
  REQ_BENCH_ADC_SETUP,
  REQ_BENCH_TIMER_COMBINED,
  REQ_BENCH_DWT_ENABLE,
  REQ_BENCH_DWT_READRESET,
  REQ_PRINT_MODE,
  REQ_PRINT_CLOCK,
  REQ_ADC_DUMP,
  REQ_PRINT_CLK_ACK
} req_t;

static volatile req_t   g_req = REQ_NONE;         // single request slot (OK for your UI)
static volatile uint8_t g_toggle = 0;             // remembers a/bundle and feature toggles
static volatile bool    g_send_status = false;    // heartbeat echo flag

static bool  g_stream_enabled   = true;  // gate CSV during resets/clock changes
static float g_plot_zero_offset = 0.0f;  // display-only (not applied to CSV)

/* >>> neutral-hold window end time (ms tick). When nonzero and in the future,
      we force the servo to 0° and allow CSV to run so the plot sees the zero. */
static volatile uint32_t g_neutral_hold_until_ms = 0;

// Control-mode helpers (MCU-only & scripted step) flags set from ISR 
static volatile bool g_flag_mcu_only_set   = false;
static volatile bool g_flag_mcu_only_clear = false;
static volatile bool g_flag_arm_step       = false;

static bool     mcu_only_active_last = false;
static uint16_t mcu_only_pulse_latched = 1250;
static volatile bool g_pwm_frozen = false;
/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);
static void MX_GPIO_Init(void);
static void MX_DMA_Init(void);
static void MX_ADC1_Init(void);
static void MX_TIM2_Init(void);
static void MX_USART2_UART_Init(void);

/* USER CODE BEGIN PFP */
// Helpers not to inline everywhere
void Initial_Calibration(void);
static float measurePowerConsumption(uint16_t adc_value);
static float map_raw_to_angle(uint16_t raw, int16_t minv, int16_t maxv);

// clocks / PLL functions to reuse what we had
static void     sendClockBanner(uint8_t prof);
static uint32_t chooseAdcPrescaler(uint32_t pclk2_hz);
static bool     EnableHSE(void);
static bool     ApplyClockProfile(uint8_t prof);
static void     StopPeripheralsBeforeClockChange(void);
static void     RestartPeripheralsAfterClockChange(void);
static void     ProcessPendingClockProfile(void);

// I call this from the UI and from key handlers so the servo goes to neutral
void PID_RequestNeutralReset(void);

// externs from optimization_control.c
extern void sendModeBanner(void);
extern void sendResetMarkers(void);
extern void setAllASM(void);
extern void setAllC(void);
extern void primeADC(void);

// DWT for cycle counting
static inline void DWT_Init(void);

/* bundle label (still useful for banners) */
static inline const char* bundle_label(void);
/* USER CODE END PFP */

/* Private user code ---------------------------------------------------------*/
/* USER CODE BEGIN 0 */
// DMA conversion complete then set a flag
void HAL_ADC_ConvCpltCallback(ADC_HandleTypeDef *hadc) { isADCFinished = true; }

// at each PWM frame boundary, copy buffered pulse into CCR so updates look clean
void HAL_TIM_PeriodElapsedCallback(TIM_HandleTypeDef *htim) {
  if (htim->Instance == TIM2) {
    if (!g_pwm_frozen) {
      __HAL_TIM_SET_COMPARE(&htim2, TIM_CHANNEL_3, g_cmdPulse);
    }
	}
}
// === CPU-cycle BENCH HELPERS & TESTS ========================================
// Small helpers to get average CPU cycles with IRQs masked (reduce jitter)
static inline uint32_t cyc_now(void){ return DWT->CYCCNT; }
static inline uint32_t bench_begin_mask_irqs(void){ __disable_irq(); return cyc_now(); }
static inline uint32_t bench_end_unmask_irqs(uint32_t s){ uint32_t e = cyc_now(); __enable_irq(); return e - s; }
static inline uint32_t cycles_to_us_u32(uint32_t cyc){
  uint32_t hclk = HAL_RCC_GetHCLKFreq();
  return (uint32_t)((uint64_t)cyc * 1000000ULL / hclk);
}
static inline void wait_pwm_phase(uint16_t target_ticks)
{
  while (__HAL_TIM_GET_COUNTER(&htim2) > target_ticks) { /* wait for wrap */ }
  while (__HAL_TIM_GET_COUNTER(&htim2) < target_ticks) { /* wait to phase */ }
}

/* --- Bench output guard: keep the servo line electrically quiet --- */
static volatile bool g_pwm_output_held = false;
static uint16_t      g_pwm_saved_ccr3  = 0;


/* Clear CC3E to disable the actual pin output while leaving TIM2 running */
static inline void pwm_output_hold_start(void) {
  if (g_pwm_output_held) return;

  g_pwm_saved_ccr3 = __HAL_TIM_GET_COMPARE(&htim2, TIM_CHANNEL_3);

  /* Optional: stop CC3 interrupts if you ever enabled them (not needed for PWM):
     __HAL_TIM_DISABLE_IT(&htim2, TIM_IT_CC3); */

  /* Gate the physical output: CCER.CC3E = 0 */
  htim2.Instance->CCER &= ~TIM_CCER_CC3E;

  g_pwm_output_held = true;
}

/* Re-enable CC3E at a clean phase and restore CCR to avoid a visible step */
static inline void pwm_output_hold_end(void) {
  if (!g_pwm_output_held) return;

  __HAL_TIM_SET_COMPARE(&htim2, TIM_CHANNEL_3, g_pwm_saved_ccr3);

  /* Re-enable exactly at the beginning of a new frame for a clean first pulse */
  wait_pwm_phase(1);                 /* ~2–4 µs into the frame */
  htim2.Instance->CCER |= TIM_CCER_CC3E;

  g_pwm_output_held = false;
}
static inline void pwm_channel_enable(bool en)
{
  if (en) {
    TIM_CCxChannelCmd(htim2.Instance, TIM_CHANNEL_3, TIM_CCx_ENABLE);
  } else {
    TIM_CCxChannelCmd(htim2.Instance, TIM_CHANNEL_3, TIM_CCx_DISABLE);
  }
}

static inline void bench_begin(void) {
  g_in_bench   = true;
  g_pwm_frozen = true;          // stop ISR CCR latching
  pwm_output_hold_start();      // hard-gate the pin so CCR writes are harmless
}

static inline void bench_end(void) {
  g_pwm_frozen = false;
  g_in_bench   = false;
  pwm_output_hold_end();        // restore pin cleanly at frame start
}

// Convert CPU cycles -> time using current HCLK (no floats, no %f needed)
static inline uint32_t cycles_to_ns_u32(uint32_t cyc){
  uint32_t hclk = HAL_RCC_GetHCLKFreq();                 // core clock (Hz)
  return (uint32_t)((uint64_t)cyc * 1000000000ULL / hclk);
}

// PID bench: reuse your C/ASM-dispatched PID functions so A/B is fair
static int32_t bench_integral = 0;

__attribute__((noinline))
static float pid_step_once(float Kp,float Ki,float Kd,float err,float last,float dt){
  float p = Calculate_P_Term(Kp, err);
  float i = Calculate_I_Term(Ki, err, dt, &bench_integral, false);
  float d = Calculate_D_Term(Kd, err, last, dt);
  return (p/5.0f + i + d/50.0f);
}

static uint32_t bench_pid_cycles(int N){
  uint32_t s = bench_begin_mask_irqs();
  for (int i=0;i<N;i++) (void)pid_step_once(20.0f,3.0f,5.0f,2.0f,1.5f,0.01f);
  return bench_end_unmask_irqs(s)/(uint32_t)N;
}

// PWM bench: call your PWM_SetPulse which already dispatches C vs ASM
static uint32_t bench_pwm_cycles(int N, TIM_HandleTypeDef* h){
  uint32_t s = bench_begin_mask_irqs();
  for(int i=0;i<N;i++) PWM_SetPulse(h, (uint16_t)(900 + (i & 0x3F)));
  return bench_end_unmask_irqs(s)/(uint32_t)N;
}

// ADC "setup-only" bench: measure start DMA (stop outside timing window)
static uint32_t bench_adc_setup_cycles_once(void){
  uint32_t s = bench_begin_mask_irqs();
  HAL_ADC_Start_DMA(&hadc1, (uint32_t*)ADC_Values, 6);
  uint32_t cyc = bench_end_unmask_irqs(s);
  HAL_ADC_Stop_DMA(&hadc1);
  return cyc;
}
static uint32_t bench_adc_setup_cycles_avg(int N){
  uint64_t sum=0; for(int i=0;i<N;i++) sum += bench_adc_setup_cycles_once();
  return (uint32_t)(sum/(uint64_t)N);
}

// DWT helper benches: use timer.h API so TIMER=C/ASM toggles affect results
static uint32_t bench_dwt_enable_cycles(int N){
  extern void dwt_enable(void);
  extern void dwt_disable(void);
  uint32_t s = bench_begin_mask_irqs();
  for(int i=0;i<N;i++){ dwt_disable(); dwt_enable(); }
  return bench_end_unmask_irqs(s)/(uint32_t)N;
}
static uint32_t bench_dwt_read_cycles(int N){
  volatile uint32_t sink = 0;
  uint32_t s = bench_begin_mask_irqs();
  for (int i = 0; i < N; ++i) sink += dwt_read_fair();  // one call, one MMIO read
  return bench_end_unmask_irqs(s) / (uint32_t)N;
}

static uint32_t bench_dwt_reset_cycles(int N){
  extern void dwt_reset(void);
  uint32_t s = bench_begin_mask_irqs();
  for(int i=0;i<N;i++) dwt_reset();
  return bench_end_unmask_irqs(s)/(uint32_t)N;
}

// NEW: single "TIMER" bench — keep DWT timebase intact
static uint32_t bench_timer_cycles(int N){
  volatile uint32_t sink = 0;
  uint32_t s = bench_begin_mask_irqs();
  for (int i = 0; i < N; ++i) sink += dwt_read_fair();  // same as above
  (void)sink;
  return bench_end_unmask_irqs(s) / (uint32_t)N;
}
// ============================================================================

/* ====== UPDATED: UART RX ISR now lightweight — set flags only ====== */
void HAL_UART_RxCpltCallback(UART_HandleTypeDef *huart) {
  if (huart->Instance == USART2) {
    const uint8_t c = uart_rx_buffer[0];

    // Bundle toggles and per-feature toggles
    switch (c) {
      case 'a': case 'A': case 'c': case 'C':
      case 'p': case 'P': case 'q': case 'Q':
      case 'w': case 'W': case 'e': case 'E':
      case 'x': case 'X': case 'z': case 'Z':
      case 'y': case 'Y': case 'u': case 'U':
        g_toggle = c;                             // apply in main
        break;

      // Utils
      case 'm': case 'M': g_req = REQ_PRINT_MODE;  break;
      case 'k': case 'K': g_req = REQ_PRINT_CLOCK; break;
      case 'd': case 'D': g_req = REQ_ADC_DUMP;    break;

      // Micro-bench requests
      case 'I': g_req = REQ_BENCH_PID;             break;
      case 'O': g_req = REQ_BENCH_PWM;             break;
      case 'S': g_req = REQ_BENCH_ADC_SETUP;       break;
      case 'J': g_req = REQ_BENCH_TIMER_COMBINED;  break;
      case 'B': g_req = REQ_BENCH_DWT_ENABLE;      break;
      case 'R': g_req = REQ_BENCH_DWT_READRESET;   break;

      /* NEW: control-mode hotkeys */
      case 'N': g_flag_mcu_only_set   = true; break;   /* MCU-only ON  */
      case 'n': g_flag_mcu_only_clear = true; break;   /* MCU-only OFF */
      case 'F': g_flag_arm_step       = true; break;   /* Arm scripted step */

      // Clock profiles 1..8 (ack printed in main so ISR stays tiny)
      default:
        if (c >= '1' && c <= '8') {
          g_pendingClockProfile = (uint8_t)(c - '0');
          g_req = REQ_PRINT_CLK_ACK;
        }
        break;
    }

    // heartbeat from Python live plot -> status reply happens in main
    if (c=='h' || c=='H') {
      g_lastHeartbeatMs = HAL_GetTick();
      g_heartbeatSeen = true;
      g_send_status = true;
    }

    HAL_UART_Receive_IT(&huart2, uart_rx_buffer, 1);
  }
}

// quick shunt power math to return mW
static float measurePowerConsumption(uint16_t adc_value) {
  const float v_shunt = (adc_value / 4095.0f) * ADC_REF_VOLTAGE_V;   // Volts
  const float i_amps  = v_shunt / SHUNT_RESISTOR_OHM;                // Amps
  const float p_watts = i_amps * VRAIL_VOLTS_FIXED;                  // W at 5 V rail
  return p_watts * 1000.0f;                                          // mW
}

// robust map raw ADC -> degrees; clamp and auto-swap min/max
static float map_raw_to_angle(uint16_t raw, int16_t minv, int16_t maxv) {
  if (minv == maxv) return 0.0f;
  if (minv > maxv) { int16_t t=minv; minv=maxv; maxv=t; }
  if ((int16_t)raw < minv) raw = (uint16_t)minv;
  if ((int16_t)raw > maxv) raw = (uint16_t)maxv;
  float x = (float)((int32_t)raw - (int32_t)minv) / (float)((int32_t)maxv - (int32_t)minv);
  return x * 180.0f;
}

// turn on the cycle counter
static inline void DWT_Init(void) {
  CoreDebug->DEMCR |= CoreDebug_DEMCR_TRCENA_Msk;
  DWT->CYCCNT = 0;
  DWT->CTRL  |= DWT_CTRL_CYCCNTENA_Msk;
}

/* --- Software phase-lock to PWM frame  ---------------
   Waits for TIM2->CNT to wrap and reach a small target tick.
   With 2 µs tick, target=2 ≈ 4 µs into the 20 ms frame.
*/
//static inline void wait_pwm_phase(uint16_t target_ticks)
//{
//  while (__HAL_TIM_GET_COUNTER(&htim2) > target_ticks) { /* wait for wrap */ }
//  while (__HAL_TIM_GET_COUNTER(&htim2) < target_ticks) { /* wait to phase */ }
//}

// O(1) rolling average helper (legacy local helper, kept intact) 
static inline uint16_t rolling_avg_update(uint16_t* buf, int len,
                                          uint32_t* pSum, int* pIdx,
                                          uint16_t newVal)
{
  int i = *pIdx;
  if (i < 0 || i >= len) i = 0;
  *pSum -= buf[i];
  buf[i] = newVal;
  *pSum += buf[i];
  i = (i + 1 == len) ? 0 : i + 1;
  *pIdx = i;
  return (uint16_t)(*pSum / (uint32_t)len);
}

// bundle label helper 
static inline const char* bundle_label(void){
  bool a = useAssemblyPID   && useAssemblyPWM &&
           useAssemblyADC   && useAssemblyTIMER;
  bool c = !useAssemblyPID  && !useAssemblyPWM &&
           !useAssemblyADC  && !useAssemblyTIMER;
  if (a) return "ASM";
  if (c) return "C";
  return "MIX";
}
/* USER CODE END 0 */

/**
  * @brief  The application entry point.
  * @retval int
  */
int main(void)
{
  /* USER CODE BEGIN 1 */
  // nothing before HAL here
  /* USER CODE END 1 */

  /* MCU Configuration--------------------------------------------------------*/

  /* Reset of all peripherals, Initializes the Flash interface and the Systick. */
  HAL_Init();

  /* USER CODE BEGIN Init */
  // base clock at 16 MHz (safe start)
  SystemClock_Config();
  DWT_Init();
  /* USER CODE END Init */

  /* Configure the system clock */
  // already done above

  /* Initialize all configured peripherals */
  MX_GPIO_Init();
  MX_DMA_Init();
  MX_ADC1_Init();
  MX_TIM2_Init();
  MX_USART2_UART_Init();

  /* USER CODE BEGIN 2 */
  // bring up I2C and OLED
  MX_I2C1_Init();
  OLED_UI_Init();
  /* NEW: init control-modes helper */
  control_modes_init();

  // Helper to time the inner loop
  (void)timer_init();

  sendUART("\r\n=== PID Demo: boot ===\r\n");
  HAL_UART_Receive_IT(&huart2, uart_rx_buffer, 1);
  sendModeBanner();
  sendClockBanner(0);

  // PWM start + tick ISR; I also seed the CCR buffer
  PWM_Start(&htim2);
  HAL_TIM_Base_Start_IT(&htim2);
  g_cmdPulse = __HAL_TIM_GET_COMPARE(&htim2, TIM_CHANNEL_3);

  // sweep ends to record Ist calibration min/max
  Initial_Calibration();

  // --- Seed rolling-average buffers & sums at startup (avoid start-up ramp) ---
  if (useAssemblyADC) readADC(&hadc1,(uint32_t*)ADC_Values,6,&isADCFinished);
  else                readADC_c(&hadc1,(uint32_t*)ADC_Values,6,&isADCFinished);

  for (int k=0;k<LENGTH;k++){
    aIstwertMA[k]=ADC_Values[0]; aSollwertMA[k]=ADC_Values[1];
    aP_MA[k]=ADC_Values[2]; aI_MA[k]=ADC_Values[3]; aD_MA[k]=ADC_Values[4];
    aPwr_MA[k]=ADC_Values[5]; /* NEW */
  }
  indexIstwert=indexSollwert=index_P=index_I=index_D=0;

  sum_Ist  = (uint32_t)ADC_Values[0] * (uint32_t)LENGTH;
  sum_Soll = (uint32_t)ADC_Values[1] * (uint32_t)LENGTH;
  sum_P    = (uint32_t)ADC_Values[2] * (uint32_t)LENGTH;
  sum_I    = (uint32_t)ADC_Values[3] * (uint32_t)LENGTH;
  sum_D    = (uint32_t)ADC_Values[4] * (uint32_t)LENGTH;
  /* NEW: local seed for power rolling-sum */
  uint32_t sum_Pwr = (uint32_t)ADC_Values[5] * (uint32_t)LENGTH;

  /* NEW: keep the rolling-sum MA API state in sync with the seeded buffers */
  rs_sum_Ist  = sum_Ist;   rs_sum_Soll = sum_Soll;
  rs_sum_P    = sum_P;     rs_sum_I    = sum_I;      rs_sum_D = sum_D;
  rs_sum_Pwr  = sum_Pwr;   /* NEW */

  rs_idx_Ist  = 0;         rs_idx_Soll = 0;
  rs_idx_P    = 0;         rs_idx_I    = 0;          rs_idx_D = 0;
  rs_idx_Pwr  = 0;         /* NEW */

  // mode/tuning via PA8: LED ON in TUNING (PA8 high), OFF in RUN
  bool bLastStateSwitch = !HAL_GPIO_ReadPin(GPIOA, GPIO_PIN_8);
  bool bStateSwitch;
  bool bChangePID = true;       // start in tuning if pulled-up
  bool bResetIntegral = true;

  // main loop variables
  float fSollwert=0, fIstwert=0, fError=0, fLastError=0;
  float p=0, i=0, d=0, fOutput_PID=0, fPowerConsumption=0;

  uint32_t prev_ms = HAL_GetTick();
  const float sampleTime = 0.01f;    // 10 ms
  int32_t integral = 0;
	
  PID_SetDtInt(float_to_int(sampleTime, 100));

  // starting point
  g_lastCmdDeg = 0.0f;
  g_dFilt = 0.0f;

  // OLED suspend state mirror
  bool oled_suspended_last = false;

  /* NEW: latch set when a neutral reset just happened; cleared after one control tick */
  bool just_reset_marker = false;

  /* USER CODE END 2 */

  /* Infinite loop */
  /* USER CODE BEGIN WHILE */
  while (1) {

    //  apply toggles requested by UART (in main, not ISR) 
    if (g_toggle) {
      g_stream_enabled = false; // pause CSV during mode switch → prevents plot step
      switch (g_toggle) {
        case 'a': case 'A': setAllASM(); break;
        case 'c': case 'C': setAllC();   break;

        case 'p': case 'P': useAssemblyPID   = true;  break;
        case 'q': case 'Q': useAssemblyPID   = false; break;

        case 'w': case 'W': useAssemblyPWM   = true;  break;
        case 'e': case 'E': useAssemblyPWM   = false; break;

        case 'x': case 'X': useAssemblyADC   = true;  primeADC(); break;
        case 'z': case 'Z': useAssemblyADC   = false; primeADC(); break;

        case 'y': case 'Y': useAssemblyTIMER = true;  break;
        case 'u': case 'U': useAssemblyTIMER = false; break;
      }
      sendModeBanner();
      g_requestResetNeutral = true;  // park + clean restart
      g_toggle = 0;
    }

    // reply to heartbeat status in main (not ISR) 
    if (g_send_status) {
      g_send_status = false;
      GPIO_PinState sw = HAL_GPIO_ReadPin(GPIOA, GPIO_PIN_8);
      sendUART(sw == GPIO_PIN_SET ? "H:TUNING\r\n" : "H:RUN\r\n");
    }

    // apply control-modes flags (kept out of ISR) 
    if (g_flag_mcu_only_set)   { control_modes_set_mcu_only(true);  g_flag_mcu_only_set = false; }
    if (g_flag_mcu_only_clear) { control_modes_set_mcu_only(false); g_flag_mcu_only_clear = false; }
    if (g_flag_arm_step) {
        control_modes_arm_step(150.0f);  /* change angle here if desired */
        g_flag_arm_step = false;
			
			g_requestResetNeutral = true;    // 
			sendUART("STEP: armed, resetting neutral...\r\n"); // 
    }

    // run any requested actions/benches in main 
    switch (g_req) {
      case REQ_PRINT_MODE:  sendModeBanner(); break;
      case REQ_PRINT_CLOCK: sendClockBanner(0); break;

      case REQ_ADC_DUMP: {
        if (useAssemblyADC) readADC(&hadc1,(uint32_t*)ADC_Values,6,&isADCFinished);
        else                readADC_c(&hadc1,(uint32_t*)ADC_Values,6,&isADCFinished);
        char msg[96];
        snprintf(msg,sizeof(msg),"ADC: %u,%u,%u,%u,%u,%u\r\n",
                 (unsigned)ADC_Values[0],(unsigned)ADC_Values[1],(unsigned)ADC_Values[2],
                 (unsigned)ADC_Values[3],(unsigned)ADC_Values[4],(unsigned)ADC_Values[5]);
        sendUART(msg);
      } break;

      case REQ_BENCH_PID: {
				bench_begin();
				uint32_t cyc = bench_pid_cycles(1000);
				uint32_t ns  = cycles_to_ns_u32(cyc);
				uint32_t us  = cycles_to_us_u32(cyc);
				char msg[96];
				snprintf(msg,sizeof msg,"BENCH PID: %lu cyc  ~ %lu ns/op (%lu us)\r\n",
								 (unsigned long)cyc, (unsigned long)ns, (unsigned long)us);
				sendUART(msg);
				bench_end();
			} break;

			case REQ_BENCH_PWM: {
				bench_begin();
				uint32_t cyc = bench_pwm_cycles(1000, &htim2);
				uint32_t ns  = cycles_to_ns_u32(cyc);
				uint32_t us  = cycles_to_us_u32(cyc);
				char msg[96];
				snprintf(msg,sizeof msg,"BENCH PWM: %lu cyc  ~ %lu ns/op (%lu us)\r\n",
								 (unsigned long)cyc, (unsigned long)ns, (unsigned long)us);
				sendUART(msg);
				bench_end();
			} break;

			case REQ_BENCH_ADC_SETUP: {
				bench_begin();
				uint32_t cyc = bench_adc_setup_cycles_avg(200);
				uint32_t ns  = cycles_to_ns_u32(cyc);
				uint32_t us  = cycles_to_us_u32(cyc);
				char msg[96];
				snprintf(msg,sizeof msg,"BENCH ADC: %lu cyc  ~ %lu ns/op (%lu us)\r\n",
								 (unsigned long)cyc, (unsigned long)ns, (unsigned long)us);
				sendUART(msg);
				bench_end();
			} break;

			case REQ_BENCH_TIMER_COMBINED: {
				bench_begin();
				uint32_t cyc = bench_timer_cycles(500);
				uint32_t ns  = cycles_to_ns_u32(cyc);
				uint32_t us  = cycles_to_us_u32(cyc);
				char msg[96];
				snprintf(msg,sizeof msg,"BENCH TIMER: %lu cyc  ~ %lu ns/op (%lu us)\r\n",
								 (unsigned long)cyc, (unsigned long)ns, (unsigned long)us);
				sendUART(msg);
				bench_end();
			} break;

			case REQ_BENCH_DWT_ENABLE: {
				bench_begin();
				uint32_t cyc = bench_dwt_enable_cycles(500);
				uint32_t ns  = cycles_to_ns_u32(cyc);
				uint32_t us  = cycles_to_us_u32(cyc);
				char msg[96];
				snprintf(msg,sizeof msg,"BENCH DWT_ENABLE: %lu cyc  ~ %lu ns/op (%lu us)\r\n",
								 (unsigned long)cyc, (unsigned long)ns, (unsigned long)us);
				sendUART(msg);
				bench_end();
			} break;

			case REQ_BENCH_DWT_READRESET: {
				bench_begin();
				uint32_t cr = bench_dwt_read_cycles(2000);
				uint32_t cz = bench_dwt_reset_cycles(1000);
				uint32_t cr_ns = cycles_to_ns_u32(cr), cr_us = cycles_to_us_u32(cr);
				uint32_t cz_ns = cycles_to_ns_u32(cz), cz_us = cycles_to_us_u32(cz);
				char msg[96];
				snprintf(msg,sizeof msg,"BENCH DWT_READ:  %lu cyc  ~ %lu ns/op (%lu us)\r\n",
								 (unsigned long)cr, (unsigned long)cr_ns, (unsigned long)cr_us);
				sendUART(msg);
				snprintf(msg,sizeof msg,"BENCH DWT_RESET: %lu cyc  ~ %lu ns/op (%lu us)\r\n",
								 (unsigned long)cz, (unsigned long)cz_ns, (unsigned long)cz_us);
				sendUART(msg);
				bench_end();
			} break;

      case REQ_PRINT_CLK_ACK:
        sendUART("CLK: request received\r\n");
        break;

      default: break;
    }
    g_req = REQ_NONE;

    // handle any requested clock changes
    ProcessPendingClockProfile();

    // check heartbeat -> suspend OLED if host is actively plotting
    {
      uint32_t now = HAL_GetTick();
      bool hostActive = (g_heartbeatSeen && (uint32_t)(now - g_lastHeartbeatMs) <= HOST_HB_TIMEOUT_MS);
      if (hostActive != oled_suspended_last) {
        OLED_UI_SetSuspended(hostActive);
        oled_suspended_last = hostActive;
      }
    }

    // do the neutral reset if asked (settle-time measurement removed)
    if (g_requestResetNeutral) {
      // Stop CSV while we stabilize 
      g_stream_enabled   = false;
      g_plot_zero_offset = 0.0f;  // not applied to CSV

      PWM_SetFromAngle(&htim2, 0.0f);
      g_cmdPulse   = __HAL_TIM_GET_COMPARE(&htim2, TIM_CHANNEL_3);
      g_lastCmdDeg = 0.0f;
      g_dFilt      = 0.0f;
      integral     = 0;

      HAL_Delay(350);

      // Fresh read + re-seed MAs
      if (useAssemblyADC) readADC(&hadc1,(uint32_t*)ADC_Values,6,&isADCFinished);
      else                readADC_c(&hadc1,(uint32_t*)ADC_Values,6,&isADCFinished);

      // Normal seed 
      for (int k=0;k<LENGTH;k++){
        aIstwertMA[k]=ADC_Values[0]; aSollwertMA[k]=ADC_Values[1];
        aP_MA[k]=ADC_Values[2]; aI_MA[k]=ADC_Values[3]; aD_MA[k]=ADC_Values[4];
        aPwr_MA[k]=ADC_Values[5]; 
      }
      indexIstwert=indexSollwert=index_P=index_I=index_D=0;
      sum_Ist  = (uint32_t)ADC_Values[0] * (uint32_t)LENGTH;
      sum_Soll = (uint32_t)ADC_Values[1] * (uint32_t)LENGTH;
      sum_P    = (uint32_t)ADC_Values[2] * (uint32_t)LENGTH;
      sum_I    = (uint32_t)ADC_Values[3] * (uint32_t)LENGTH;
      sum_D    = (uint32_t)ADC_Values[4] * (uint32_t)LENGTH;
      uint32_t sum_Pwr = (uint32_t)ADC_Values[5] * (uint32_t)LENGTH; 

      // keep the rolling-sum MA API state in sync with this reseed 
      rs_sum_Ist  = sum_Ist;   rs_sum_Soll = sum_Soll;
      rs_sum_P    = sum_P;     rs_sum_I    = sum_I;      rs_sum_D = sum_D;
      rs_sum_Pwr  = sum_Pwr;   

      rs_idx_Ist  = 0;         rs_idx_Soll = 0;
      rs_idx_P    = 0;         rs_idx_I    = 0;          rs_idx_D = 0;
      rs_idx_Pwr  = 0;         

      // force Istwert MA to calibrated “true 0°” so plots start at 0
      if (g_cal_raw0 != 0 || g_cal_raw180 != 0) {
        for (int k=0;k<LENGTH;k++){
          aIstwertMA[k] = (uint16_t)g_cal_raw0;
        }
        sum_Ist   = (uint32_t)(uint16_t)g_cal_raw0 * (uint32_t)LENGTH;
        rs_sum_Ist = sum_Ist;  // mirror into rolling-sum MA state
      }

      primeADC();

      // Tell host we are resetting BEFORE any new CSV lines */
      sendResetMarkers();

      // Rebase the local timers so the next CSV epoch starts at t≈0 */
      timer_rebase();
      prev_ms = HAL_GetTick();

      // brief visible 0° hold with CSV ON so the plot sees the zero */
      g_neutral_hold_until_ms = HAL_GetTick() + NEUTRAL_HOLD_MS;
			
			if (control_modes_mcu_only()) {
					g_neutral_hold_until_ms = 0;
			}

      // Small extra guard so the first streamed samples are truly at 0° */
      HAL_Delay(50);

      // Resume CSV streaming (the hold keeps us at 0° while streaming) */
      g_stream_enabled = true;

      g_requestResetNeutral = false;

      // inform control-modes logic that a reset just happened (next tick) */
      just_reset_marker = true;
    }

    // single ADC sweep per loop, phase-locked ~4 µs into PWM frame
    wait_pwm_phase(2);
    if (useAssemblyADC) readADC(&hadc1,(uint32_t*)ADC_Values,6,&isADCFinished);
    else                readADC_c(&hadc1,(uint32_t*)ADC_Values,6,&isADCFinished);

    // look at the front-panel RUN/TUNE switch; debounce a bit
    bool bStateSwitch;
    bStateSwitch = HAL_GPIO_ReadPin(GPIOA, GPIO_PIN_8);
    if (bStateSwitch != bLastStateSwitch) {
      HAL_Delay(20);
      bStateSwitch = HAL_GPIO_ReadPin(GPIOA, GPIO_PIN_8);
      if (bStateSwitch != bLastStateSwitch) {
        if (bStateSwitch == GPIO_PIN_SET) {
          // TUNING
          HAL_GPIO_WritePin(GPIOA, GPIO_PIN_5, GPIO_PIN_SET);
          PWM_SetPulse(&htim2, control_modes_neutral_deg());
          g_cmdPulse   = __HAL_TIM_GET_COMPARE(&htim2, TIM_CHANNEL_3);
          g_lastCmdDeg = control_modes_neutral_deg();
          bChangePID = true;
          OLED_UI_SetRunMode(false);
        } else {
          // RUN
          HAL_GPIO_WritePin(GPIOA, GPIO_PIN_5, GPIO_PIN_RESET);
          bChangePID = false;
          bResetIntegral = true;
          g_requestResetNeutral = true;   // keep this consistent with UART
          OLED_UI_SetRunMode(true);
        }
      }
    }
    bLastStateSwitch = bStateSwitch;

    bChangePID = (bStateSwitch == GPIO_PIN_SET);
    HAL_GPIO_WritePin(GPIOA, GPIO_PIN_5, bChangePID ? GPIO_PIN_SET : GPIO_PIN_RESET);

    // moving averages for Ist/Soll using the new rolling-sum API (apples-to-apples)
    uint16_t iPoti_Istwert  = 0;
    uint16_t iPoti_Sollwert = 0;

    iPoti_Istwert  = (uint16_t)moving_average_rolling_neutral(
                        aIstwertMA,  ADC_Values[0],
                        &rs_idx_Ist, LENGTH, &rs_sum_Ist,
                        /*min*/0, /*max*/4095);

    iPoti_Sollwert = (uint16_t)moving_average_rolling_neutral(
                        aSollwertMA, ADC_Values[1],
                        &rs_idx_Soll, LENGTH, &rs_sum_Soll,
                        0, 4095);

    // Kp/Ki/Kd moving averages only in tuning (use same rolling-sum API)
    if (bChangePID) {
      iPoti_P_filt = (uint16_t)moving_average_rolling_neutral(
                        aP_MA, ADC_Values[2],
                        &rs_idx_P, LENGTH, &rs_sum_P,
                        0, 4095);
      iPoti_I_filt = (uint16_t)moving_average_rolling_neutral(
                        aI_MA, ADC_Values[3],
                        &rs_idx_I, LENGTH, &rs_sum_I,
                        0, 4095);
      iPoti_D_filt = (uint16_t)moving_average_rolling_neutral(
                        aD_MA, ADC_Values[4],
                        &rs_idx_D, LENGTH, &rs_sum_D,
                        0, 4095);
    }

    // map to angles (the Ist map uses the measured min/max)
    float fSollwert_raw = map_raw_to_angle(iPoti_Sollwert, SOLL_ADC_MIN, SOLL_ADC_MAX);
    float fIstwert_raw  = map_raw_to_angle(iPoti_Istwert,  iMin_Istwert, iMax_Istwert);

    // assign to loop variables
    float fSollwert_pot =180- fSollwert_raw;
    fIstwert  = fIstwert_raw;

    // sample tick -> do the PID math at 100 Hz
    uint32_t now_ms = HAL_GetTick();
    float dt = (float)(now_ms - prev_ms)/1000.0f;
    if (dt >= sampleTime) {
			timer_start();
			bool in_run = !bChangePID; 
			if (in_run && control_modes_mcu_only()) {
        float neu = control_modes_neutral_deg();  // getter from control_modes.c

        // reset controller state so nothing "springs" later
        fError     = 0.0f;
        fLastError = 0.0f;
        g_dFilt    = 0.0f;
        integral   = 0;
        p = i = d  = 0.0f;

        // force actuator to neutral (no deadband/slew)
        PWM_SetFromAngle(&htim2, neu);
        g_cmdPulse   = __HAL_TIM_GET_COMPARE(&htim2, TIM_CHANNEL_3);
        g_lastCmdDeg = neu;
				g_pwm_frozen       = true;                              // keep CCR constant
				g_gate_pwm_ok      = false;                             // benches won't gate CC3E
				mcu_only_active_last = true;
				
        // still push UI/CSV so the tooling keeps running
        float cycle_us = (float)timer_elapsed_us();
        OLED_UI_PushRT(fSollwert, fIstwert, cycle_us, fPowerConsumption, 0.0f,
                       0.0f, 0.0f, 0.0f);
        if (g_stream_enabled) {
            float row[8] = {(float)now_ms, fSollwert, fIstwert,
                            0.0f, 0.0f, 0.0f, fPowerConsumption, cycle_us};
            sendFloatsAsCSV(row, 8, 2);
        

        prev_ms = now_ms;   // consume this sample
        continue;  
			}				//  nothing else runs this tick
    }if (mcu_only_active_last) {
    g_pwm_frozen       = false;  // allow CCR latching again
    g_gate_pwm_ok      = true;   // benches may gate CC3E again
    mcu_only_active_last = false;
  }


      // measure the work this loop does in µs
      

      //if (useAssemblyADC) readADC(&hadc1,(uint32_t*)ADC_Values,6,&isADCFinished);
      //else                readADC_c(&hadc1,(uint32_t*)ADC_Values,6,&isADCFinished);

      
			
			// NEUTRAL-HOLD OVERRIDE flag:
			bool hold_neutral = (g_neutral_hold_until_ms != 0u) &&
                    ((int32_t)(g_neutral_hold_until_ms - HAL_GetTick()) > 0);
						
      float policy_cmd_deg = control_modes_command(
					fSollwert_pot,   // pass what the pot wants
					in_run,
					now_ms,
					just_reset_marker
			);
			just_reset_marker = false;

			// This policy's command as the *actual* set-point the PID will follow.    
			fSollwert = policy_cmd_deg;

      

      // error and gains (the calcAmp is your scaling helper)
      fError = fSollwert - fIstwert;
      float Kp = calcAmp(iPoti_P_filt, 10, 100);
      float Ki = calcAmp(iPoti_I_filt,  10, 100);
      float Kd = calcAmp(iPoti_D_filt,  1, 100);

      // averaged power instead of single spiky sample 
      uint16_t shunt_avg = (uint16_t)moving_average_rolling_neutral(
                              aPwr_MA, ADC_Values[5],
                              &rs_idx_Pwr, LENGTH, &rs_sum_Pwr,
                              0, 4095);
      fPowerConsumption = measurePowerConsumption(shunt_avg);
      

      // conditions where I don’t integrate; this helps with drift at rest
      bool freezeI = false;
      if (fabsf(fError) < ERR_BAND_DEG) {
        freezeI = true;
      }
      if ((g_lastCmdDeg > SAT_HIGH_DEG && fError > 0.0f) ||
          (g_lastCmdDeg < SAT_LOW_DEG  && fError < 0.0f)) {
        freezeI = true;
      }
			// Add this after freezeI is declared, using hold_neutral 
			bool parking = control_modes_mcu_only() || !in_run || hold_neutral;
			if (parking) {
					freezeI  = true;
					g_dFilt  = 0.0f;   // kill D memory
					integral = 0;      // kill I memory
			}
						// PID however I passes a freeze flag so it can “hold”
      p = Calculate_P_Term(Kp, fError);
      i = Calculate_I_Term(Ki, freezeI ? 0.0f : fError, dt, &integral, bResetIntegral);
      d = Calculate_D_Term(Kd, fError, fLastError, dt);

      // single-pole low-pass on D (seemed to help with spikiness)
      float alpha = dt / (D_TAU_S + dt);
      g_dFilt = g_dFilt + alpha * (d - g_dFilt);

      // controller output (weighting is empirical)
      float fCmdDeg = (p/5.0f + i + g_dFilt/50.0f);
      if (fCmdDeg < 0.0f)        fCmdDeg = 0.0f;
      else if (fCmdDeg > 180.0f) fCmdDeg = 180.0f;

      // deadband so the servo doesn’t chatter
      float delta = fCmdDeg - g_lastCmdDeg;
      if (fabsf(delta) < DEAD_BAND_DEG) {
        fCmdDeg = g_lastCmdDeg;
        delta   = 0.0f;
      }

      // limit slew per sample
      float maxStep = SLEW_DEG_PER_S * dt;
      if (delta >  maxStep) delta =  maxStep;
      if (delta < -maxStep) delta = -maxStep;
      fCmdDeg = g_lastCmdDeg + delta;

      
      if (hold_neutral) {
				fOutput_PID = 0.0f;
				PWM_SetFromAngle(&htim2, 0.0f);
				g_cmdPulse    = __HAL_TIM_GET_COMPARE(&htim2, TIM_CHANNEL_3);
				g_lastCmdDeg  = 0.0f;
				} else {
							if (!bChangePID) {              // RUN
							/* Decide if policy should override this tick:
								 - MCU-only active, OR
								 - a one-shot step was armed when we sampled it */
							bool want_policy = control_modes_mcu_only() ;

							if (control_modes_mcu_only()) {
									if (!mcu_only_active_last) {
											// Park once and freeze PWM writes 
											PWM_SetFromAngle(&htim2, 0.0f);
											uint16_t latched = __HAL_TIM_GET_COMPARE(&htim2, TIM_CHANNEL_3);
											pwm_channel_enable(false); 
											g_cmdPulse = latched;
											g_pwm_frozen = true;
											mcu_only_active_last = true;
											integral = 0;
											g_dFilt  = 0.0f;
									}
									fError = 0.0f;   // no control effort while frozen
							} else {
									if (mcu_only_active_last) {
											pwm_channel_enable(true); 
											g_pwm_frozen = false;      // leaving MCU-only
											mcu_only_active_last = false;
									}

									if (want_policy) {
											// OVERRIDE: use policy command (neutral or the one-shot 150°) 
											float cmd = policy_cmd_deg;
											PWM_SetFromAngle(&htim2, cmd);
											g_cmdPulse   = __HAL_TIM_GET_COMPARE(&htim2, TIM_CHANNEL_3);
											g_lastCmdDeg = cmd;
											// kill controller memory so no kick on release 
											integral = 0;
											g_dFilt  = 0.0f;
											fError   = 0.0f;
									} else {
											// Normal closed-loop RUN 
											fOutput_PID = fCmdDeg;
											PWM_SetFromAngle(&htim2, fOutput_PID);
											g_cmdPulse   = __HAL_TIM_GET_COMPARE(&htim2, TIM_CHANNEL_3);
											g_lastCmdDeg = fOutput_PID;
									}
							}
					}
					else {
							// TUNING: parked at neutral 
						float neu = control_modes_neutral_deg();
			fOutput_PID = neu;
			PWM_SetFromAngle(&htim2, neu);
			g_cmdPulse   = __HAL_TIM_GET_COMPARE(&htim2, TIM_CHANNEL_3);
			g_lastCmdDeg = neu;
			g_dFilt      = 0.0f;
					}
			}

			
      // convert cycle counter into µs
      float cycle_us = (float)timer_elapsed_us();

      // push the new data into the OLED buffers
      OLED_UI_PushRT(fSollwert, fIstwert, cycle_us, fPowerConsumption, fabsf(fError),
                     Kp, Ki, Kd);

      // stream CSV for the PC tool (time_ms, soll, ist, Kp, Ki, Kd, power_mW, cycle_us)
      if (g_stream_enabled) {
        float row[8] = {(float)now_ms, fSollwert, fIstwert, Kp, Ki, Kd, fPowerConsumption, cycle_us};
        sendFloatsAsCSV(row, 8, 2);
      }

      // clear hold when its time passed (after streaming)
      if (hold_neutral && ((int32_t)(g_neutral_hold_until_ms - HAL_GetTick()) <= 0)) {
        g_neutral_hold_until_ms = 0;
      }

      // housekeeping
      prev_ms    = now_ms;
      fLastError = fError;
      if (bResetIntegral) bResetIntegral = false;
    }

    // refresh OLED at 10 Hz (this also runs the 15s C/ASM phase timers)
    OLED_UI_Task_10Hz();
    /* USER CODE END WHILE */

    /* USER CODE BEGIN 3 */
    // loop falls through; nothing else to do here
  }
  /* USER CODE END 3 */
}

// System clock at boot: safe 16 MHz from HSI/2 * PLL x4 
void SystemClock_Config(void)
{
  RCC_OscInitTypeDef RCC_OscInitStruct = {0};
  RCC_ClkInitTypeDef RCC_ClkInitStruct = {0};
  RCC_PeriphCLKInitTypeDef PeriphClkInit = {0};

  RCC_OscInitStruct.OscillatorType = RCC_OSCILLATORTYPE_HSI;
  RCC_OscInitStruct.HSIState = RCC_HSI_ON;
  RCC_OscInitStruct.HSICalibrationValue = RCC_HSICALIBRATION_DEFAULT;
  RCC_OscInitStruct.PLL.PLLState = RCC_PLL_ON;
  RCC_OscInitStruct.PLL.PLLSource = RCC_PLLSOURCE_HSI_DIV2;
  RCC_OscInitStruct.PLL.PLLMUL = RCC_PLL_MUL4; /* 4 MHz * 4 = 16 MHz */
  if (HAL_RCC_OscConfig(&RCC_OscInitStruct) != HAL_OK) { Error_Handler(); }

  RCC_ClkInitStruct.ClockType = RCC_CLOCKTYPE_SYSCLK|RCC_CLOCKTYPE_HCLK
                              |RCC_CLOCKTYPE_PCLK1|RCC_CLOCKTYPE_PCLK2;
  RCC_ClkInitStruct.SYSCLKSource   = RCC_SYSCLKSOURCE_PLLCLK;
  RCC_ClkInitStruct.AHBCLKDivider  = RCC_SYSCLK_DIV1;
  RCC_ClkInitStruct.APB1CLKDivider = RCC_HCLK_DIV1;
  RCC_ClkInitStruct.APB2CLKDivider = RCC_HCLK_DIV1;
  if (HAL_RCC_ClockConfig(&RCC_ClkInitStruct, FLASH_LATENCY_0) != HAL_OK) { Error_Handler(); }

  PeriphClkInit.PeriphClockSelection = RCC_PERIPHCLK_ADC;
  PeriphClkInit.AdcClockSelection    = RCC_ADCPCLK2_DIV2;
  if (HAL_RCCEx_PeriphCLKConfig(&PeriphClkInit) != HAL_OK) { Error_Handler(); }
}

/* ADC: 6 channels */
static void MX_ADC1_Init(void)
{
  ADC_ChannelConfTypeDef sConfig = {0};

  hadc1.Instance = ADC1;
  hadc1.Init.ScanConvMode = ADC_SCAN_ENABLE;
  hadc1.Init.ContinuousConvMode = DISABLE;
  hadc1.Init.DiscontinuousConvMode = DISABLE;

  // use software start; we phase-lock in software 
  hadc1.Init.ExternalTrigConv = ADC_SOFTWARE_START;  

  hadc1.Init.DataAlign = ADC_DATAALIGN_RIGHT;
  hadc1.Init.NbrOfConversion = 6;
  if (HAL_ADC_Init(&hadc1) != HAL_OK) { Error_Handler(); }

  sConfig.SamplingTime = ADC_SAMPLETIME_239CYCLES_5;

  sConfig.Channel = ADC_CHANNEL_1;  sConfig.Rank = ADC_REGULAR_RANK_1; if (HAL_ADC_ConfigChannel(&hadc1, &sConfig) != HAL_OK) { Error_Handler(); }
  sConfig.Channel = ADC_CHANNEL_4;  sConfig.Rank = ADC_REGULAR_RANK_2; if (HAL_ADC_ConfigChannel(&hadc1, &sConfig) != HAL_OK) { Error_Handler(); }
  sConfig.Channel = ADC_CHANNEL_8;  sConfig.Rank = ADC_REGULAR_RANK_3; if (HAL_ADC_ConfigChannel(&hadc1, &sConfig) != HAL_OK) { Error_Handler(); }
  sConfig.Channel = ADC_CHANNEL_11; sConfig.Rank = ADC_REGULAR_RANK_4; if (HAL_ADC_ConfigChannel(&hadc1, &sConfig) != HAL_OK) { Error_Handler(); }
  sConfig.Channel = ADC_CHANNEL_10; sConfig.Rank = ADC_REGULAR_RANK_5; if (HAL_ADC_ConfigChannel(&hadc1, &sConfig) != HAL_OK) { Error_Handler(); }
  sConfig.Channel = ADC_CHANNEL_0;  sConfig.Rank = ADC_REGULAR_RANK_6; if (HAL_ADC_ConfigChannel(&hadc1, &sConfig) != HAL_OK) { Error_Handler(); }

  if (HAL_ADCEx_Calibration_Start(&hadc1) != HAL_OK) { Error_Handler(); }
}

// TIM2: dynamic 50 Hz PWM with ~2 µs tick, clock-agnostic 
static void MX_TIM2_Init(void)
{
  TIM_ClockConfigTypeDef sClockSourceConfig = {0};
  TIM_MasterConfigTypeDef sMasterConfig = {0};
  TIM_OC_InitTypeDef sConfigOC = {0};

  htim2.Instance = TIM2;

  // TIM2 kernel clock = PCLK1 * 2 if APB1 prescaler != 1 (F1 timers)
  uint32_t pclk1 = HAL_RCC_GetPCLK1Freq();
  uint32_t timclk = pclk1;
  if ((RCC->CFGR & RCC_CFGR_PPRE1) != RCC_CFGR_PPRE1_DIV1) timclk *= 2U;

  // target tick = 2 µs -> 500 kHz; period = 20 ms -> 10,000 ticks
  const uint32_t tick_hz = 500000U;
  uint32_t prescaler = (timclk + tick_hz/2U)/tick_hz; if (prescaler==0U) prescaler=1U; prescaler -= 1U;
  const uint32_t period = 10000U - 1U;

  htim2.Init.Prescaler         = (uint16_t)prescaler;
  htim2.Init.CounterMode       = TIM_COUNTERMODE_UP;
  htim2.Init.Period            = (uint16_t)period;
  htim2.Init.ClockDivision     = TIM_CLOCKDIVISION_DIV1;
  htim2.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_ENABLE;

  if (HAL_TIM_Base_Init(&htim2) != HAL_OK) { Error_Handler(); }

  sClockSourceConfig.ClockSource = TIM_CLOCKSOURCE_INTERNAL;
  if (HAL_TIM_ConfigClockSource(&htim2, &sClockSourceConfig) != HAL_OK) { Error_Handler(); }
  if (HAL_TIM_PWM_Init(&htim2) != HAL_OK) { Error_Handler(); }
	
	sConfigOC.OCMode       = TIM_OCMODE_PWM1;
  sConfigOC.Pulse        = 0;
  sConfigOC.OCPolarity   = TIM_OCPOLARITY_HIGH;
  sConfigOC.OCFastMode   = TIM_OCFAST_DISABLE;
  if (HAL_TIM_PWM_ConfigChannel(&htim2, &sConfigOC, TIM_CHANNEL_3) != HAL_OK) { Error_Handler(); }

  // enable CCR preload so CCR updates take effect on UEV
  __HAL_TIM_ENABLE_OCxPRELOAD(&htim2, TIM_CHANNEL_3);

  HAL_TIM_MspPostInit(&htim2);
}

/* USART2 */
static void MX_USART2_UART_Init(void)
{
  huart2.Instance = USART2;
  huart2.Init.BaudRate = 115200;
  huart2.Init.WordLength = UART_WORDLENGTH_8B;
  huart2.Init.StopBits = UART_STOPBITS_1;
  huart2.Init.Parity = UART_PARITY_NONE;
  huart2.Init.Mode = UART_MODE_TX_RX;
  huart2.Init.HwFlowCtl = UART_HWCONTROL_NONE;
  huart2.Init.OverSampling = UART_OVERSAMPLING_16;
  if (HAL_UART_Init(&huart2) != HAL_OK) { Error_Handler(); }
}

/* DMA & GPIO */
static void MX_DMA_Init(void)
{
  __HAL_RCC_DMA1_CLK_ENABLE();
  HAL_NVIC_SetPriority(DMA1_Channel1_IRQn, 0, 0);
  HAL_NVIC_EnableIRQ(DMA1_Channel1_IRQn);
}

static void MX_GPIO_Init(void)
{
  GPIO_InitTypeDef GPIO_InitStruct = {0};
  __HAL_RCC_GPIOC_CLK_ENABLE();
  __HAL_RCC_GPIOA_CLK_ENABLE();
  __HAL_RCC_GPIOB_CLK_ENABLE();

  HAL_GPIO_WritePin(GPIOA, GPIO_PIN_5, GPIO_PIN_RESET);
  GPIO_InitStruct.Pin   = GPIO_PIN_5;
  GPIO_InitStruct.Mode  = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull  = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(GPIOA, &GPIO_InitStruct);

  GPIO_InitStruct.Pin  = GPIO_PIN_8;
  GPIO_InitStruct.Mode = GPIO_MODE_INPUT;
  GPIO_InitStruct.Pull = GPIO_PULLUP;
  HAL_GPIO_Init(GPIOA, &GPIO_InitStruct);
}

// calibration sweep: go near 0° and 180°, average the Ist ADC, and remember the span
void Initial_Calibration(void) {
  PWM_SetFromAngle(&htim2, 0.0f);
  g_cmdPulse   = __HAL_TIM_GET_COMPARE(&htim2, TIM_CHANNEL_3);
  g_lastCmdDeg = 0.0f;
  HAL_Delay(800);

  int32_t sum0 = 0;
  for (int i = 0; i < 40; ++i) {
    if (useAssemblyADC) readADC(&hadc1,(uint32_t*)ADC_Values,6,&isADCFinished);
    else                readADC_c(&hadc1,(uint32_t*)ADC_Values,6,&isADCFinished);
    sum0 += ADC_Values[0];
    HAL_Delay(5);
  }
  int16_t raw0 = (int16_t)(sum0 / 40);

  PWM_SetFromAngle(&htim2, 180.0f);
  g_cmdPulse   = __HAL_TIM_GET_COMPARE(&htim2, TIM_CHANNEL_3);
  g_lastCmdDeg = 180.0f;
  HAL_Delay(800);

  int32_t sum180 = 0;
  for (int i = 0; i < 40; ++i){
    if (useAssemblyADC) readADC(&hadc1,(uint32_t*)ADC_Values,6,&isADCFinished);
    else                readADC_c(&hadc1,(uint32_t*)ADC_Values,6,&isADCFinished);
    sum180 += ADC_Values[0];
    HAL_Delay(5);
  }
  int16_t raw180 = (int16_t)(sum180 / 40);

  if (raw0 <= raw180){ iMin_Istwert = raw0;   iMax_Istwert = raw180; }
  else                { iMin_Istwert = raw180; iMax_Istwert = raw0;   }

  /* NEW: store endpoints so we can seed exact 0° during resets */
  g_cal_raw0   = raw0;
  g_cal_raw180 = raw180;

  PWM_SetFromAngle(&htim2, control_modes_neutral_deg());
  g_cmdPulse   = __HAL_TIM_GET_COMPARE(&htim2, TIM_CHANNEL_3);
  //g_lastCmdDeg = 90.0f;
  g_lastCmdDeg = control_modes_neutral_deg();
}

/* Clock helpers */

static void sendClockBanner(uint8_t prof){
  char msg[128];
  snprintf(msg, sizeof(msg),
           "CLK: profile=%u  SYS=%lu Hz  HCLK=%lu  PCLK1=%lu  PCLK2=%lu\r\n",
           (unsigned)prof,
           (unsigned long)HAL_RCC_GetSysClockFreq(),
           (unsigned long)HAL_RCC_GetHCLKFreq(),
           (unsigned long)HAL_RCC_GetPCLK1Freq(),
           (unsigned long)HAL_RCC_GetPCLK2Freq());
  sendUART(msg);
}

static uint32_t chooseAdcPrescaler(uint32_t pclk2_hz) {
  if (pclk2_hz / 2U <= 14000000U) return RCC_ADCPCLK2_DIV2;
  if (pclk2_hz / 4U <= 14000000U) return RCC_ADCPCLK2_DIV4;
  if (pclk2_hz / 6U <= 14000000U) return RCC_ADCPCLK2_DIV6;
  return RCC_ADCPCLK2_DIV8;
}

static bool EnableHSE(void) {
  RCC_OscInitTypeDef osc = {0};
  osc.OscillatorType = RCC_OSCILLATORTYPE_HSE;
  osc.HSEState       = RCC_HSE_ON;
  if (HAL_RCC_OscConfig(&osc) == HAL_OK) return true;

  osc.HSEState = RCC_HSE_BYPASS;
  return (HAL_RCC_OscConfig(&osc) == HAL_OK);
}

static bool ApplyClockProfile(uint8_t prof)
{
  if (prof < 1 || prof > 8) return false;
  HAL_StatusTypeDef st;

  RCC_OscInitTypeDef osc = {0};
  osc.OscillatorType      = RCC_OSCILLATORTYPE_HSI;
  osc.HSIState            = RCC_HSI_ON;
  osc.HSICalibrationValue = RCC_HSICALIBRATION_DEFAULT;
  osc.PLL.PLLState        = RCC_PLL_NONE;
  st = HAL_RCC_OscConfig(&osc);
  if (st != HAL_OK) return false;

  RCC_ClkInitTypeDef clk = {0};
  clk.ClockType      = RCC_CLOCKTYPE_SYSCLK|RCC_CLOCKTYPE_HCLK|RCC_CLOCKTYPE_PCLK1|RCC_CLOCKTYPE_PCLK2;
  clk.SYSCLKSource   = RCC_SYSCLKSOURCE_HSI;
  clk.AHBCLKDivider  = RCC_SYSCLK_DIV1;
  clk.APB1CLKDivider = RCC_HCLK_DIV1;
  clk.APB2CLKDivider = RCC_HCLK_DIV1;
  st = HAL_RCC_ClockConfig(&clk, FLASH_LATENCY_0);
  if (st != HAL_OK) return false;

  RCC_OscInitTypeDef osc_pll_off = {0};
  osc_pll_off.PLL.PLLState = RCC_PLL_OFF;
  if (HAL_RCC_OscConfig(&osc_pll_off) != HAL_OK) return false;

  bool haveHSE = EnableHSE();

  if (haveHSE) {
    if (prof == 1) {
      clk.SYSCLKSource   = RCC_SYSCLKSOURCE_HSE;
      clk.AHBCLKDivider  = RCC_SYSCLK_DIV1;
      clk.APB1CLKDivider = RCC_HCLK_DIV1;
      clk.APB2CLKDivider = RCC_HCLK_DIV1;
      if (HAL_RCC_ClockConfig(&clk, FLASH_LATENCY_0) != HAL_OK) return false;

      RCC_PeriphCLKInitTypeDef per = {0};
      per.PeriphClockSelection = RCC_PERIPHCLK_ADC;
      per.AdcClockSelection    = chooseAdcPrescaler(HAL_RCC_GetPCLK2Freq());
      return (HAL_RCCEx_PeriphCLKConfig(&per) == HAL_OK);
    }

    static const uint32_t mul_tbl[7] = {
      RCC_PLL_MUL2, RCC_PLL_MUL3, RCC_PLL_MUL4, RCC_PLL_MUL5,
      RCC_PLL_MUL6, RCC_PLL_MUL8, RCC_PLL_MUL9
    };
    uint32_t pllmul = mul_tbl[(uint32_t)(prof - 2)];

    RCC_OscInitTypeDef osc_hse_pll = {0};
    osc_hse_pll.OscillatorType = RCC_OSCILLATORTYPE_HSE;
    osc_hse_pll.HSEState       = RCC_HSE_ON;
    osc_hse_pll.PLL.PLLState   = RCC_PLL_ON;
    osc_hse_pll.PLL.PLLSource  = RCC_PLLSOURCE_HSE;
    osc_hse_pll.PLL.PLLMUL     = pllmul;
    if (HAL_RCC_OscConfig(&osc_hse_pll) != HAL_OK) return false;

    uint32_t sys = 0;
    switch (pllmul) {
      case RCC_PLL_MUL2: sys=16000000U; break;
      case RCC_PLL_MUL3: sys=24000000U; break;
      case RCC_PLL_MUL4: sys=32000000U; break;
      case RCC_PLL_MUL5: sys=40000000U; break;
      case RCC_PLL_MUL6: sys=48000000U; break;
      case RCC_PLL_MUL8: sys=64000000U; break;
      case RCC_PLL_MUL9: sys=72000000U; break;
      default:           sys=24000000U; break;
    }
    uint32_t flash_ws = (sys<=24000000U)?FLASH_LATENCY_0
                      : (sys<=48000000U)?FLASH_LATENCY_1 : FLASH_LATENCY_2;
    uint32_t apb1_div = (sys>36000000U)?RCC_HCLK_DIV2:RCC_HCLK_DIV1;

    clk.SYSCLKSource   = RCC_SYSCLKSOURCE_PLLCLK;
    clk.AHBCLKDivider  = RCC_SYSCLK_DIV1;
    clk.APB1CLKDivider = apb1_div;
    clk.APB2CLKDivider = RCC_HCLK_DIV1;
    if (HAL_RCC_ClockConfig(&clk, flash_ws) != HAL_OK) return false;

    RCC_PeriphCLKInitTypeDef per = {0};
    per.PeriphClockSelection = RCC_PERIPHCLK_ADC;
    per.AdcClockSelection    = chooseAdcPrescaler(HAL_RCC_GetPCLK2Freq());
    return (HAL_RCCEx_PeriphCLKConfig(&per) == HAL_OK);
  }

  if (prof == 1) {
    RCC_PeriphCLKInitTypeDef per = {0};
    per.PeriphClockSelection = RCC_PERIPHCLK_ADC;
    per.AdcClockSelection    = chooseAdcPrescaler(HAL_RCC_GetPCLK2Freq());
    HAL_RCCEx_PeriphCLKConfig(&per);
    sendUART("CLK: HSE not available, using HSI (max 64 MHz)\r\n");
    return true;
  }

  static const uint32_t mul_hsi[7] = {
    RCC_PLL_MUL4, RCC_PLL_MUL6, RCC_PLL_MUL8,
    RCC_PLL_MUL10, RCC_PLL_MUL12, RCC_PLL_MUL14,
    RCC_PLL_MUL16
  };
  uint32_t pllmul = mul_hsi[(uint32_t)(prof - 2)];

  RCC_OscInitTypeDef osc_hsi_pll = {0};
  osc_hsi_pll.OscillatorType = RCC_OSCILLATORTYPE_HSI;
  osc_hsi_pll.HSIState       = RCC_HSI_ON;
  osc_hsi_pll.PLL.PLLState   = RCC_PLL_ON;
  osc_hsi_pll.PLL.PLLSource  = RCC_PLLSOURCE_HSI_DIV2;  // 4 MHz
  osc_hsi_pll.PLL.PLLMUL     = pllmul;
  if (HAL_RCC_OscConfig(&osc_hsi_pll) != HAL_OK) return false;

  uint32_t sys = 4000000U * ((pllmul - RCC_PLL_MUL2) + 2U); // 16..64 MHz
  uint32_t flash_ws = (sys<=24000000U)?FLASH_LATENCY_0
                    : (sys<=48000000U)?FLASH_LATENCY_1 : FLASH_LATENCY_2;
  uint32_t apb1_div = (sys>36000000U)?RCC_HCLK_DIV2:RCC_HCLK_DIV1;

  clk.SYSCLKSource   = RCC_SYSCLKSOURCE_PLLCLK;
  clk.AHBCLKDivider  = RCC_SYSCLK_DIV1;
  clk.APB1CLKDivider = apb1_div;
  clk.APB2CLKDivider = RCC_HCLK_DIV1;
  if (HAL_RCC_ClockConfig(&clk, flash_ws) != HAL_OK) return false;

  RCC_PeriphCLKInitTypeDef per = {0};
  per.PeriphClockSelection = RCC_PERIPHCLK_ADC;
  per.AdcClockSelection    = chooseAdcPrescaler(HAL_RCC_GetPCLK2Freq());
  HAL_RCCEx_PeriphCLKConfig(&per);
  sendUART("CLK: HSE not available, using HSI (max 64 MHz)\r\n");
  return true;
}

static void StopPeripheralsBeforeClockChange(void) {
  // stop timer ISR first so it can't race the switch
  HAL_TIM_Base_Stop_IT(&htim2);
  HAL_TIM_PWM_Stop(&htim2, TIM_CHANNEL_3);

  // stop ADC/DMA
  HAL_ADC_Stop_DMA(&hadc1);

  // fully de-init USART so no RX IRQ fires in the middle
  HAL_UART_DeInit(&huart2);
}

// this is called by the OLED UI and by key handlers
void PID_RequestNeutralReset(void) { g_requestResetNeutral = true; }

static void RestartPeripheralsAfterClockChange(void) {
  // refresh HAL timing base
  SystemCoreClockUpdate();
  HAL_SYSTICK_Config(HAL_RCC_GetHCLKFreq()/1000U);
  HAL_SYSTICK_CLKSourceConfig(SYSTICK_CLKSOURCE_HCLK);
  HAL_NVIC_SetPriority(SysTick_IRQn, 0, 0);

  // re-init on new clocks
  MX_USART2_UART_Init();
  MX_TIM2_Init();     // CH3 PWM; CC2 timing kept harmless
  MX_ADC1_Init();     // software-start (phase-locked in software)
  MX_I2C1_Init();

  // quick OLED probe
  if (HAL_I2C_IsDeviceReady(&hi2c1, 0x7A, 2, 100) == HAL_OK) sendUART("OLED @0x3D OK\r\n");
  else if (HAL_I2C_IsDeviceReady(&hi2c1, 0x78, 2, 100) == HAL_OK) sendUART("OLED @0x3C OK\r\n");
  else sendUART("OLED not found\r\n");

  OLED_UI_Init();
  PWM_Start(&htim2);

  // resume base timer (used to latch CCR)
  HAL_TIM_Base_Start_IT(&htim2);
	
  // seed the latched compare
  g_cmdPulse = __HAL_TIM_GET_COMPARE(&htim2, TIM_CHANNEL_3);

  // restart RX-IT so Python keeps talking
  HAL_UART_Receive_IT(&huart2, uart_rx_buffer, 1);

  // rebase cycle timer so next delta isn’t huge
  timer_rebase();
}

static void ProcessPendingClockProfile(void) {
  uint8_t p = g_pendingClockProfile;
  if (!p) return;
  g_pendingClockProfile = 0;

  //  Stop peripherals that can race, but keep SysTick/IRQs running
  StopPeripheralsBeforeClockChange();

  // Do the clock change with SysTick alive (HAL timeouts work)
  bool ok = ApplyClockProfile(p);

  //  Re-initialize peripherals on the new clocks
  RestartPeripheralsAfterClockChange();

  if (ok) {
    sendClockBanner(p);
    sendModeBanner();
    g_requestResetNeutral = true;   // park + clean restart on new clocks
  } else {
    SystemClock_Config();           // back to baseline
    RestartPeripheralsAfterClockChange();
    sendUART("CLK: ERROR applying profile — reverted to baseline\r\n");
    sendClockBanner(0);
  }
}

/* Error handler */
void Error_Handler(void)
{
  __disable_irq();
  while (1) {
    HAL_GPIO_TogglePin(GPIOA, GPIO_PIN_5);
    HAL_Delay(100);
  }
}

#ifdef USE_FULL_ASSERT
void assert_failed(uint8_t *file, uint32_t line) { (void)file; (void)line; }
#endif
