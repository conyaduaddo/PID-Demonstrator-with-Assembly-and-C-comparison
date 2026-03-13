# Echtzeit-PID-Regelung_mit_analog_digitaler_Benutzeroberflaeche_und_Motorrueckmeldung

Real-time PID Control on STM32 with analog/digital UI and motor feedback

## Projektüberblick / Project Overview

This project runs a real-time PID controller on an **STM32F103 (Cortex-M3)**.
Actuator: **SG90 servo** (TIM2 CH3).
Feedback (Istwert): **geared potentiometer**.
Set-point (Sollwert) + gains **Kp/Ki/Kd**: analog potentiometers.
A **toggle switch** chooses **Tuning** (adjust gains) vs **Run** (closed loop).

Two interchangeable implementations can be switched **at runtime**:

* **C path** — portable reference
* **ASM path** — hand-optimized for teaching & perf comparison

A **Python live monitor** plots data in real time, can apply **clock profiles (8…72 MHz)**, and automates an **A/B test (C→ASM)**. It logs CSV for later analysis.

## Upgraded version

* **OLED UI (SSD1306, I²C)**

  * **TUNING screen**: shows Kp/Ki/Kd numerically + Soll/Ist numeric + two horizontal bars (S: / I:).
  * **RUN screen**: automatically performs **C for 15 s → ASM for 15 s**, with a live mini plot per phase.
  * **SUMMARY screen**: compact KPIs for both modes (**cycle mean (µs), RMS error (°), mean power (mW)**) plus **deltas** (ASM−C).
* **Fair switching** on device: when OLED switches C↔ASM it also requests the same **neutral reset** (servo to 0°, clear integral, re-prime ADC) as the UART path. So OLED-driven tests match Python-driven tests.
* **Host heartbeat & priority**

  * Python sends **`H` every ~200 ms**.
  * MCU treats host as **active** if a heartbeat arrived within **≤ 600 ms** (tolerates jitter).
  * When host is active, **Python is the boss** (A/B & plots); OLED does not auto-start its own A/B.
  * When heartbeats stop (> 600 ms), OLED regains control and runs its **own** C→ASM sequence the next time you enter **RUN**.
* **OLED address note**: many modules use **0x3C**. Set
  `#define SSD1306_I2C_ADDR (0x3C << 1)` in `ssd1306_conf.h` (or 0x3D if that’s your module).
* **PWM & control quality** (from previous fixes): TIM2 **CCR preload** (frame-latched updates), output **dead-band**, **D-term low-pass**, **slew-rate limit**, and integral freeze near zero/saturation to reduce servo chatter.

## Hardware

1. **STM32F103** board
2. **SG90** servo → **TIM2 CH3** (see your CubeMX pinout)
3. Pots: **Istwert** (feedback), **Sollwert**, **Kp**, **Ki**, **Kd**
4. **Toggle switch**: Tuning / Run (PA8 in the reference code; LED PA5)
5. **Power source switch**: USB / AKKU (SPDT)
6. **Charger Isolatiion switch**: (ON/OFF)(When on battery can be used, when off charging is done safely)
7. **USB-UART** @ **115200** baud
8. **SSD1306 OLED** I²C (SCL/SDA on your board’s I²C1 pins; typical PB6/PB7 on F103)
9. Breadboard + housing

**OLED wiring (typical 2.42" 128×64):**
VCC=3.3 V, GND=GND, SCL=I²C1 SCL, SDA=I²C1 SDA. External 4.7 k pull-ups recommended if the module doesn’t have them.

## Build & Flash (Keil / MDK-ARM)

1. Open the Keil project `*.uvprojx` in **µVision**.
2. Select target **PID_Demonstrator_Assembler**.
3. **Build**.
4. **Flash** via ST-Link.

UART is 115200 baud. The firmware prints banners like:

```
CLK: profile=8  SYS=72000000 Hz  HCLK=72000000  PCLK1=36000000  PCLK2=72000000
```

## Firmware behavior (switch, OLED, UART)

### Tuning vs Run (the physical switch)

* **TUNING** (switch high): LED **ON**. Servo goes neutral.

  * OLED shows **Kp/Ki/Kd** (big enough to read), numeric **Soll/Ist**, and two horizontal bars labeled **S:** and **I:**.
  * Adjust pots here.
* **RUN** (switch low): LED **OFF**. Integral resets fairly.

  * If **host inactive** (no heartbeat in the last ~600 ms): OLED runs **C 15 s → ASM 15 s**, then shows the **SUMMARY** page.
  * If **host active** (heartbeats present): OLED stays in UI mode and lets the **Python app** run A/B and plots.

### OLED screens (autonomous mode)

* **TUNING page** (always visible in TUNING).
* **C RUN (15 s)** → **ASM RUN (15 s)**: full-height live traces (Ist/Soll).
* **SUMMARY**: two mini plots + compact KPIs:

  ```
  C us: 148  R: 72  P: 186
  A us: 144  R: 82  P: 209
  
  ```

  

**Note:** entering **RUN** from TUNING always does a **neutral reset** first, just like the UART/host flow.

## Python Live Monitor

### Install

```bash
pip install pyserial matplotlib numpy
```

### Configure & run

Edit `PORT` in `host/main.py` (e.g., `COM4` on Windows or `/dev/ttyUSB0` on Linux), then run.

#### Run from PyCharm (if you prefer IDE)

1. Open the repo folder in PyCharm.
2. Create/select a virtualenv (PyCharm usually prompts). If not: Settings → Project → Python Interpreter → Add → Virtualenv.
3. Install dependencies:
   * Via the Interpreter window: Click `+`, search for `pyserial`, `matplotlib`, `numpy`, and install.
   * Or, in the PyCharm Terminal:
     ```bash
     pip install pyserial matplotlib numpy
     ```
4. Set the serial `PORT` in `host/main.py`.
5. Right-click `host/main.py` → Run 'main'.
6. If the plot doesn’t show, edit the run configuration and add an environment variable `MPLBACKEND=TkAgg`, then run again.

#### Run from Visual Studio Code

1. Open the repo folder in VS Code.
2. Select or create a virtualenv: `Ctrl+Shift+P` → “Python: Select Interpreter” (or “Create Environment”).
3. If created manually, activate it in the VS Code Terminal:
   * Windows:
     ```bash
     .\.venv\Scripts\Activate.ps1
     ```
   * Linux/macOS:
     ```bash
     source .venv/bin/activate
     ```
4. Install dependencies:
   ```bash
   pip install pyserial matplotlib numpy
   ```
5. Set `PORT` in `host/main.py`.
6. Run:
   * Open `host/main.py` → click Run Python File (green ▶ in top-right), or
   * Press `F5` (create a debug config when prompted).

### Keyboard controls

* **A** → switch device bundle to **ASM**
* **C** → switch device bundle to **C**
* **1..8** → clock profile (8..72 MHz; 72 MHz needs HSE)
* **M** → re-print mode banner
* **K** → re-print CLK banner
* **D** → one-shot ADC dump
* **T** → **A/B test** (C 15 s → ASM 15 s, with neutral reset in between)
* **Z** → toggle auto-zoom of cycle plot
* **+ / −** → change time window
* **S** → flush logs
* **Shift+N** → MCU Off
* **F** → Step Arm

### Heartbeat & priority

* The Python app sends **`H` every ~200 ms** to the MCU.
* The MCU considers the host **active** if the last heartbeat is **≤ 600 ms** old (this “slack” avoids flicker due to OS/USB **jitter**).
* While host is active, **OLED won’t auto-start** its own C→ASM run; use the Python UI to drive comparisons.
* When the Python app is closed or paused long enough, OLED regains control automatically on the next **RUN** entry.

### Logs produced

* `pid_live_*.csv` — full timeline (angles, K, power, cycle_us)
* `abtest_*.csv` — per-mode KPIs (cyc mean/std/p95/p99/max, misses, mean power, RMS error)
* `noncsv_*.log` — mode/clock banners & warnings
* `adc_dump_*.log` — optional raw ADC dumps (`D` key)

## Clock Profiles (UART 1..8)

| Key | SYSCLK | Source            | Notes                    |
| --- | ------ | ----------------- | ------------------------ |
| 1   | 8 MHz  | HSE direct / HSI  | PLL off                  |
| 2   | 16 MHz | HSE×2 / HSI/2×4   |                          |
| 3   | 24 MHz | HSE×3             |                          |
| 4   | 32 MHz | HSE×4             |                          |
| 5   | 40 MHz | HSE×5             |                          |
| 6   | 48 MHz | HSE×6             |                          |
| 7   | 64 MHz | HSE×8 / HSI (max) |                          |
| 8   | 72 MHz | HSE×9             | Requires **HSE** present |

Clock switching is guarded: switch to HSI + PLL-OFF, set FLASH wait-states & APB prescalers, re-init peripherals (UART/TIM/ADC/I²C), `timer_rebase()`, print the CLK banner, then request a **neutral reset** so comparisons are fair.

## Configuration

* **OLED I²C address**: set in `Lib/ssd1306/ssd1306_conf.h`
  Most modules are **0x3C** but some can be **0x3D**→

  ```c
  #define SSD1306_I2C_ADDR   (0x3C << 1)
  ```

  If your module is 0x3D, use `(0x3D << 1)`.
* **I²C speed**: 100 kHz is fine for SSD1306.
* **Fonts**: The UI uses **Font_6x8** (fits better on 128×64).
* **Switch/LED pins**: see `MX_GPIO_Init()` in `main.c` (PA8 switch, PA5 LED in the reference).

## How to run comparisons (C vs ASM, 8→72 MHz)

1. **Safety**: servo on stable 5 V; grounds common with MCU.
2. **Tune**: put switch to **TUNING**, adjust Kp/Ki/Kd for a decent step.
3. **Run**: switch to **RUN** — gains held constant, neutral reset happens.
4. **Optional clock**: press **1** (8 MHz) … **8** (72 MHz).
5. **A/B**:

   * With **Python active**: press **T** in the plot window.
   * **Without Python**: the **OLED** runs **C 15 s → ASM 15 s** automatically and shows the **SUMMARY**.

Check KPIs:

* **CPU load**: cycle mean/std/p95/max, **deadline** misses (10 ms loop → 10 000 µs).
* **Control quality**: **RMS error** (deg).
* **Energy**: **mean power** (mW).

## Troubleshooting

* **OLED blank**

  * Confirm `SSD1306_I2C_ADDR` (0x3C vs 0x3D).
  * Check VCC/GND and SDA/SCL wiring, pull-ups, and that `MX_I2C1_Init()` runs.
  * Try a simple I²C probe or `HAL_I2C_IsDeviceReady()` logs (the firmware prints which address answered after clock switches).

* **Servo doesn’t move**

  * Verify TIM2 CH3 pin per your config (and that `HAL_TIM_MspPostInit()` configured the GPIO).
  * Ensure 5 V supply can source the servo current.

* **OLED shows SUMMARY when re-entering RUN**

  * That is the previous result. Toggling back to **TUNING** clears internal phase state; entering **RUN** again will start a **fresh** C→ASM sequence (or yield to Python if heartbeats are present).

* **Python not taking priority**

  * Check the **port** and that Python is sending the **heartbeat**.
  * The MCU considers host active only if a heartbeat arrived within **≤ 600 ms**.

## License / Credits

* SSD1306 driver by **afiskon** (MIT-style).
* Echtzeit-PID-Regelung_mit_analoger_Benutzeroberflaeche_und_Motorrueckmeldung von Noah Kasten