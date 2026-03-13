#!/usr/bin/env python3
"""
Live PID monitor with:
 - robust parsing (handles glued/partial CSV),
 - per-mode live stats,
 - dynamic cycle-plot zoom (deadline off-scale note),
 - buttons/keys (ASM/C/Dump),
 - RAW ADC logging,
 - Comparison test runner (C 20s -> ASM 20s), re-runnable,
 - CLK banner parsing (SYS/HCLK/PCLK1/PCLK2 display under title),
 - Heartbeat (host-initiated): PC sends 'H' every HEARTBEAT_PERIOD_S while running.

(Settle-time code removed, but the summary image after a Comparison run is restored.)
"""

import os
import serial, csv, re, threading, time
import numpy as np
import matplotlib
import matplotlib.pyplot as plt
import matplotlib.animation as animation
from matplotlib.widgets import Button
from collections import deque
from datetime import datetime

# ===== Option A: Unicode-friendly font fallbacks =====
matplotlib.rcParams['font.family'] = 'sans-serif'
matplotlib.rcParams['font.sans-serif'] = [
    'DejaVu Sans', 'Segoe UI Symbol', 'Noto Sans', 'Noto Sans Symbols', 'Arial Unicode MS'
]

# ===================== USER SETTINGS =====================
PORT = "COM5"
BAUD = 115200
SER_TIMEOUT_S = 0.2

TIME_WINDOW_S = 10.0
SAMPLE_DEADLINE_US = 10_000          # 10 ms
COMP_DURATION_S = 20.0               # per-mode window for Comparison

SAVE_DIR = "."
PRINT_NONCSV = False
PRINT_ADC_LOG = False
DEBUG_KEYS = False
READ_CHUNK_MAX = 8192
HEARTBEAT_PERIOD_S = 0.5
# send 'H' every 0.5s

SHOW_CYCLE_POWER = False
# =========================================================

# --- phase warm-up and post-bundle ignore durations ---
PHASE_WARMUP_S = 0.60
BUNDLE_IGNORE_S = 0.40

os.makedirs(SAVE_DIR, exist_ok=True)

# --- Serial ---
ser = serial.Serial(PORT, BAUD, timeout=SER_TIMEOUT_S)
ser.reset_input_buffer()

# ---- Thread-safe TX helper ----
SERIAL_LOCK = threading.Lock()
def tx(b: bytes):
    try:
        with SERIAL_LOCK:
            ser.write(b)
            ser.flush()
    except Exception:
        pass

# Ask the device to print clocks/mode immediately so we learn HCLK
tx(b'k')  # clock banner
tx(b'm')  # mode banner


# --- Heartbeat (host-initiated) ---
_running = True
def _heartbeater():
    while _running:
        try:
            tx(b'H')
        except Exception:
            pass
        time.sleep(HEARTBEAT_PERIOD_S)

hb_thread = threading.Thread(target=_heartbeater, daemon=True)
hb_thread.start()

# --- Data buffers ---
t_rel      = deque(maxlen=200000)
soll       = deque(maxlen=200000)
ist        = deque(maxlen=200000)
power_mW   = deque(maxlen=200000)
cyc_us     = deque(maxlen=200000)
mode_hist  = deque(maxlen=200000)  # "C" or "ASM"

last_kp = last_ki = last_kd = 0.0

# --- Step-Arm detection and collection state ---
STEP_TARGET_DEG = 150.0
STEP_TOL_DEG = 3.0
STEP_MIN_DURATION_MS = 2000  # at least 2 s after step

step_state = "IDLE"   # IDLE → ARMED → COLLECTING → IDLE
buf_t, buf_ist = [], []
first_cross_time_ms = None

class Stats:
    def __init__(self):
        self.cyc = []
        self.pwr = []
        self.deadline_miss = 0

stats_C = Stats()
stats_ASM = Stats()

host_mode = "C"
device_mode_seen = ""               # "C"/"ASM" if firmware prints banner
clk_info = ""    # parsed from "CLK: profile=... SYS=... HCLK=... PCLK1=... PCLK2=..."
hclk_hz = 0.0
_last_clk_poll = 0.0   # last time we asked the device for clocks
CLK_POLL_PERIOD = 1.0  # how often to ask until we learn it (seconds)
last_banner_text = ""
device_run_state = "UNKNOWN"  # "RUN", "TUNING", or "UNKNOWN"

# device bundle + per-module tracking and pending ack
device_bundle = ""      # "ASM"/"C" when BUNDLE=... seen
dev_pid = dev_pwm = dev_adc = dev_timer = ""  # per-module states
pending_bundle = None   # "ASM"/"C" we requested
bundle_deadline = 0.0   # monotonic time when we give up waiting
bundle_next_poll = 0.0
_last_mode_cmd = b""    # remember last 'a'/'c' we sent (for possible resend)

# --- Logging ---
ts = datetime.now().strftime("%Y%m%d_%H%M%S")
log_path        = f"{SAVE_DIR}/pid_live_{ts}.csv"
noncsv_log_path = f"{SAVE_DIR}/noncsv_{ts}.log"
adc_log_path    = f"{SAVE_DIR}/adc_dump_{ts}.log"

log_file = open(log_path, "w", newline="")
csv_writer = csv.writer(log_file)
csv_writer.writerow(["t_rel_s","t_ms_raw","soll_deg","ist_deg","Kp","Ki","Kd","power_mW","cycle_us","mode"])

noncsv_log = open(noncsv_log_path, "w", encoding="utf-8")
adc_log    = open(adc_log_path, "w", encoding="utf-8")

# --- Parser state ---
rx_buf = ""
pending_vals = []
start_time_ref = None

_last_raw_t = None  # seconds from firmware (t_ms/1000)
_drop_until_monotime = 0.0  # optional small ignore window after CLK:
_insert_graph_gap = False
_post_bundle_ignore_until = 0.0  # ignore samples briefly after bundle change

# ---------- Figure ----------
fig = plt.figure(figsize=(12, 8))
gs = fig.add_gridspec(5, 1, height_ratios=[2, 1, 1, 0.16, 0.12], hspace=0.35)

# Make the angle plot tall by spanning the first three rows
ax_angle = fig.add_subplot(gs[0:3, 0])

# Keep cycle/power axes (needed for artists), but hide them in live view
ax_cycle = fig.add_subplot(gs[1, 0], sharex=ax_angle)
ax_power = fig.add_subplot(gs[2, 0], sharex=ax_angle)
ax_cycle.set_visible(SHOW_CYCLE_POWER)
ax_power.set_visible(SHOW_CYCLE_POWER)

ax_ctrl  = fig.add_subplot(gs[3, 0])
ax_comp  = fig.add_subplot(gs[4, 0])

(line_soll,) = ax_angle.plot([], [], label="Soll (°)")
(line_ist,)  = ax_angle.plot([], [], label="Ist (°)")
ax_angle.set_ylabel("Winkel (°)")
ax_angle.set_ylim(-5, 185)
ax_angle.grid(True, linestyle="-", alpha=0.3)
ax_angle.legend(loc="upper left")

# Create cycle/power artists as before (they’ll just be hidden)
(line_cycle,) = ax_cycle.plot([], [], label="Cycle (µs)")
miss_scat = ax_cycle.scatter([], [], s=20, marker="x", label="Deadline miss")
deadline_line = ax_cycle.axhline(SAMPLE_DEADLINE_US, linestyle="--", linewidth=1, label="Deadline")
deadline_note = ax_cycle.text(0.99, 0.98, "", transform=ax_cycle.transAxes,
                              ha="right", va="top",
                              bbox=dict(facecolor="white", alpha=0.8, boxstyle="round"))
ax_cycle.set_ylabel("Zyklus (µs)")
ax_cycle.grid(True, linestyle="-", alpha=0.3)
ax_cycle.legend(loc="upper left")

(line_power,) = ax_power.plot([], [], label="Power (mW)")
ax_power.set_ylabel("Leistung (mW)")
ax_power.set_xlabel("Zeit (s)")
ax_power.grid(True, linestyle="-", alpha=0.3)
ax_power.legend(loc="upper left")

# ---------- Buttons ----------
ax_ctrl.axis("off")
btn_ax_asm  = fig.add_axes([0.12, 0.14, 0.08, 0.05])
btn_ax_c    = fig.add_axes([0.22, 0.14, 0.08, 0.05])
btn_ax_dump = fig.add_axes([0.32, 0.14, 0.12, 0.05])
btn_ax_run  = fig.add_axes([0.46, 0.14, 0.16, 0.05])
btn_asm  = Button(btn_ax_asm,  "ASM")
btn_c    = Button(btn_ax_c,    "C")
btn_dump = Button(btn_ax_dump, "Dump ADC")
btn_run  = Button(btn_ax_run,  "Start Comparison")

def set_host_mode(new_mode: str):
    global host_mode, pending_bundle, bundle_deadline, bundle_next_poll, _last_mode_cmd
    nm = (new_mode or "").upper()
    if nm not in ("C", "ASM"):
        return
    host_mode = nm
    _last_mode_cmd = b"a" if nm == "ASM" else b"c"
    tx(_last_mode_cmd)
    # start a short "ack window" and poll for the banner
    pending_bundle = nm
    now = time.monotonic()
    bundle_deadline = now + 1.0
    bundle_next_poll = now + 0.2
    tx(b"m")  # ask immediately once for PID/PWM/ADC/TIMER banner

def on_click_asm(event):  set_host_mode("ASM")
def on_click_c(event):    set_host_mode("C")
def on_click_dump(event): tx(b"d")
def on_click_run(event):  start_comparison()

btn_asm.on_clicked(on_click_asm)
btn_c.on_clicked(on_click_c)
btn_dump.on_clicked(on_click_dump)
btn_run.on_clicked(on_click_run)

# --- Comparison runner UI (status text lives here) ---
ax_comp.axis("off")
comp_status = ax_comp.text(0.01, 0.5, "Comparison: idle (press T or click button)",
                           transform=ax_comp.transAxes, fontsize=11,
                           va="center", ha="left",
                           bbox=dict(facecolor="white", alpha=0.9, boxstyle="round"))

# ---------- Helpers ----------
def step_metrics(t, ist, target=150.0, tol_deg=3.0):
    """Compute step-response metrics (rise time, overshoot, settling time)."""
    t = np.asarray(t, dtype=float)
    y = np.asarray(ist, dtype=float)
    if t.size < 5:
        return None

    # Rise time (10→90%)
    y10, y90 = 0.1 * target, 0.9 * target
    try:
        t10 = t[np.where(y >= y10)[0][0]]
        t90 = t[np.where(y >= y90)[0][0]]
        rise = t90 - t10
    except IndexError:
        rise = None

    overshoot = float(np.max(y) - target)

    # Settling time: when signal enters ±tol_deg band and stays there
    band = np.abs(y - target) <= tol_deg
    settle = None
    if np.any(~band):
        last_out = np.max(np.where(~band)[0])
        if last_out + 1 < len(t):
            settle = t[last_out + 1] - t[0]

    return {"rise_time_ms": rise, "overshoot_deg": overshoot, "settling_time_ms": settle}
# Bench state (per-phase CPU-cycle results)
class Bench:
    def __init__(self):
        self.data = {}   # {"PID":340, "PWM":17, "ADC":510, "TIMER":61}
    def set(self, key, cyc): self.data[key] = float(cyc)
    def get(self, key, default=float("nan")): return self.data.get(key, default)

bench_C   = Bench()
bench_ASM = Bench()
_current_phase = None   # "C" or "ASM"

bench_names = ("PID","PWM","ADC","TIMER")
bench_cmd = {"PID": b"I", "PWM": b"O", "ADC": b"S", "TIMER": b"J"}
_bench_rr_idx = {"C": 0, "ASM": 0}  # which bench to poll next per phase
_bench_pending = {"C": set(), "ASM": set()}
_last_bench_tx = {"C": 0.0, "ASM": 0.0}
BENCH_RESEND_PERIOD = 0.5  # seconds
BENCH_SAMPLE_PERIOD = 0.10  # NEW: periodic sampling while a phase is running
_last_bench_sample_tx = {"C": 0.0, "ASM": 0.0}

def _trigger_benches_for(mode: str):
    mode = (mode or "").upper()
    if mode not in ("C","ASM"):
        return
    tgt = bench_ASM if mode == "ASM" else bench_C
    for k in bench_names:
        tgt.data.pop(k, None)
    _bench_pending[mode] = set(bench_names)  # mark all as pending

    # PATCH: kick off by polling exactly ONE bench (round-robin),
    # instead of flooding I/O/S/J which gets overwritten in g_req.
    try:
        i = _bench_rr_idx[mode] % len(bench_names)
        name = bench_names[i]
        tx(bench_cmd[name])
        _last_bench_tx[mode] = time.monotonic()
    except Exception:
        pass


bench_re = re.compile(r'^bench\s+([a-z_]+)\s*:\s*([0-9]+)\s*cyc', re.I)

# --- NEW: bench sample series + helpers ---
bench_samples = {"C": {k: [] for k in ("PID","PWM","ADC","TIMER")},
                 "ASM": {k: [] for k in ("PID","PWM","ADC","TIMER")}}

def _reset_bench_samples(phase):
    if phase in bench_samples:
        for k in bench_samples[phase]:
            bench_samples[phase][k].clear()

def _push_bench_sample(phase, name, cyc_value):
    # PATCH (C): store time-stamped bench samples as (t_rel, value)
    if phase in bench_samples and name in bench_samples[phase]:
        try:
            t_now = (t_rel[-1] if t_rel else 0.0)
            bench_samples[phase][name].append((t_now, float(cyc_value)))
        except Exception:
            pass

def _series_stats(x):
    if not x:
        return {"mean": None, "std": None, "p95": None, "p99": None, "max": None, "rms": None, "n": 0}
    arr = np.array(x, dtype=float)
    return {
        "mean": float(np.mean(arr)),
        "std":  float(np.std(arr, ddof=0)),
        "p95":  float(np.percentile(arr, 95)),
        "p99":  float(np.percentile(arr, 99)),
        "max":  float(np.max(arr)),
        "rms":  float(np.sqrt(np.mean(arr**2))),
        "n":    int(arr.size),
    }

def _cyc_to_us_or_empty(v):
    try:
        return (float(v) * 1e6 / hclk_hz) if (hclk_hz and np.isfinite(v)) else ""
    except Exception:
        return ""
# PATCH (C): pull bench values that fall inside a phase window [t0, t1]
def _bench_window_series(mode: str, name: str, t0: float, t1: float):
    ser = bench_samples.get(mode, {}).get(name, [])
    # Backward compatibility: if old runs still have plain floats, just return them all.
    if ser and not isinstance(ser[0], tuple):
        return list(ser)
    # Filter by time for (t, v) tuples
    return [v for (t, v) in ser if t0 <= t <= t1]

# PATCH (A): truncate two lists to equal length (in-place style, but return copies)
def _equalize_pair(a_list, b_list):
    n = min(len(a_list), len(b_list))
    return a_list[:n], b_list[:n]

# --- NEW: actuator activity & energy metrics -------------------------------
def activity_index(t, angle):
    """Average absolute angular speed over the window (deg/s).
       Computed as ∫|dθ/dt| dt / window_length."""
    t = np.asarray(t, float); a = np.asarray(angle, float)
    if t.size < 2: return float("nan")
    dt = np.diff(t)
    v  = np.abs(np.diff(a)) / np.maximum(dt, 1e-6)  # deg/s
    return float(np.trapezoid(v, t[1:]) / (t[-1] - t[0]))

def energy_over_window(t, p_mW):
    """Electrical energy over the window in millijoules (mJ).
       ∫ P(t) dt with P in mW gives mW·s = mJ."""
    t = np.asarray(t, float); p = np.asarray(p_mW, float)
    if t.size < 2: return float("nan")
    return float(np.trapezoid(p, t))
# --------------------------------------------------------------------------

def handle_banner(line: str):
    global last_banner_text, device_mode_seen, clk_info, device_run_state
    global device_bundle, dev_pid, dev_pwm, dev_adc, dev_timer, pending_bundle
    global _insert_graph_gap, _post_bundle_ignore_until
    global hclk_hz
    if not line.endswith("\n"): line += "\n"
    noncsv_log.write(line); noncsv_log.flush()
    if PRINT_NONCSV: print(line, end="")
    last_banner_text = line.strip()
    low = last_banner_text.lower()
    # Step-arm banner → arm Python side too
    if "step" in low and "armed" in low:
        global step_state, buf_t, buf_ist, first_cross_time_ms
        step_state = "ARMED"
        buf_t = []
        buf_ist = []
        first_cross_time_ms = None
        print("[STEP] armed — waiting for 10% crossing...")

    # capture "BENCH ..." lines
    m_bench = bench_re.match(low)
    if m_bench:
        name = m_bench.group(1).upper()
        cyc  = float(m_bench.group(2))
        target = bench_ASM if (_current_phase == "ASM") else bench_C
        if name == "ADC_SETUP": name = "ADC"
        if name in ("DWT","DWT_TIMER"): name = "TIMER"
        target.set(name, cyc)
        # NEW: also append to series for current phase
        if _current_phase in ("C", "ASM"):
            _push_bench_sample(_current_phase, name, cyc)
        try:
            cur_mode = "ASM" if (_current_phase == "ASM") else "C"
            if name in _bench_pending.get(cur_mode, set()):
                _bench_pending[cur_mode].discard(name)
        except Exception:
            pass
        return

    # per-module states
    for k, v in re.findall(r'\b(pid|pwm|adc|timer|tim)\s*=\s*(asm|c)\b', low):
        vv = v.upper()
        if k == 'pid':   dev_pid = vv
        elif k == 'pwm': dev_pwm = vv
        elif k == 'adc': dev_adc = vv
        elif k in ('timer', 'tim'): dev_timer = vv

    # heartbeat/state lines: "H:RUN" / "H:TUNING"
    if low.startswith("h:") or low.startswith("state:"):
        if "run" in low:    device_run_state = "RUN"
        elif "tune" in low: device_run_state = "TUNING"

    if "bundle=asm" in low or "pid=asm" in low or "pwm=asm" in low or "adc=asm" in low:
        device_mode_seen = "ASM"
    elif "bundle=c" in low or "pid=c" in low or "pwm=c" in low or "adc=c" in low:
        device_mode_seen = "C"

    # Clock banner
    if last_banner_text.startswith("CLK:"):
        try:
            m = re.search(r"CLK:\s*profile=(\d+)\s+SYS=(\d+)\s*Hz\s+HCLK=(\d+)\s+PCLK1=(\d+)\s+PCLK2=(\d+)", last_banner_text)
            if m:
                prof, sys, h, p1, p2 = m.groups()
                hclk_hz = float(h)
                clk_info = (f"CLK p{prof}: "
                            f"SYS={int(sys)/1e6:.0f} MHz  "
                            f"HCLK={int(h)/1e6:.0f}  "
                            f"PCLK1={int(p1)/1e6:.0f}  "
                            f"PCLK2={int(p2)/1e6:.0f}")
        except Exception:
            pass

    # Authoritative bundle
    if "bundle=asm" in low:
        _insert_graph_gap = True
        _post_bundle_ignore_until = time.monotonic() + BUNDLE_IGNORE_S
        device_bundle = "ASM"
        pending_bundle = None
    elif "bundle=c" in low:
        _insert_graph_gap = True
        _post_bundle_ignore_until = time.monotonic() + BUNDLE_IGNORE_S
        device_bundle = "C"
        pending_bundle = None

    if "pid=asm"   in low: dev_pid   = "ASM"
    if "pid=c"     in low: dev_pid   = "C"
    if "pwm=asm"   in low: dev_pwm   = "ASM"
    if "pwm=c"     in low: dev_pwm   = "C"
    if "adc=asm"   in low: dev_adc   = "ASM"
    if "adc=c"     in low: dev_adc   = "C"
    if "timer=asm" in low or "tim=asm" in low: dev_timer = "ASM"
    if "timer=c"   in low or "tim=c"   in low: dev_timer = "C"

    if device_bundle:
        device_mode_seen = device_bundle

def handle_adc_dump(line: str):
    if not line.endswith("\n"): line += "\n"
    adc_log.write(line); adc_log.flush()
    if PRINT_ADC_LOG: print(line, end="")

def append_stats(mode: str, cyc_val: float, pwr_val: float):
    st = stats_ASM if mode == "ASM" else stats_C
    st.cyc.append(cyc_val)
    st.pwr.append(pwr_val)
    if cyc_val > SAMPLE_DEADLINE_US:
        st.deadline_miss += 1

def compute_mode_stats_text():
    def fmt(st: Stats, name: str):
        if st.cyc:
            cyc_mean = float(np.mean(st.cyc))
            cyc_max  = float(np.max(st.cyc))
        else:
            cyc_mean = cyc_max = float('nan')
        pwr_mean = float(np.mean(st.pwr)) if st.pwr else float('nan')
        return (f"{name}:  ⌀cyc={cyc_mean:,.0f}µs  max={cyc_max:,.0f}µs  "
                f"miss={st.deadline_miss}  ⌀P={pwr_mean:,.1f}mW")
    return fmt(stats_C, "C") + "\n" + fmt(stats_ASM, "ASM")

def all_modules_in(target: str) -> bool:
    t = (target or "").upper()
    return (dev_pid == t and dev_pwm == t and dev_adc == t and dev_timer == t)

num_regex = re.compile(r'[-+]?\d+(?:\.\d+)?')
def extract_numbers(text: str):
    try: return [float(x) for x in num_regex.findall(text)]
    except Exception: return []

def consume_line(line: str):
    global pending_vals, _insert_graph_gap, _drop_until_monotime, start_time_ref
    out_rows = []
    raw = line.rstrip("\r\n")
    low = raw.lower().strip()

    # Any alphabetic char => not CSV
    if re.search(r"[a-z]", low):
        if low.startswith("adc:"):
            handle_adc_dump(raw + "\n")
        else:
            handle_banner(raw + "\n")

        pending_vals = []  # drop any glued numbers

        if low.startswith("clk:"):
            _insert_graph_gap = True
            _drop_until_monotime = time.monotonic() + 0.50
        return out_rows

    vals = extract_numbers(raw)
    if not vals: return out_rows

    vals = pending_vals + vals
    take = (len(vals) // 8) * 8
    for i in range(0, take, 8):
        out_rows.append(tuple(vals[i:i+8]))
    pending_vals = vals[take:]
    return out_rows

def process_rows(rows):
    global start_time_ref, last_kp, last_ki, last_kd, _insert_graph_gap, _last_raw_t, _drop_until_monotime
    for (t_ms, s_deg, i_deg, Kp, Ki, Kd, p_mW, c_us) in rows:

        if time.monotonic() < _drop_until_monotime:
            continue
        if time.monotonic() < _post_bundle_ignore_until:
            continue

        last_kp, last_ki, last_kd = Kp, Ki, Kd
        t_s = t_ms / 1000.0

        if _last_raw_t is not None and t_s < _last_raw_t - 0.05:
            start_time_ref = None
        _last_raw_t = t_s

        if start_time_ref is None:
            start_time_ref = t_s
        tr = t_s - start_time_ref

        # insert a single NaN gap after a CLK banner or bundle gap request
        if _insert_graph_gap and len(t_rel) > 0:
            tr_gap = t_rel[-1] + 1e-9
            t_rel.append(tr_gap)
            soll.append(float("nan"))
            ist.append(float("nan"))
            power_mW.append(float("nan"))
            cyc_us.append(float("nan"))
            mode_hist.append(host_mode)
            _insert_graph_gap = False

        t_rel.append(tr);  soll.append(s_deg);  ist.append(i_deg)
        power_mW.append(p_mW);  cyc_us.append(c_us);  mode_hist.append(host_mode)

        csv_writer.writerow([f"{tr:.6f}", f"{t_ms:.3f}", f"{s_deg:.3f}", f"{i_deg:.3f}",
                             f"{Kp:.5f}", f"{Ki:.5f}", f"{Kd:.5f}",
                             f"{p_mW:.3f}", f"{c_us:.3f}", host_mode])
        append_stats(host_mode, c_us, p_mW)

    # --- Step-Arm capture logic ----------------------------------------
    global step_state, buf_t, buf_ist, first_cross_time_ms
    t_ms = t_ms  # already defined above

    if step_state == "ARMED":
        if i_deg >= 0.1 * STEP_TARGET_DEG:
            step_state = "COLLECTING"
            first_cross_time_ms = t_ms
            buf_t = [0.0]
            buf_ist = [i_deg]

    elif step_state == "COLLECTING":
        buf_t.append(t_ms - first_cross_time_ms)
        buf_ist.append(i_deg)

        # Stop when enough time has passed and we’re within the tolerance band
        long_enough = buf_t[-1] >= STEP_MIN_DURATION_MS
        in_band_now = abs(i_deg - STEP_TARGET_DEG) <= STEP_TOL_DEG
        if long_enough and in_band_now:
            res = step_metrics(buf_t, buf_ist, STEP_TARGET_DEG, STEP_TOL_DEG)
            if res:
                print(
                    f"[METRICS] Rise={res['rise_time_ms']:.0f} ms, "
                    f"Overshoot={res['overshoot_deg']:.2f}°, "
                    f"Settle={res['settling_time_ms'] if res['settling_time_ms'] is not None else '—'} ms"
                )

                mean_power = np.mean(list(power_mW)[-len(buf_t):])
                print(f"[METRICS] Mean Power during step = {mean_power:.2f} mW")

                # Compute mean power + energy over the captured step window
                p_tail = np.array(list(power_mW)[-len(buf_t):], dtype=float)
                t_sec = np.array(buf_t, dtype=float) / 1000.0
                mean_power = float(np.mean(p_tail))
                energy_mJ = float(np.trapezoid(p_tail, t_sec))  # mW * s = mJ

                print(f"[METRICS] Mean Power during step = {mean_power:.2f} mW, Energy = {energy_mJ:.1f} mJ")

                # Write to SAVE_DIR/step_metrics_log.csv with a header
                step_csv = os.path.join(SAVE_DIR, "step_metrics_log.csv")
                need_header = (not os.path.exists(step_csv)) or (os.path.getsize(step_csv) == 0)

                with open(step_csv, "a", newline="") as f:
                    w = csv.writer(f)
                    if need_header:
                        w.writerow([
                            "timestamp", "mode", "target_deg",
                            "rise_ms", "overshoot_deg", "settle_ms",
                            "mean_power_mW", "energy_mJ"
                        ])
                    rise_ms = res['rise_time_ms']
                    settle_ms = res['settling_time_ms']
                    w.writerow([
                        datetime.now().isoformat(timespec="seconds"),
                        host_mode, STEP_TARGET_DEG,
                        "" if rise_ms is None else f"{rise_ms:.1f}",
                        f"{res['overshoot_deg']:.3f}",
                        "" if settle_ms is None else f"{settle_ms:.1f}",
                        f"{mean_power:.2f}",
                        f"{energy_mJ:.1f}",
                    ])
                print(f"(logged step metrics to {step_csv})")

            else:
                print("[METRICS] insufficient data for step metrics")

            # Reset
            step_state = "IDLE"
            buf_t.clear()
            buf_ist.clear()
    # --------------------------------------------------------------------


# ---- Cycle-plot zoom ----
zoom_auto = True
def apply_cycle_ylim(cyc_window: np.ndarray):
    if len(cyc_window) == 0: return
    maxc = float(np.max(cyc_window))
    if zoom_auto:
        if maxc < 0.5 * SAMPLE_DEADLINE_US:
            ax_cycle.set_ylim(0, max(200.0, 1.5 * maxc))
            deadline_line.set_visible(False)
            deadline_note.set_text(f"Deadline = {SAMPLE_DEADLINE_US/1000:.1f} ms (off-scale)")
        else:
            ax_cycle.set_ylim(0, 1.1 * SAMPLE_DEADLINE_US)
            deadline_line.set_visible(True)
            deadline_note.set_text("")
    else:
        ax_cycle.set_ylim(0, 1.1 * SAMPLE_DEADLINE_US)
        deadline_line.set_visible(True)
        deadline_note.set_text("")

# ---------- Comparison test runner ----------

def set_phase(which):
    global _current_phase
    _current_phase = which  # "C" or "ASM" or None

def request_benches_blocking(timeout_s=0.60):
    for _ in range(2):
        tx(b'I'); tx(b'O'); tx(b'S'); tx(b'J')
    t_end = time.monotonic() + float(timeout_s)
    while time.monotonic() < t_end:
        time.sleep(0.05)

class CompRunner:
    def __init__(self, dur_s=20.0):
        self.dur = float(dur_s)
        self.reset()
    def reset(self):
        self.state = "IDLE"
        self.t0 = None
        self.win = {}
        self.msg = "Comparison: idle (press T or click button)"
        self._last_poll = 0.0
        self.ready_at = None

    def start(self):
        # Ask for an immediate heartbeat so we learn RUN/TUNING now.
        tx(b'H')
        self.state = "WAIT_RUN"
        self.msg = "Comparison: checking RUN/TUNING status… (flip switch to RUN)"
        self._last_poll = 0.0

    def step(self):
        mono = time.monotonic()

        if self.state == "WAIT_RUN":
            # Gentle re-poll until we see a status
            if mono - self._last_poll >= 0.25:
                tx(b'H')
                self._last_poll = mono

            if device_run_state == "TUNING":
                self.msg = "Comparison: not allowed in TUNING — flip the switch to RUN"
                return
            if device_run_state == "RUN":
                # proceed exactly as before
                set_host_mode("C")
                set_phase(None)
                self.state = "WAIT_C"
                self.msg = "Comparison: waiting for device → C (PID/PWM/ADC/TIM)…"
                self._last_poll = 0.0
                return

        # poll for mode banner while waiting
        if self.state in ("WAIT_C", "WAIT_ASM"):
            if mono - self._last_poll >= 0.25:
                tx(b"m")
                self._last_poll = mono

        if self.state == "WAIT_C":
            if all_modules_in("C"):
                set_phase("C")
                self.state = "RUN_C"
                self.ready_at = (t_rel[-1] if t_rel else 0.0) + PHASE_WARMUP_S
                self.t0 = None
                self.msg = f"Comparison: arming C window…"
                _trigger_benches_for("C")
                # NEW: reset C bench series
                _reset_bench_samples("C")

        elif self.state == "RUN_C":
            now_rel = t_rel[-1] if t_rel else 0.0
            if self.t0 is None:
                if self.ready_at is not None and now_rel >= self.ready_at:
                    self.t0 = now_rel
            if self.t0 is not None:
                self.msg = f"Comparison: running C for {self.dur:.0f}s…"
                if now_rel - self.t0 >= self.dur:
                    self.win["C"] = (self.t0, now_rel)
                    request_benches_blocking(0.6)
                    set_host_mode("ASM")
                    set_phase(None)
                    self.state = "WAIT_ASM"
                    self.t0 = None
                    self.ready_at = None
                    self._last_poll = 0.0
                    self.msg = "Comparison: waiting for device → ASM (PID/PWM/ADC/TIM)…"

        elif self.state == "WAIT_ASM":
            if all_modules_in("ASM"):
                set_phase("ASM")
                self.state = "RUN_ASM"
                now_rel = t_rel[-1] if t_rel else 0.0
                self.ready_at = now_rel + PHASE_WARMUP_S
                self.t0 = None
                self.msg = f"Comparison: arming ASM window…"
                _trigger_benches_for("ASM")
                # NEW: reset ASM bench series
                _reset_bench_samples("ASM")

        elif self.state == "RUN_ASM":
            now_rel = t_rel[-1] if t_rel else 0.0
            if self.t0 is None:
                if self.ready_at is not None and now_rel >= self.ready_at:
                    self.t0 = now_rel
            if self.t0 is not None:
                self.msg = f"Comparison: running ASM for {self.dur:.0f}s…"
                if now_rel - self.t0 >= self.dur:
                    self.win["ASM"] = (self.t0, now_rel)
                    request_benches_blocking(0.6)
                    set_phase(None)
                    self.state = "DONE"
                    self.msg = "Comparison: computing metrics…"
                    summarize_comparison(self.win)
                    self.msg = "Comparison: done (press T to run again)"

comp = CompRunner(COMP_DURATION_S)
def _phase_slices_equal_count(win):
    """Return equal-length slices (sC, sA) into the global arrays for C and ASM."""
    arr_t = np.array(t_rel)

    def sl_for_phase(phase):
        if phase not in win:
            return slice(0, 0)
        t0, t1 = win[phase]
        i0 = int(np.searchsorted(arr_t, t0, side="left"))
        i1 = int(np.searchsorted(arr_t, t1, side="left"))  # exclusive end
        i0 = max(0, min(i0, len(arr_t)))
        i1 = max(0, min(i1, len(arr_t)))
        if i1 < i0:
            i0, i1 = i1, i0
        return slice(i0, i1)

    sC = sl_for_phase("C")
    sA = sl_for_phase("ASM")
    lenC = sC.stop - sC.start
    lenA = sA.stop - sA.start
    K = max(0, min(lenC, lenA))
    return slice(sC.start, sC.start + K), slice(sA.start, sA.start + K)
def bench_cyc_to_time_str(cyc):
    """Return a friendly string for a bench value: 'N cyc' or '~X µs @Y MHz'."""
    try:
        c = float(cyc)
    except Exception:
        return "--"
    if not np.isfinite(c):
        return "--"
    if hclk_hz and hclk_hz > 0:
        us = c * 1e6 / float(hclk_hz)
        return f"{us:.1f} µs"
    return f"{c:.0f} cyc"
def start_comparison():
    if comp.state in ("WAIT_C","RUN_C","WAIT_ASM","RUN_ASM"):
        return
    if not t_rel:
        comp_status.set_text("Comparison: wait for data then press T")
        return
    comp.start()

def summarize_comparison(win):
    # Build arrays once
    arr_t = np.array(t_rel)
    arr_s = np.array(soll)
    arr_i = np.array(ist)
    arr_c = np.array(cyc_us)
    arr_p = np.array(power_mW)

    # Equal-length slices for both phases
    sC, sA = _phase_slices_equal_count(win)

    def metrics_from_slice(name, slc):
        t = arr_t[slc]; s = arr_s[slc]; i = arr_i[slc]; c = arr_c[slc]; p = arr_p[slc]
        if t.size == 0:
            return dict(mode=name, samples=0)
        rms_err = float(np.sqrt(np.mean((s - i) ** 2)))
        cyc_mean = float(np.mean(c)); cyc_std = float(np.std(c))
        cyc_p95  = float(np.percentile(c, 95))
        cyc_p99  = float(np.percentile(c, 99))
        cyc_max  = float(np.max(c))
        misses   = int(np.sum(c > SAMPLE_DEADLINE_US))
        pwr_mean = float(np.mean(p))
        # NEW: activity & energy over this window
        act = activity_index(t, i)
        eng = energy_over_window(t, p)
        b = bench_ASM if name == "ASM" else bench_C
        return dict(mode=name, samples=int(t.size),
                    rms_err_deg=rms_err,
                    cyc_mean_us=cyc_mean, cyc_std_us=cyc_std,
                    cyc_p95_us=cyc_p95, cyc_p99_us=cyc_p99,
                    cyc_max_us=cyc_max, deadline_miss=misses,
                    power_mean_mW=pwr_mean,
                    activity_deg_per_s=act, energy_mJ=eng,   # NEW
                    kp=last_kp, ki=last_ki, kd=last_kd,
                    pid_cyc=b.get("PID"), pwm_cyc=b.get("PWM"),
                    adc_cyc=b.get("ADC"), timer_cyc=b.get("TIMER"))

    rows = [metrics_from_slice("C", sC), metrics_from_slice("ASM", sA)]

    print("\n==== COMPARISON RESULTS ====")
    for r in rows:
        if not r["samples"]:
            print(f"{r['mode']}: no data")
            continue
        print( (f"{r['mode']}: N={r['samples']}, "
                f"cyc ⌀={r['cyc_mean_us']:.1f}µs (σ={r['cyc_std_us']:.1f}, p95={r['cyc_p95_us']:.1f}, max={r['cyc_max_us']:.1f}), "
                f"miss={r['deadline_miss']}, P ⌀={r['power_mean_mW']:.2f}mW, "
                f"Activity ⌀={r.get('activity_deg_per_s', float('nan')):.2f} deg/s, "   # NEW
                f"Energy={r.get('energy_mJ', float('nan')):.1f} mJ, "                    # NEW
                f"RMS err={r['rms_err_deg']:.2f}°, "
                f"K=({r['kp']:.3f},{r['ki']:.3f},{r['kd']:.3f}), "
                f"PID={bench_cyc_to_time_str(r['pid_cyc'])}  "
                f"PWM={bench_cyc_to_time_str(r['pwm_cyc'])}  "
                f"ADC={bench_cyc_to_time_str(r['adc_cyc'])}  "
                f"TIMER={bench_cyc_to_time_str(r['timer_cyc'])}"))

    d = dP = dR = pct = float('nan')
    dAct = dE = float('nan')  # NEW deltas
    if rows[0]["samples"] and rows[1]["samples"]:
        d  = rows[1]["cyc_mean_us"]   - rows[0]["cyc_mean_us"]
        dP = rows[1]["power_mean_mW"] - rows[0]["power_mean_mW"]
        dR = rows[1]["rms_err_deg"]   - rows[0]["rms_err_deg"]
        pct = (d / rows[0]["cyc_mean_us"] * 100.0) if rows[0]["cyc_mean_us"] else float('nan')
        dAct = rows[1]["activity_deg_per_s"] - rows[0]["activity_deg_per_s"]  # NEW
        dE   = rows[1]["energy_mJ"]          - rows[0]["energy_mJ"]           # NEW

        def pct_delta(c, a):
            if (c is None) or (a is None) or (not np.isfinite(c)) or (not np.isfinite(a)) or (c == 0):
                return float('nan')
            return (a - c) / float(c) * 100.0
        p_pid   = pct_delta(rows[0].get("pid_cyc"),   rows[1].get("pid_cyc"))
        p_pwm   = pct_delta(rows[0].get("pwm_cyc"),   rows[1].get("pwm_cyc"))
        p_adc   = pct_delta(rows[0].get("adc_cyc"),   rows[1].get("adc_cyc"))
        p_timer = pct_delta(rows[0].get("timer_cyc"), rows[1].get("timer_cyc"))
        def fpp(p): return "--" if (p is None or (not np.isfinite(p))) else f"{p:+.1f}%"
        print(f"Δ cyc_mean (ASM - C) = {d:.2f} µs  ({pct:+.2f}%)")
        print(f"Δ power_mean (ASM - C) = {dP:.3f} mW")
        print(f"Δ RMS_error (ASM - C) = {dR:.3f} °")
        print(f"Δ activity (ASM - C) = {dAct:+.2f} deg/s")   # NEW
        print(f"Δ energy   (ASM - C) = {dE:+.1f} mJ")       # NEW
        print(f"Bench Δ (ASM - C): PID={fpp(p_pid)}, PWM={fpp(p_pwm)}, ADC={fpp(p_adc)}, TIMER={fpp(p_timer)}")

    # --- PATCH (A/C): compute bench stats over the SAME time windows as wall stats,
    #                  and truncate to equal N across modes for fairness
    bench_stats = {"C": {}, "ASM": {}}

    # Only compute if both windows exist
    if "C" in win and "ASM" in win:
        t0C, t1C = win["C"]
        t0A, t1A = win["ASM"]

        for name in ("PID", "PWM", "ADC", "TIMER"):
            seriesC = _bench_window_series("C", name, t0C, t1C)  # list[float]
            seriesA = _bench_window_series("ASM", name, t0A, t1A)  # list[float]

            # Equalize sample counts (A)
            seriesC, seriesA = _equalize_pair(seriesC, seriesA)

            bench_stats["C"][name] = _series_stats(seriesC)
            bench_stats["ASM"][name] = _series_stats(seriesA)
    else:
        # Fallback: if windows are missing (shouldn't happen), keep original behavior
        for mode in ("C", "ASM"):
            for name in ("PID", "PWM", "ADC", "TIMER"):
                bench_stats[mode][name] = _series_stats(bench_samples[mode][name])

    def _fmt(v):
        return "--" if (v is None or not np.isfinite(v)) else f"{v:.1f}"
    def _fmtus(v):
        u = _cyc_to_us_or_empty(v)
        return "--" if (u=="" or (isinstance(u,float) and not np.isfinite(u))) else f"{u:.2f}"

    print("\n---- BENCH STATISTICS (cycles / µs) ----")
    for mode in ("C","ASM"):
        print(f"[{mode}] (N per bench varies with window length)")
        for name in ("PID","PWM","ADC","TIMER"):
            s = bench_stats[mode][name]
            print(
                f"  {name}: "
                f"mean={_fmt(s['mean'])} cyc ({_fmtus(s['mean'])} µs), "
                f"σ={_fmt(s['std'])} cyc ({_fmtus(s['std'])} µs), "
                f"p95={_fmt(s['p95'])} cyc ({_fmtus(s['p95'])} µs), "
                f"p99={_fmt(s['p99'])} cyc ({_fmtus(s['p99'])} µs), "
                f"max={_fmt(s['max'])} cyc ({_fmtus(s['max'])} µs), "
                f"rms={_fmt(s['rms'])} cyc ({_fmtus(s['rms'])} µs), "
                f"N={s['n']}"
            )

    # Save CSV with equal-N slices
    run_tag = f"{ts}_run{len(os.listdir(SAVE_DIR)):02d}"
    comp_csv_path     = f"{SAVE_DIR}/comparison_{run_tag}.csv"
    summary_png_path  = f"{SAVE_DIR}/comparison_summary_{run_tag}.png"

    def cyc_to_us(v):
        try:
            return (float(v) * 1e6 / hclk_hz) if (hclk_hz and np.isfinite(v)) else ""
        except Exception:
            return ""

    with open(comp_csv_path, "w", newline="") as f:
        w = csv.writer(f)
        # NEW: expanded header to include bench stats + new metrics
        w.writerow([
            "mode", "samples",
            "cyc_mean_us", "cyc_std_us", "cyc_p95_us", "cyc_p99_us", "cyc_max_us",
            "deadline_miss", "power_mean_mW", "rms_err_deg", "Kp", "Ki", "Kd",
            "pid_cyc", "pwm_cyc", "adc_cyc", "timer_cyc",
            "pid_us", "pwm_us", "adc_us", "timer_us",
            "pid_mean_cyc","pid_std_cyc","pid_p95_cyc","pid_p99_cyc","pid_max_cyc","pid_rms_cyc",
            "pwm_mean_cyc","pwm_std_cyc","pwm_p95_cyc","pwm_p99_cyc","pwm_max_cyc","pwm_rms_cyc",
            "adc_mean_cyc","adc_std_cyc","adc_p95_cyc","adc_p99_cyc","adc_max_cyc","adc_rms_cyc",
            "timer_mean_cyc","timer_std_cyc","timer_p95_cyc","timer_p99_cyc","timer_max_cyc","timer_rms_cyc",
            "pid_mean_us","pid_p95_us",
            "pwm_mean_us","pwm_p95_us",
            "adc_mean_us","adc_p95_us",
            "timer_mean_us","timer_p95_us",
            "activity_deg_per_s","energy_mJ"  # NEW
        ])
        for r in rows:
            if not r["samples"]:
                w.writerow([r["mode"], 0, "", "", "", "", "", "", "", "", "", "", "",
                            "", "", "", "", "",
                            "", "", "", "", "", "",
                            "", "", "", "", "", "",
                            "", "", "", "", "", "",
                            "", "", "", "", "", "",
                            "", "", "", "", "", "", "", "", "",""])  # two extra empties for new metrics
            else:
                bs = bench_stats[r["mode"]]
                w.writerow([
                    r["mode"], r["samples"],
                    r["cyc_mean_us"], r["cyc_std_us"], r["cyc_p95_us"], r["cyc_p99_us"], r["cyc_max_us"],
                    r["deadline_miss"], r["power_mean_mW"], r["rms_err_deg"], r["kp"], r["ki"], r["kd"],
                    r["pid_cyc"], r["pwm_cyc"], r["adc_cyc"], r["timer_cyc"],
                    cyc_to_us(r.get("pid_cyc")), cyc_to_us(r.get("pwm_cyc")),
                    cyc_to_us(r.get("adc_cyc")), cyc_to_us(r.get("timer_cyc")),
                    bs["PID"]["mean"],  bs["PID"]["std"],  bs["PID"]["p95"],  bs["PID"]["p99"],  bs["PID"]["max"],  bs["PID"]["rms"],
                    bs["PWM"]["mean"],  bs["PWM"]["std"],  bs["PWM"]["p95"],  bs["PWM"]["p99"],  bs["PWM"]["max"],  bs["PWM"]["rms"],
                    bs["ADC"]["mean"],  bs["ADC"]["std"],  bs["ADC"]["p95"],  bs["ADC"]["p99"],  bs["ADC"]["max"],  bs["ADC"]["rms"],
                    bs["TIMER"]["mean"],bs["TIMER"]["std"],bs["TIMER"]["p95"],bs["TIMER"]["p99"],bs["TIMER"]["max"],bs["TIMER"]["rms"],
                    _cyc_to_us_or_empty(bs["PID"]["mean"]),   _cyc_to_us_or_empty(bs["PID"]["p95"]),
                    _cyc_to_us_or_empty(bs["PWM"]["mean"]),   _cyc_to_us_or_empty(bs["PWM"]["p95"]),
                    _cyc_to_us_or_empty(bs["ADC"]["mean"]),   _cyc_to_us_or_empty(bs["ADC"]["p95"]),
                    _cyc_to_us_or_empty(bs["TIMER"]["mean"]), _cyc_to_us_or_empty(bs["TIMER"]["p95"]),
                    r.get("activity_deg_per_s"), r.get("energy_mJ")  # NEW
                ])
    print(f"(Saved comparison CSV to {comp_csv_path})")

    # Render figure from the SAME slices
    render_comp_summary(
        win, rows, summary_png_path, d, dP, dR, pct, sC, sA, arr_t, arr_s, arr_i, bench_stats
    )


def render_comp_summary(win, rows, summary_png_path, d, dP, dR, pct,
                        sC, sA, arr_t, arr_s, arr_i, bench_stats):
    """Create a figure: C (top) vs ASM (bottom), using equal-N index slices."""
    fig2 = plt.figure(figsize=(10, 8))

    # Grid for: C plot, ASM plot, text block
    gs = fig2.add_gridspec(3, 1, height_ratios=[2.0, 2.0, 1.2], hspace=0.35)
    fig2.suptitle("Comparison Summary — C (top) vs ASM (bottom)",
                  fontsize=14, fontweight="bold")

    # Leave room on the right for Kp/Ki/Kd boxes
    fig2.subplots_adjust(left=0.08, right=0.78, top=0.92, bottom=0.10)

    ax1 = fig2.add_subplot(gs[0, 0])
    ax2 = fig2.add_subplot(gs[1, 0])
    ax3 = fig2.add_subplot(gs[2, 0])

    # ---------- Top: C ----------
    tC = arr_t[sC]; sC_arr = arr_s[sC]; iC_arr = arr_i[sC]
    ax1.set_title("C")
    if tC.size:
        tN = tC - tC[0]
        line_soll_C, = ax1.plot(tN, sC_arr, label="Soll (°)")
        line_ist_C,  = ax1.plot(tN, iC_arr, label="Ist (°)")
        ax1.set_ylabel("Angle (°)")
        ax1.grid(True, alpha=0.3)

    # ---------- Bottom: ASM ----------
    tA = arr_t[sA]; sA_arr = arr_s[sA]; iA_arr = arr_i[sA]
    ax2.set_title("ASM")
    if tA.size:
        tN = tA - tA[0]
        ax2.plot(tN, sA_arr)
        ax2.plot(tN, iA_arr)
        ax2.set_ylabel("Angle (°)")
        ax2.set_xlabel("Time (s)")
        ax2.grid(True, alpha=0.3)

    # ---------- Shared legend OUTSIDE ----------
    if tC.size:
        handles, labels = ax1.get_legend_handles_labels()
        fig2.legend(handles, labels,
                    loc="upper center",
                    bbox_to_anchor=(0.20, 0.965),
                    ncol=2,
                    frameon=True)

    # ---------- Kp/Ki/Kd boxes OUTSIDE on the right ----------
    rC = next((r for r in rows if r["mode"] == "C"), {"samples": 0})
    if rC["samples"]:
        fig2.text(0.81, 0.84,
                  f"Kp: {rC.get('kp', float('nan')):.3f}\n"
                  f"Ki: {rC.get('ki', float('nan')):.3f}\n"
                  f"Kd: {rC.get('kd', float('nan')):.3f}",
                  transform=fig2.transFigure,
                  ha="left", va="top", fontsize=10,
                  bbox=dict(facecolor="white", alpha=0.9, boxstyle="round"))

    rA = next((r for r in rows if r["mode"] == "ASM"), {"samples": 0})
    if rA["samples"]:
        fig2.text(0.81, 0.50,
                  f"Kp: {rA.get('kp', float('nan')):.3f}\n"
                  f"Ki: {rA.get('ki', float('nan')):.3f}\n"
                  f"Kd: {rA.get('kd', float('nan')):.3f}",
                  transform=fig2.transFigure,
                  ha="left", va="top", fontsize=10,
                  bbox=dict(facecolor="white", alpha=0.9, boxstyle="round"))

    # ---------- Console-style text + bench stats ----------
    lines = ["==== COMPARISON RESULTS ===="]
    for r in rows:
        if not r.get("samples"):
            lines.append(f"{r['mode']}: no data")
        else:
            lines.append(
                f"{r['mode']}: N={r['samples']}, "
                f"cyc ⌀={r['cyc_mean_us']:.1f}µs (σ={r['cyc_std_us']:.1f}, "
                f"p95={r['cyc_p95_us']:.1f}, max={r['cyc_max_us']:.1f}), "
                f"miss={r['deadline_miss']}, P ⌀={r['power_mean_mW']:.2f}mW, "
                f"Activity ⌀={r.get('activity_deg_per_s', float('nan')):.2f} deg/s, "
                f"Energy={r.get('energy_mJ', float('nan')):.1f} mJ, "
                f"RMS err={r['rms_err_deg']:.2f}°, "
                f"K=({r.get('kp','--')},{r.get('ki','--')},{r.get('kd','--')})"
            )
            lines.append(
                f"{r['mode']} benches: "
                f"PID={bench_cyc_to_time_str(r.get('pid_cyc'))}, "
                f"PWM={bench_cyc_to_time_str(r.get('pwm_cyc'))}, "
                f"ADC={bench_cyc_to_time_str(r.get('adc_cyc'))}, "
                f"TIMER={bench_cyc_to_time_str(r.get('timer_cyc'))}"
            )

    if rows[0].get("samples") and rows[1].get("samples"):
        lines.append(f"Δ cyc_mean (ASM - C) = {d:.2f} µs  ({pct:+.2f}%)")
        lines.append(f"Δ power_mean (ASM - C) = {dP:.3f} mW")
        lines.append(f"Δ RMS_error (ASM - C) = {dR:.3f} °")
        try:
            dAct = rows[1].get("activity_deg_per_s", float("nan")) - \
                   rows[0].get("activity_deg_per_s", float("nan"))
            dE   = rows[1].get("energy_mJ", float("nan")) - \
                   rows[0].get("energy_mJ", float("nan"))
            lines.append(f"Δ activity (ASM - C) = {dAct:+.2f} deg/s")
            lines.append(f"Δ energy   (ASM - C) = {dE:+.1f} mJ")
        except Exception:
            pass

    # ---- Bench statistics block ----
    def _fmt(v):
        import numpy as _np
        return "--" if (v is None or not _np.isfinite(v)) else f"{v:.1f}"
    def _to_us(v):
        import numpy as _np
        try:
            u = (float(v) * 1e6 / hclk_hz) if (hclk_hz and _np.isfinite(v)) else None
        except Exception:
            u = None
        return "--" if (u is None or not _np.isfinite(u)) else f"{u:.2f}"

    lines.append("")
    lines.append("Bench statistics (cycles / µs)")
    for mode in ("C", "ASM"):
        lines.append(f"[{mode}]")
        for name in ("PID", "PWM", "ADC", "TIMER"):
            s = bench_stats.get(mode, {}).get(name, {})
            n = s.get("n")
            if n is None:
                n = len(bench_samples.get(mode, {}).get(name, []))
            mean = s.get("mean")
            std  = s.get("std")
            p95  = s.get("p95")
            p99  = s.get("p99")
            mx   = s.get("max")
            lines.append(
                f"  {name}: N={int(n)}, mean={_fmt(mean)} cyc ({_to_us(mean)} µs), "
                f"σ={_fmt(std)} cyc, p95={_fmt(p95)} cyc ({_to_us(p95)} µs), "
                f"p99={_fmt(p99)} cyc, max={_fmt(mx)} cyc"
            )

    ax3.axis("off")
    ax3.text(0.01, 0.98, "\n".join(lines),
             ha="left", va="top", fontsize=10, family="monospace",
             bbox=dict(facecolor="white", alpha=0.9, boxstyle="round"))

    try:
        # keep margin on the right (rect[2] < 1.0)
        fig2.tight_layout(rect=[0.03, 0.03, 0.78, 0.92])
        fig2.savefig(summary_png_path, dpi=150, bbox_inches="tight")
        print(f"(Saved summary figure to {summary_png_path})")
    except Exception as e:
        print(f"(Warning: failed to save summary figure: {e})")
    try:
        fig2.show()
    except Exception:
        pass




# ---------- Animation update ----------
def update(frame):
    global rx_buf, pending_bundle, bundle_deadline, bundle_next_poll, _last_mode_cmd
    # UI elements we only WRITE to (not rebind), but ensure they exist:
    global title_text, subtitle_box, stats_box, pid_box, banner_box
    global line_soll, line_ist, line_cycle, line_power, miss_scat
    global ax_angle, ax_cycle, ax_power
    global _last_clk_poll, hclk_hz

    # --- Ensure text artists exist (in case they were removed/renamed) ---
    try:
        title_text.set_text  # type: ignore[attr-defined]
    except Exception:
        try:
            title_text = plt.suptitle("Live PID Monitoring", fontsize=16, fontweight="bold")
        except Exception:
            # last resort: attach to current fig
            fig = plt.gcf()
            title_text = fig.suptitle("Live PID Monitoring", fontsize=16, fontweight="bold")

    def _ensure_text(var_name, maker):
        try:
            obj = globals()[var_name]
            obj.set_text  # probe it
        except Exception:
            globals()[var_name] = maker()
        return globals()[var_name]

    subtitle_box = _ensure_text(
        "subtitle_box",
        lambda: plt.gcf().text(0.5, 0.94, "", ha="center", va="center",
                               fontsize=10, bbox=dict(facecolor="white", alpha=0.85, boxstyle="round"))
    )
    stats_box = _ensure_text(
        "stats_box",
        lambda: ax_angle.text(0.01, 0.02, "", transform=ax_angle.transAxes, fontsize=10,
                              va="bottom", ha="left",
                              bbox=dict(facecolor="white", alpha=0.8, boxstyle="round"))
    )
    pid_box = _ensure_text(
        "pid_box",
        lambda: ax_angle.text(0.99, 0.98, "Kp: --\nKi: --\nKd: --",
                              transform=ax_angle.transAxes, fontsize=12,
                              va="top", ha="right",
                              bbox=dict(facecolor="white", alpha=0.9, boxstyle="round"))
    )
    bbanner_box = _ensure_text(
    "banner_box",
    lambda: ax_angle.text(0.99, 0.02, "", transform=ax_angle.transAxes, fontsize=9,
                          va="bottom", ha="right",
                          bbox=dict(facecolor="white", alpha=0.8, boxstyle="round"), zorder=5)
    )

    # --- Serial ingest ---
    try:
        n_avail = ser.in_waiting
    except Exception:
        n_avail = 0
    if n_avail:
        chunk = ser.read(min(n_avail, READ_CHUNK_MAX)).decode(errors="ignore")
        rx_buf += chunk

    while True:
        i = rx_buf.find("\n")
        if i < 0:
            break
        line = rx_buf[:i + 1]
        rx_buf = rx_buf[i + 1:]
        rows = consume_line(line)
        if rows:
            process_rows(rows)

    # --- Pending bundle ack poll ---
    if pending_bundle:
        now = time.monotonic()
        if now >= bundle_next_poll and now <= bundle_deadline:
            tx(b"m")
            bundle_next_poll = now + 0.25
    #  ask for CLK once per second until we know HCLK
    now = time.monotonic()
    if (not hclk_hz) and (now - _last_clk_poll >= CLK_POLL_PERIOD):
        tx(b'k')
        _last_clk_poll = now

    # --- Resend / sample benches (serialized; one command at a time) ---
    # --- Resend / sample benches (serialized; one command at a time) ---
    if comp.state in ("RUN_C", "RUN_ASM"):
        active_mode = "ASM" if comp.state == "RUN_ASM" else "C"
        now = time.monotonic()
        pend = _bench_pending.get(active_mode, set())

        # 1) If some benches are still pending for this phase, poll ONE of them
        if pend and (now - _last_bench_tx.get(active_mode, 0.0) >= BENCH_RESEND_PERIOD):
            # choose deterministically: round-robin over the bench list, but skip ones not pending
            i = _bench_rr_idx[active_mode] % len(bench_names)
            for _ in range(len(bench_names)):
                name = bench_names[i]
                i = (i + 1) % len(bench_names)
                if name in pend:
                    tx(bench_cmd[name])
                    _bench_rr_idx[active_mode] = i
                    _last_bench_tx[active_mode] = now
                    break

        # 2) Periodic sampling to build N, also ONE bench at a time (round-robin)
        if now - _last_bench_sample_tx.get(active_mode, 0.0) >= BENCH_SAMPLE_PERIOD:
            i = _bench_rr_idx[active_mode] % len(bench_names)
            name = bench_names[i]
            tx(bench_cmd[name])
            _bench_rr_idx[active_mode] = (i + 1) % len(bench_names)
            _last_bench_sample_tx[active_mode] = now

    # --- Plot updates ---
    if t_rel:
        tmax = t_rel[-1]
        tmin = max(0.0, tmax - TIME_WINDOW_S)
        if tmax <= tmin:
            tmin = tmax - 1e-3

        # Big Winkel plot
        ax_angle.set_xlim(tmin, tmax)

        def win(x):
            arr_t = np.array(t_rel)
            arr_x = np.array(x)
            m = (arr_t >= tmin) & (arr_t <= tmax)
            return arr_t[m], arr_x[m]

        txs, s = win(soll)
        _, i = win(ist)
        line_soll.set_data(txs, s)
        line_ist.set_data(txs, i)

        # Zyklus/Leistung (only if shown)
        if SHOW_CYCLE_POWER:
            ax_cycle.set_xlim(tmin, tmax)
            ax_power.set_xlim(tmin, tmax)

            _, cyc = win(cyc_us)
            _, pwr = win(power_mW)
            line_cycle.set_data(txs, cyc)
            line_power.set_data(txs, pwr)

            arr_t = np.array(t_rel)
            arr_c = np.array(cyc_us)
            m = (arr_t >= tmin) & (arr_t <= tmax) & (arr_c > SAMPLE_DEADLINE_US)
            miss_scat.set_offsets(np.c_[arr_t[m], arr_c[m]])

            apply_cycle_ylim(cyc)

    # --- Header / status text ---
    title_text.set_text("Live PID Monitoring")

    dev_bundle = device_bundle if device_bundle else (device_mode_seen if device_mode_seen else "unknown")
    pend = ""
    if pending_bundle:
        if time.monotonic() <= bundle_deadline:
            pend = f" (waiting {pending_bundle} ack…)"
        else:
            pend = " (no ack)"

    mod_str = f"PID={dev_pid or '--'}  PWM={dev_pwm or '--'}  ADC={dev_adc or '--'}  TIM={dev_timer or '--'}"
    subtitle_box.set_text(
        f"Host: {host_mode}   |   Device: {dev_bundle}{pend}   |   {mod_str}   |   "
        f"{clk_info if clk_info else 'CLK: --'}   |   Window: {TIME_WINDOW_S:.1f}s"
    )

    stats_box.set_text(compute_mode_stats_text())
    pid_box.set_text(f"Kp: {last_kp:.3f}\nKi: {last_ki:.3f}\nKd: {last_kd:.3f}")
    banner_box.set_text(last_banner_text)

    comp.step()
    comp_status.set_text(comp.msg)

    # Return all artists (even hidden ones)
    return (
        line_soll, line_ist, line_cycle, line_power, miss_scat,
        stats_box, pid_box, title_text, subtitle_box, banner_box,
        comp_status, deadline_line, deadline_note
    )


# ---------- Keyboard ----------
def on_key(event):
    global TIME_WINDOW_S, zoom_auto, pending_bundle, bundle_deadline, bundle_next_poll
    raw = event.key or ""
    k = (event.key or "").lower()
    if DEBUG_KEYS:
        print(f"[key] {repr(k)}")

    # Host mode shortcuts
    if k == "a":
        set_host_mode("asm")
    elif k == "c":
        set_host_mode("c")

    # Utilities
    elif k == "d":
        tx(b"d")
    elif k == "s":
        log_file.flush(); noncsv_log.flush(); adc_log.flush()
    elif k == "+":
        TIME_WINDOW_S = min(120.0, TIME_WINDOW_S + 2.0)
    elif k == "-":
        TIME_WINDOW_S = max(2.0, TIME_WINDOW_S - 2.0)
    elif k == "g":
        zoom_auto = not zoom_auto
        if DEBUG_KEYS: print(f"zoom_auto -> {zoom_auto}")

    elif k == "t":
        start_comparison()
    elif k in list("12345678"):
        tx(k.encode("ascii"))
    elif k == "k":
        tx(b"k")
    elif k == "m":
        tx(b"m")

    # Individual firmware toggles (match your main.c)
    elif k == "p":
        tx(b"p")
    elif k == "q":
        tx(b"q")
    elif k == "w":
        tx(b"w")
    elif k == "e":
        tx(b"e")
    elif k == "x":
        tx(b"x")
    elif k == "z":
        tx(b"z")
    elif k == "y":
        tx(b"y")
    elif k == "u":
        tx(b"u")


        # MCU-only & scripted step
        #   Shift+N -> 'N'
        #   n       -> 'n'
        #   f       -> 'F'
    if raw == "N": tx(b"N"); return  # MCU-only ON
    if k == "n": tx(b"n"); return  # MCU-only OFF
    if k == "f": tx(b"F"); return  # arm scripted step

# Disable Matplotlib's default keymap so our keys work
try:
    fig.canvas.mpl_disconnect(fig.canvas.manager.key_press_handler_id)
except Exception:
    pass
fig.canvas.mpl_connect("key_press_event", on_key)

ani = animation.FuncAnimation(fig, update, interval=50, blit=False, cache_frame_data=False)

print(
    "Controls: A=ASM  C=C  P/Q=PID ASM/C  W/E=PWM ASM/C  X/Z=ADC ASM/C  Y/U=TIMER ASM/C  1..8=Clock  D=DumpADC  T=Comparison  G=zoom  +/- window  S=flush  K=clock banner  M=mode banner")
print(f"Logging CSV to: {log_path}")
print(f"Banners/Warnings to: {noncsv_log_path}")
print(f"ADC dumps to: {adc_log_path}")
print("Comparison: press T or click 'Start Comparison' (C 20s → ASM 20s).")

try:
    plt.show()
finally:
    try:
        _running = False
        hb_thread.join(timeout=1.0)
        log_file.flush();  log_file.close()
        noncsv_log.flush(); noncsv_log.close()
        adc_log.flush();    adc_log.close()
        ser.close()
    except Exception:
        pass
