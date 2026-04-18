#!/usr/bin/env python3
"""
PID Tuner — ESP32 Hydraulic Fatigue Testing Machine
-----------------------------------------------------
Streams 100 Hz JSON telemetry from the firmware, plots live force tracking,
computes performance metrics, and provides controls for all PID/sine commands.

Firmware JSON format (100 Hz):
  {"t":<ms>,"fc":<kg>,"fa":<kg>,"fl":<duty%>,"pr":<duty%>,"st":<state>,"cy":<cycles>}

Firmware STATUS format:
  STATUS kp=... ki=... kd=... kff=... bias=... fmax=...
  STATUS fc=... fa=... fl=... pr=... st=... cy=...

Dependencies:  pyserial  matplotlib  numpy
Install:       pip install pyserial matplotlib numpy
"""

import tkinter as tk
import tkinter.simpledialog as simpledialog
from tkinter import ttk, scrolledtext, messagebox, filedialog
import serial
import serial.tools.list_ports
import threading
import queue
import json
import os
import re
import math
from collections import deque
from datetime import datetime

try:
    import numpy as np
    HAS_NUMPY = True
except ImportError:
    HAS_NUMPY = False

try:
    import matplotlib
    matplotlib.use("TkAgg")
    from matplotlib.figure import Figure
    from matplotlib.backends.backend_tkagg import FigureCanvasTkAgg
    HAS_PLOT = True
except ImportError:
    HAS_PLOT = False

# ── Colour palette (matches gui_controller.py) ────────────────────────────────
C = {
    "bg":     "#1e1e1e",
    "panel":  "#252526",
    "widget": "#2d2d2d",
    "border": "#3c3c3c",
    "fg":     "#d4d4d4",
    "accent": "#9cdcfe",
    "value":  "#dcdcaa",
    "rx":     "#4ec9b0",
    "tx":     "#569cd6",
    "err":    "#f44747",
    "sys":    "#808080",
    "green":  "#107c10",
    "red":    "#c50f1f",
    "orange": "#ca5010",
    "blue":   "#0063b1",
}

PLOT_POINTS     = 600          # 6 s rolling window at 100 Hz
METRICS_WIN     = 1200         # 12 s of 100 Hz data for metric computation
METRICS_TICK_MS = 1000         # metrics refresh period (ms)
PLOT_TICK_MS    = 100          # plot refresh period (ms)
PRESETS_FILE    = os.path.join(os.path.dirname(os.path.abspath(__file__)), "pid_presets.json")


# ══════════════════════════════════════════════════════════════════════════════
class PIDTuner:

    def __init__(self, root: tk.Tk):
        self.root = root
        self.root.title("PID Tuner — Fatigue Testing Machine")
        self.root.geometry("1400x900")
        self.root.configure(bg=C["bg"])
        self.root.resizable(True, True)

        # ── Serial state ──────────────────────────────────────────────────────
        self.ser: serial.Serial | None = None
        self.running = False
        self.rx_q: queue.Queue = queue.Queue()

        # ── 100 Hz telemetry rolling buffers ─────────────────────────────────
        self.buf_fc  = deque([0.0] * PLOT_POINTS, maxlen=PLOT_POINTS)
        self.buf_fa  = deque([0.0] * PLOT_POINTS, maxlen=PLOT_POINTS)
        self.buf_fl  = deque([0.0] * PLOT_POINTS, maxlen=PLOT_POINTS)
        self.buf_err = deque([0.0] * PLOT_POINTS, maxlen=PLOT_POINTS)

        # ── Metrics accumulator (RUN state only) ─────────────────────────────
        self.met_fc = deque(maxlen=METRICS_WIN)
        self.met_fa = deque(maxlen=METRICS_WIN)

        # ── Firmware state cache ──────────────────────────────────────────────
        self.fw_state  = "IDLE"
        self.fw_cycles = 0
        self.sine_freq = 1.0   # updated when SINE command is sent

        # ── DUMP capture ──────────────────────────────────────────────────────
        self._in_dump    = False
        self._dump_rows: list[str] = []

        # ── Build UI ──────────────────────────────────────────────────────────
        self._style()
        self._build_topbar()
        self._build_main()

        # ── Start periodic callbacks ──────────────────────────────────────────
        self._poll()
        self._refresh_plot()
        self._refresh_metrics()

    # ── ttk style ──────────────────────────────────────────────────────────────
    def _style(self):
        s = ttk.Style()
        s.theme_use("clam")
        s.configure("TScale",    background=C["widget"])
        s.configure("TFrame",    background=C["widget"])
        s.configure("TLabel",    background=C["widget"], foreground=C["fg"])
        s.configure("TCombobox", fieldbackground=C["border"], foreground=C["fg"],
                    background=C["border"], arrowcolor=C["fg"])
        s.map("TCombobox",
              fieldbackground=[("readonly", C["border"])],
              selectbackground=[("readonly", C["border"])],
              selectforeground=[("readonly", C["fg"])])

    # ── Top connection bar ─────────────────────────────────────────────────────
    def _build_topbar(self):
        bar = tk.Frame(self.root, bg=C["panel"], pady=7, padx=12)
        bar.pack(fill=tk.X)

        def lbl(text):
            return tk.Label(bar, text=text, bg=C["panel"], fg=C["fg"], font=("Segoe UI", 9))

        lbl("Port:").pack(side=tk.LEFT)
        self.sv_port = tk.StringVar()
        self.cb_port = ttk.Combobox(bar, textvariable=self.sv_port, width=11, state="readonly")
        self.cb_port.pack(side=tk.LEFT, padx=(3, 10))

        lbl("Baud:").pack(side=tk.LEFT)
        self.sv_baud = tk.StringVar(value="115200")
        ttk.Combobox(bar, textvariable=self.sv_baud, width=8, state="readonly",
                     values=["9600","19200","38400","57600",
                             "115200","230400","460800","921600"]
                     ).pack(side=tk.LEFT, padx=(3, 10))

        self._flat_btn(bar, "⟳", C["border"], self._refresh_ports, padx=6
                       ).pack(side=tk.LEFT, padx=(0, 6))
        self.btn_conn = self._flat_btn(bar, "  Connect  ", C["green"], self._toggle_connect,
                                       font=("Segoe UI", 9, "bold"))
        self.btn_conn.pack(side=tk.LEFT, padx=(0, 10))

        self.lbl_conn = tk.Label(bar, text="● Disconnected", bg=C["panel"], fg=C["err"],
                                 font=("Segoe UI", 9, "bold"))
        self.lbl_conn.pack(side=tk.LEFT)

        # Right side — live state and cycle counter
        self.sv_cycles = tk.StringVar(value="0")
        self.sv_state  = tk.StringVar(value="IDLE")
        for ltext, var, w in [("Cycles:", self.sv_cycles, 7), ("State:", self.sv_state, 10)]:
            tk.Label(bar, text=ltext, bg=C["panel"], fg=C["fg"],
                     font=("Segoe UI", 9)).pack(side=tk.RIGHT, padx=(0, 3))
            tk.Label(bar, textvariable=var, bg=C["panel"], fg=C["value"],
                     font=("Consolas", 11, "bold"), width=w).pack(side=tk.RIGHT, padx=(0, 10))

        self._refresh_ports()

    # ── Main layout ────────────────────────────────────────────────────────────
    def _build_main(self):
        main = tk.Frame(self.root, bg=C["bg"])
        main.pack(fill=tk.BOTH, expand=True, padx=8, pady=6)

        left = tk.Frame(main, bg=C["bg"], width=330)
        left.pack(side=tk.LEFT, fill=tk.Y, padx=(0, 6))
        left.pack_propagate(False)

        self._build_gains_card(left)
        self._build_sine_card(left)
        self._build_step_card(left)
        self._build_metrics_card(left)

        right = tk.Frame(main, bg=C["bg"])
        right.pack(side=tk.LEFT, fill=tk.BOTH, expand=True)

        if HAS_PLOT:
            self._build_plot(right)
        self._build_log(right)

    # ── PID Gains card ─────────────────────────────────────────────────────────
    def _build_gains_card(self, parent):
        card = self._card(parent, "PID Gains", fill=tk.X, pady=(0, 5))

        # (label, internal_key, firmware_command, default_value)
        gain_defs = [
            ("Kp",      "g_kp",   "SET_KP",   "0.0"),
            ("Ki",      "g_ki",   "SET_KI",   "0.0"),
            ("Kd",      "g_kd",   "SET_KD",   "0.0"),
            ("Kff",     "g_kff",  "SET_KFF",  "0.0"),
            ("Bias %",  "g_bias", "SET_BIAS", "30.0"),
            ("Fmax kg", "g_fmax", "SET_FMAX", "999.0"),
            ("Pres %",  "g_pres", "SET_PRES", "40.0"),
        ]
        self._gvars: dict[str, tk.StringVar] = {}
        self._gcmds: dict[str, str] = {}

        for label, key, cmd, default in gain_defs:
            row = tk.Frame(card, bg=C["widget"])
            row.pack(fill=tk.X, pady=1)
            tk.Label(row, text=f"{label}:", bg=C["widget"], fg=C["accent"],
                     font=("Segoe UI", 9), width=7, anchor="w").pack(side=tk.LEFT)
            var = tk.StringVar(value=default)
            tk.Entry(row, textvariable=var, width=11,
                     bg=C["border"], fg=C["fg"], insertbackground=C["fg"],
                     relief=tk.FLAT, font=("Consolas", 10)
                     ).pack(side=tk.LEFT, padx=(2, 4))
            self._flat_btn(row, "Set", C["blue"],
                           lambda c=cmd, k=key: self._apply_gain(c, k),
                           padx=5, pady=2).pack(side=tk.LEFT)
            self._gvars[key] = var
            self._gcmds[key] = cmd

        # Bottom buttons
        br = tk.Frame(card, bg=C["widget"])
        br.pack(fill=tk.X, pady=(6, 2))
        self._flat_btn(br, "Apply All", C["blue"], self._apply_all,
                       font=("Segoe UI", 9, "bold")).pack(side=tk.LEFT, padx=2)
        self._flat_btn(br, "Save Preset", C["border"], self._save_preset,
                       padx=5).pack(side=tk.LEFT, padx=2)
        self._flat_btn(br, "Load Preset", C["border"], self._load_preset,
                       padx=5).pack(side=tk.LEFT, padx=2)
        self._flat_btn(card, "Query STATUS", C["border"], lambda: self._send("STATUS")
                       ).pack(fill=tk.X, pady=(4, 0))

    # ── Sine test card ─────────────────────────────────────────────────────────
    def _build_sine_card(self, parent):
        card = self._card(parent, "Sine Test", fill=tk.X, pady=(0, 5))

        sine_params = [
            ("Freq (Hz)", "s_freq",  "1.0"),
            ("Mean (kg)", "s_fmean", "5.0"),
            ("Amp  (kg)", "s_amp",   "3.0"),
        ]
        self._svars: dict[str, tk.StringVar] = {}
        for label, key, default in sine_params:
            row = tk.Frame(card, bg=C["widget"])
            row.pack(fill=tk.X, pady=2)
            tk.Label(row, text=label, bg=C["widget"], fg=C["accent"],
                     font=("Segoe UI", 9), width=10, anchor="w").pack(side=tk.LEFT)
            var = tk.StringVar(value=default)
            tk.Entry(row, textvariable=var, width=8,
                     bg=C["border"], fg=C["fg"], insertbackground=C["fg"],
                     relief=tk.FLAT, font=("Consolas", 10)
                     ).pack(side=tk.LEFT, padx=(4, 0))
            self._svars[key] = var

        br = tk.Frame(card, bg=C["widget"])
        br.pack(fill=tk.X, pady=(6, 2))
        self._flat_btn(br, "▶ START SINE", C["green"], self._start_sine,
                       font=("Segoe UI", 9, "bold")).pack(side=tk.LEFT, padx=2)
        self._flat_btn(br, "■ STOP", C["orange"], lambda: self._send("STOP"),
                       padx=8).pack(side=tk.LEFT, padx=2)

        self._flat_btn(card, "⛔  ESTOP", C["red"], self._estop,
                       font=("Segoe UI", 10, "bold"), height=2
                       ).pack(fill=tk.X, pady=(4, 0))

    # ── Step response card ─────────────────────────────────────────────────────
    def _build_step_card(self, parent):
        card = self._card(parent, "Step Response Logger", fill=tk.X, pady=(0, 5))

        br1 = tk.Frame(card, bg=C["widget"])
        br1.pack(fill=tk.X, pady=2)
        self._flat_btn(br1, "STEP_START", C["green"],
                       lambda: self._send("STEP_START"), padx=5
                       ).pack(side=tk.LEFT, padx=2)
        self._flat_btn(br1, "STEP_STOP", C["orange"],
                       lambda: self._send("STEP_STOP"), padx=5
                       ).pack(side=tk.LEFT, padx=2)

        br2 = tk.Frame(card, bg=C["widget"])
        br2.pack(fill=tk.X, pady=2)
        self._flat_btn(br2, "DUMP + Save CSV", C["blue"], self._do_dump,
                       font=("Segoe UI", 9, "bold")).pack(side=tk.LEFT, padx=2)
        self._flat_btn(br2, "Plot Dump", C["border"], self._plot_dump
                       ).pack(side=tk.LEFT, padx=2)

        self.sv_dump = tk.StringVar(value="No data captured")
        tk.Label(card, textvariable=self.sv_dump, bg=C["widget"], fg=C["sys"],
                 font=("Segoe UI", 8)).pack(anchor="w", pady=(3, 0))

    # ── Performance metrics card ───────────────────────────────────────────────
    def _build_metrics_card(self, parent):
        card = self._card(parent, "Live Metrics  (RUN state only)", fill=tk.X, pady=(0, 5))

        metric_rows = [
            ("RMS Error",    "rms_err",   "kg"),
            ("Peak Error",   "peak_err",  "kg"),
            ("Amp Ratio",    "amp_ratio", "—"),
            ("Phase Lag",    "phase_lag", "ms"),
        ]
        live_rows = [
            ("Cmd fc",  "lv_fc", "kg"),
            ("Actual fa","lv_fa", "kg"),
            ("Flow fl",  "lv_fl", "%"),
        ]
        self._mvars: dict[str, tk.StringVar] = {}

        tk.Label(card, text="Performance (12 s window):",
                 bg=C["widget"], fg=C["sys"], font=("Segoe UI", 8)).pack(anchor="w")
        for label, key, unit in metric_rows:
            row = tk.Frame(card, bg=C["widget"])
            row.pack(fill=tk.X, pady=1)
            tk.Label(row, text=label, bg=C["widget"], fg=C["accent"],
                     font=("Segoe UI", 9), width=12, anchor="w").pack(side=tk.LEFT)
            var = tk.StringVar(value="---")
            tk.Label(row, textvariable=var, bg=C["widget"], fg=C["value"],
                     font=("Consolas", 11, "bold"), width=9, anchor="e"
                     ).pack(side=tk.LEFT)
            tk.Label(row, text=unit, bg=C["widget"], fg=C["sys"],
                     font=("Segoe UI", 9)).pack(side=tk.LEFT, padx=(4, 0))
            self._mvars[key] = var

        tk.Label(card, text="Latest telemetry:", bg=C["widget"], fg=C["sys"],
                 font=("Segoe UI", 8)).pack(anchor="w", pady=(4, 0))
        for label, key, unit in live_rows:
            row = tk.Frame(card, bg=C["widget"])
            row.pack(fill=tk.X, pady=1)
            tk.Label(row, text=label, bg=C["widget"], fg=C["accent"],
                     font=("Segoe UI", 9), width=12, anchor="w").pack(side=tk.LEFT)
            var = tk.StringVar(value="---")
            tk.Label(row, textvariable=var, bg=C["widget"], fg=C["value"],
                     font=("Consolas", 11, "bold"), width=9, anchor="e"
                     ).pack(side=tk.LEFT)
            tk.Label(row, text=unit, bg=C["widget"], fg=C["sys"],
                     font=("Segoe UI", 9)).pack(side=tk.LEFT, padx=(4, 0))
            self._mvars[key] = var

    # ── Matplotlib live plot ───────────────────────────────────────────────────
    def _build_plot(self, parent):
        card = self._card(parent, "Live Telemetry  (100 Hz, 6 s window)",
                          fill=tk.BOTH, expand=True, pady=(0, 5))

        self.fig = Figure(figsize=(1, 1), dpi=96, facecolor=C["bg"])
        self.ax_f = self.fig.add_subplot(311)   # force cmd vs actual
        self.ax_d = self.fig.add_subplot(312)   # flow duty
        self.ax_e = self.fig.add_subplot(313)   # tracking error

        xs = list(range(PLOT_POINTS))
        for ax in (self.ax_f, self.ax_d, self.ax_e):
            ax.set_facecolor(C["panel"])
            ax.tick_params(colors=C["sys"], labelsize=7)
            ax.set_xlim(0, PLOT_POINTS)
            for sp in ax.spines.values():
                sp.set_edgecolor(C["border"])

        self.ax_f.set_ylabel("Force (kg)",  color=C["value"],  fontsize=8)
        self.ax_d.set_ylabel("Flow %",      color=C["rx"],     fontsize=8)
        self.ax_e.set_ylabel("Error (kg)",  color=C["err"],    fontsize=8)
        self.ax_e.set_xlabel("samples (100 Hz)", color=C["sys"], fontsize=8)
        self.fig.tight_layout(pad=1.2)

        z = [0.0] * PLOT_POINTS
        self.ln_fc,  = self.ax_f.plot(xs, z, color=C["tx"],    lw=1, label="fc (cmd)")
        self.ln_fa,  = self.ax_f.plot(xs, z, color=C["value"], lw=1, label="fa (actual)")
        self.ln_fl,  = self.ax_d.plot(xs, z, color=C["rx"],    lw=1)
        self.ln_err, = self.ax_e.plot(xs, z, color=C["err"],   lw=1)
        self.ax_f.legend(loc="upper right", fontsize=7,
                         facecolor=C["panel"], labelcolor=C["fg"])

        self.canvas = FigureCanvasTkAgg(self.fig, master=card)
        self.canvas.get_tk_widget().pack(fill=tk.BOTH, expand=True)

    # ── Serial log ─────────────────────────────────────────────────────────────
    def _build_log(self, parent):
        card = self._card(parent, "Serial Log",
                          fill=tk.BOTH, expand=not HAS_PLOT, pady=0)
        self.log = scrolledtext.ScrolledText(
            card, bg=C["bg"], fg=C["fg"],
            font=("Consolas", 9), state=tk.DISABLED,
            height=8 if HAS_PLOT else 30,
            relief=tk.FLAT, insertbackground=C["fg"])
        self.log.pack(fill=tk.BOTH, expand=True)
        for tag, color in [
            ("rx",    C["rx"]),   ("tx",    C["tx"]),   ("err",   C["err"]),
            ("sys",   C["sys"]),  ("ack",   "#33cc33"), ("nack",  C["err"]),
            ("fault", C["err"]),
        ]:
            self.log.tag_config(tag, foreground=color)
        tk.Button(card, text="Clear", command=self._clear_log,
                  bg=C["border"], fg=C["fg"], relief=tk.FLAT,
                  font=("Segoe UI", 8), padx=6
                  ).pack(anchor="e", pady=(2, 0))

    # ── Periodic callbacks ─────────────────────────────────────────────────────
    def _poll(self):
        """Drain the RX queue and dispatch every line."""
        try:
            while True:
                self._parse(self.rx_q.get_nowait())
        except queue.Empty:
            pass
        self.root.after(20, self._poll)

    def _refresh_plot(self):
        """Redraw the three subplots from current buffers."""
        if HAS_PLOT and hasattr(self, "ln_fc"):
            xs  = list(range(PLOT_POINTS))
            fc  = list(self.buf_fc)
            fa  = list(self.buf_fa)
            fl  = list(self.buf_fl)
            err = list(self.buf_err)

            self.ln_fc.set_ydata(fc)
            self.ln_fa.set_ydata(fa)
            self.ln_fl.set_ydata(fl)
            self.ln_err.set_ydata(err)

            for ax, data in [
                (self.ax_f, fc + fa),
                (self.ax_d, fl),
                (self.ax_e, err),
            ]:
                lo, hi = min(data), max(data)
                margin = max(abs(hi - lo) * 0.15, 0.1)
                ax.set_ylim(lo - margin, hi + margin)

            self.canvas.draw_idle()
        self.root.after(PLOT_TICK_MS, self._refresh_plot)

    def _refresh_metrics(self):
        """Compute and display performance metrics from the RUN-state buffer."""
        if len(self.met_fc) >= 10:
            fc_arr  = list(self.met_fc)
            fa_arr  = list(self.met_fa)
            err_arr = [c - a for c, a in zip(fc_arr, fa_arr)]

            rms  = math.sqrt(sum(e * e for e in err_arr) / len(err_arr))
            peak = max(abs(e) for e in err_arr)
            self._mvars["rms_err"].set(f"{rms:.4f}")
            self._mvars["peak_err"].set(f"{peak:.4f}")

            if HAS_NUMPY and self.fw_state == "RUN" and len(fc_arr) >= 30:
                fc_np = np.asarray(fc_arr, dtype=float)
                fa_np = np.asarray(fa_arr, dtype=float)

                # Amplitude ratio — peak-to-peak
                fc_ptp = fc_np.max() - fc_np.min()
                fa_ptp = fa_np.max() - fa_np.min()
                ratio  = fa_ptp / fc_ptp if fc_ptp > 0.01 else 0.0
                self._mvars["amp_ratio"].set(f"{ratio:.3f}")

                # Phase lag — via normalised cross-correlation
                fc_c = fc_np - fc_np.mean()
                fa_c = fa_np - fa_np.mean()
                if fc_c.std() > 1e-6 and fa_c.std() > 1e-6:
                    corr     = np.correlate(fa_c, fc_c, mode="full")
                    lag_samp = int(np.argmax(corr)) - (len(fc_np) - 1)
                    # positive → fa lags behind fc
                    lag_ms   = -lag_samp * 10.0   # 100 Hz → 10 ms / sample
                    self._mvars["phase_lag"].set(f"{lag_ms:.1f}")
                else:
                    self._mvars["phase_lag"].set("---")
            else:
                if not HAS_NUMPY:
                    self._mvars["amp_ratio"].set("no numpy")
                    self._mvars["phase_lag"].set("no numpy")
                else:
                    self._mvars["amp_ratio"].set("---")
                    self._mvars["phase_lag"].set("---")
        else:
            for k in ("rms_err", "peak_err", "amp_ratio", "phase_lag"):
                self._mvars[k].set("---")

        self.root.after(METRICS_TICK_MS, self._refresh_metrics)

    # ── Serial connection ──────────────────────────────────────────────────────
    def _refresh_ports(self):
        ports = [p.device for p in serial.tools.list_ports.comports()]
        self.cb_port["values"] = ports
        if ports:
            self.sv_port.set(ports[0])

    def _toggle_connect(self):
        if self.ser and self.ser.is_open:
            self._disconnect()
        else:
            self._connect()

    def _connect(self):
        port = self.sv_port.get()
        baud = int(self.sv_baud.get())
        if not port:
            messagebox.showerror("Error", "Select a COM port first.")
            return
        try:
            self.ser = serial.Serial(port, baud, timeout=0.1)
            self.running = True
            threading.Thread(target=self._rx_loop, daemon=True).start()
            self.btn_conn.config(text="  Disconnect  ", bg=C["red"])
            self.lbl_conn.config(text=f"● {port} @ {baud}", fg="#33cc33")
            self._log(f"Connected → {port}  {baud} baud\n", "sys")
        except serial.SerialException as e:
            messagebox.showerror("Connection Error", str(e))

    def _disconnect(self):
        self.running = False
        if self.ser:
            self.ser.close()
            self.ser = None
        self.btn_conn.config(text="  Connect  ", bg=C["green"])
        self.lbl_conn.config(text="● Disconnected", fg=C["err"])
        self._log("Disconnected.\n", "sys")

    def _rx_loop(self):
        buf = b""
        while self.running:
            try:
                chunk = self.ser.read(256)
                if chunk:
                    buf += chunk
                    while b"\n" in buf:
                        line, buf = buf.split(b"\n", 1)
                        self.rx_q.put(line.decode("utf-8", errors="replace").rstrip("\r"))
            except Exception:
                break

    # ── Line parser ────────────────────────────────────────────────────────────
    def _parse(self, line: str):
        # ── DUMP capture — absorb silently until DUMP_END ─────────────────────
        if line == "DUMP_START":
            self._in_dump = True
            self._dump_rows = []
            self._log("DUMP_START\n", "sys")
            return
        if self._in_dump:
            if line == "DUMP_END":
                self._in_dump = False
                n = len(self._dump_rows) - 1   # subtract header row
                self._log(f"DUMP_END — {n} data rows captured\n", "sys")
                self.sv_dump.set(f"{n} rows ready  ({datetime.now().strftime('%H:%M:%S')})")
                self.root.after(200, self._ask_save_dump)
            else:
                self._dump_rows.append(line)
            return

        # ── Tag and log ───────────────────────────────────────────────────────
        tag = "rx"
        if line.startswith("ACK"):       tag = "ack"
        elif line.startswith("NACK"):    tag = "nack"
        elif line.startswith("FAULT"):   tag = "fault"
        elif line.startswith("STATUS"):  tag = "sys"
        self._log(line + "\n", tag)

        # ── JSON telemetry ────────────────────────────────────────────────────
        if line.startswith("{"):
            try:
                d   = json.loads(line)
                fc  = float(d.get("fc", 0.0))
                fa  = float(d.get("fa", 0.0))
                fl  = float(d.get("fl", 0.0))
                st  = str(d.get("st", "IDLE"))
                cy  = int(d.get("cy", 0))

                self.buf_fc.append(fc)
                self.buf_fa.append(fa)
                self.buf_fl.append(fl)
                self.buf_err.append(fc - fa)

                self.fw_state  = st
                self.fw_cycles = cy
                self.sv_state.set(st)
                self.sv_cycles.set(str(cy))

                self._mvars["lv_fc"].set(f"{fc:.3f}")
                self._mvars["lv_fa"].set(f"{fa:.3f}")
                self._mvars["lv_fl"].set(f"{fl:.1f}")

                # Accumulate metrics only during steady-state running
                if st == "RUN":
                    self.met_fc.append(fc)
                    self.met_fa.append(fa)
                else:
                    self.met_fc.clear()
                    self.met_fa.clear()
            except (json.JSONDecodeError, KeyError, ValueError):
                pass
            return

        # ── STATUS line 1: gains ──────────────────────────────────────────────
        # STATUS kp=0.000000 ki=0.000000 kd=0.000000 kff=0.000000 bias=30.0 fmax=999.0
        m = re.match(
            r"STATUS kp=([^\s]+)\s+ki=([^\s]+)\s+kd=([^\s]+)"
            r"\s+kff=([^\s]+)\s+bias=([^\s]+)\s+fmax=([^\s]+)", line)
        if m:
            mapping = zip(
                ("g_kp", "g_ki", "g_kd", "g_kff", "g_bias", "g_fmax"),
                m.groups()
            )
            for key, val in mapping:
                self._gvars[key].set(val)
            return

        # ── STATUS line 2: runtime ────────────────────────────────────────────
        # STATUS fc=... fa=... fl=... pr=... st=... cy=...
        m = re.match(
            r"STATUS fc=([^\s]+)\s+fa=([^\s]+)\s+fl=([^\s]+)"
            r"\s+pr=([^\s]+)\s+st=([^\s]+)\s+cy=([^\s]+)", line)
        if m:
            self._mvars["lv_fc"].set(m.group(1))
            self._mvars["lv_fa"].set(m.group(2))
            self._mvars["lv_fl"].set(m.group(3))
            self._gvars["g_pres"].set(m.group(4))
            self.sv_state.set(m.group(5))
            self.sv_cycles.set(m.group(6))

    # ── Commands ───────────────────────────────────────────────────────────────
    def _send(self, cmd: str):
        if not self.ser or not self.ser.is_open:
            self._log("Not connected.\n", "err")
            return
        try:
            self.ser.write((cmd + "\n").encode())
            self._log(f"→ {cmd}\n", "tx")
        except Exception as e:
            self._log(f"TX error: {e}\n", "err")

    def _apply_gain(self, cmd: str, key: str):
        try:
            val = float(self._gvars[key].get())
        except ValueError:
            messagebox.showerror("Input Error", f"Invalid numeric value for {cmd}.")
            return
        self._send(f"{cmd} {val:.6g}")

    def _apply_all(self):
        for key, cmd in self._gcmds.items():
            self._apply_gain(cmd, key)

    def _start_sine(self):
        try:
            freq   = float(self._svars["s_freq"].get())
            f_mean = float(self._svars["s_fmean"].get())
            amp    = float(self._svars["s_amp"].get())
        except ValueError:
            messagebox.showerror("Input Error", "Enter valid numeric values.")
            return

        if (f_mean - amp) <= 0.0:
            messagebox.showerror("R-ratio Invalid",
                                 "f_mean − amp must be > 0  (piston would lose contact).")
            return
        if not (0.1 <= freq <= 5.0):
            messagebox.showerror("Freq Out of Range", "Frequency must be 0.1 – 5.0 Hz.")
            return

        self.sine_freq = freq
        self.met_fc.clear()
        self.met_fa.clear()
        self._send(f"SINE {freq:.4g} {f_mean:.4g} {amp:.4g}")

    def _estop(self):
        self._send("ESTOP")

    # ── DUMP / CSV ─────────────────────────────────────────────────────────────
    def _do_dump(self):
        """Send DUMP command; CSV save is offered automatically on DUMP_END."""
        self._dump_rows = []
        self._send("DUMP")

    def _ask_save_dump(self):
        n = len(self._dump_rows) - 1
        if n <= 0:
            return
        if messagebox.askyesno("Save CSV", f"{n} rows captured. Save to CSV?"):
            self._save_dump_csv()

    def _save_dump_csv(self):
        ts   = datetime.now().strftime("%Y%m%d_%H%M%S")
        path = filedialog.asksaveasfilename(
            defaultextension=".csv",
            filetypes=[("CSV files", "*.csv"), ("All files", "*.*")],
            initialfile=f"step_response_{ts}.csv",
            initialdir=os.path.dirname(os.path.abspath(__file__)),
        )
        if not path:
            return
        try:
            with open(path, "w", newline="") as f:
                for row in self._dump_rows:
                    f.write(row + "\n")
            self._log(f"[CSV SAVED] {os.path.basename(path)}\n", "sys")
            self.sv_dump.set(f"Saved: {os.path.basename(path)}")
        except OSError as e:
            self._log(f"[CSV ERR] {e}\n", "err")

    def _plot_dump(self):
        if not self._dump_rows:
            messagebox.showinfo("No data", "No DUMP data. Run STEP_START → STEP_STOP → DUMP first.")
            return
        if not HAS_NUMPY:
            messagebox.showinfo("Missing", "numpy is required to plot step response data.")
            return

        # Parse: skip header row, then t_ms,f_actual_kg,f_cmd_kg,flow_duty,pres_duty
        rows = []
        for line in self._dump_rows:
            if line.startswith("t_ms"):
                continue
            parts = line.split(",")
            if len(parts) == 5:
                try:
                    rows.append([float(x) for x in parts])
                except ValueError:
                    pass

        if len(rows) < 2:
            messagebox.showinfo("No data", "Could not parse DUMP rows.")
            return

        data     = np.array(rows)
        t_ms     = data[:, 0] - data[0, 0]
        f_actual = data[:, 1]
        f_cmd    = data[:, 2]
        flow     = data[:, 3]
        pres     = data[:, 4]

        win = tk.Toplevel(self.root)
        win.title("Step / Sine Response")
        win.geometry("960x620")
        win.configure(bg=C["bg"])

        fig = Figure(figsize=(9, 6), dpi=96, facecolor=C["bg"])
        ax1 = fig.add_subplot(211)
        ax2 = fig.add_subplot(212)

        for ax in (ax1, ax2):
            ax.set_facecolor(C["panel"])
            ax.tick_params(colors=C["sys"], labelsize=7)
            for sp in ax.spines.values():
                sp.set_edgecolor(C["border"])

        ax1.plot(t_ms, f_cmd,    color=C["tx"],     lw=1, label="f_cmd")
        ax1.plot(t_ms, f_actual, color=C["value"],  lw=1, label="f_actual")
        ax1.plot(t_ms, f_cmd - f_actual, color=C["err"], lw=0.8,
                 linestyle="--", label="error", alpha=0.7)
        ax1.set_ylabel("Force (kg)", color=C["value"], fontsize=8)
        ax1.set_title(f"Step/Sine Response — {len(rows)} samples @ 1200 Hz",
                      color=C["fg"], fontsize=9)
        ax1.legend(loc="upper right", fontsize=7, facecolor=C["panel"], labelcolor=C["fg"])

        ax2.plot(t_ms, flow, color=C["rx"],     lw=1, label="flow %")
        ax2.plot(t_ms, pres, color=C["orange"], lw=1, label="pres %", linestyle="--")
        ax2.set_ylabel("Duty %", color=C["rx"], fontsize=8)
        ax2.set_xlabel("Time (ms)", color=C["sys"], fontsize=8)
        ax2.legend(loc="upper right", fontsize=7, facecolor=C["panel"], labelcolor=C["fg"])

        # Metrics annotation
        err     = f_cmd - f_actual
        rms_err = float(np.sqrt(np.mean(err ** 2)))
        peak_e  = float(np.max(np.abs(err)))
        ax1.annotate(f"RMS err={rms_err:.4f} kg   Peak err={peak_e:.4f} kg",
                     xy=(0.02, 0.05), xycoords="axes fraction",
                     color=C["sys"], fontsize=7)

        fig.tight_layout(pad=1.2)
        canvas = FigureCanvasTkAgg(fig, master=win)
        canvas.get_tk_widget().pack(fill=tk.BOTH, expand=True)
        canvas.draw()

        # Save button inside popup
        self._flat_btn(win, "Save CSV", C["blue"], self._save_dump_csv
                       ).pack(pady=4)

    # ── Presets ────────────────────────────────────────────────────────────────
    def _save_preset(self):
        name = simpledialog.askstring("Save Preset", "Enter a name for this preset:",
                                      parent=self.root)
        if not name:
            return
        preset = {k: v.get() for k, v in self._gvars.items()}
        presets = self._read_presets()
        presets[name] = preset
        try:
            with open(PRESETS_FILE, "w") as f:
                json.dump(presets, f, indent=2)
            self._log(f"[PRESET SAVED] {name}\n", "sys")
        except OSError as e:
            self._log(f"[PRESET ERR] {e}\n", "err")

    def _load_preset(self):
        presets = self._read_presets()
        if not presets:
            messagebox.showinfo("No presets", "No presets saved yet.")
            return

        win = tk.Toplevel(self.root)
        win.title("Load Preset")
        win.geometry("280x300")
        win.configure(bg=C["bg"])

        lb = tk.Listbox(win, bg=C["widget"], fg=C["fg"],
                        selectbackground=C["blue"],
                        font=("Consolas", 10), relief=tk.FLAT)
        lb.pack(fill=tk.BOTH, expand=True, padx=8, pady=8)
        for n in presets:
            lb.insert(tk.END, n)

        def _apply():
            sel = lb.curselection()
            if not sel:
                return
            name = lb.get(sel[0])
            for k, v in presets[name].items():
                if k in self._gvars:
                    self._gvars[k].set(v)
            self._log(f"[PRESET LOADED] {name}\n", "sys")
            win.destroy()

        self._flat_btn(win, "Load", C["green"], _apply).pack(pady=4)

    def _read_presets(self) -> dict:
        try:
            with open(PRESETS_FILE) as f:
                return json.load(f)
        except Exception:
            return {}

    # ── Log helpers ────────────────────────────────────────────────────────────
    def _log(self, text: str, tag: str = "rx"):
        self.log.config(state=tk.NORMAL)
        self.log.insert(tk.END, text, tag)
        self.log.see(tk.END)
        self.log.config(state=tk.DISABLED)

    def _clear_log(self):
        self.log.config(state=tk.NORMAL)
        self.log.delete("1.0", tk.END)
        self.log.config(state=tk.DISABLED)

    # ── Widget factories ───────────────────────────────────────────────────────
    @staticmethod
    def _card(parent, title: str, **pack_kw) -> tk.Frame:
        outer = tk.Frame(parent, bg=C["border"], padx=1, pady=1)
        outer.pack(**pack_kw)
        tk.Label(outer, text=title, bg=C["border"], fg=C["accent"],
                 font=("Segoe UI", 8, "bold"), anchor="w", padx=4
                 ).pack(fill=tk.X)
        inner = tk.Frame(outer, bg=C["widget"], padx=8, pady=6)
        inner.pack(fill=tk.BOTH, expand=True)
        return inner

    @staticmethod
    def _flat_btn(parent, text, bg, command, font=("Segoe UI", 9),
                  padx=8, pady=4, height=1, width=None) -> tk.Button:
        kw = dict(text=text, bg=bg, fg="#ffffff", relief=tk.FLAT,
                  font=font, padx=padx, pady=pady, height=height,
                  activebackground=bg, activeforeground="#ffffff",
                  cursor="hand2", command=command)
        if width:
            kw["width"] = width
        return tk.Button(parent, **kw)

    def on_close(self):
        self._disconnect()
        self.root.destroy()


# ── Entry point ────────────────────────────────────────────────────────────────
if __name__ == "__main__":
    root = tk.Tk()
    app = PIDTuner(root)
    root.protocol("WM_DELETE_WINDOW", app.on_close)
    root.mainloop()
