#!/usr/bin/env python3
"""
ESP32 Load Cell & Actuator GUI Controller
------------------------------------------
Requires:  pyserial  matplotlib
Install:   pip install -r requirements.txt
"""

import tkinter as tk
from tkinter import ttk, scrolledtext, messagebox
import serial
import serial.tools.list_ports
import threading
import queue
import re
import json
import os
from collections import deque

CAL_FILE = os.path.join(os.path.dirname(os.path.abspath(__file__)), "cal_data.json")

try:
    import matplotlib
    matplotlib.use("TkAgg")
    from matplotlib.figure import Figure
    from matplotlib.backends.backend_tkagg import FigureCanvasTkAgg
    HAS_PLOT = True
except ImportError:
    HAS_PLOT = False

# ──────────────────────────────────────────────────────────────────────────────
#  Colour palette
# ──────────────────────────────────────────────────────────────────────────────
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

PLOT_POINTS = 300


# ──────────────────────────────────────────────────────────────────────────────
class App:
    def __init__(self, root: tk.Tk):
        self.root = root
        self.root.title("ESP32 — Load Cell & Actuator Controller")
        self.root.geometry("1180x780")
        self.root.configure(bg=C["bg"])
        self.root.resizable(True, True)

        self.ser: serial.Serial | None = None
        self.running = False
        self.rx_q: queue.Queue = queue.Queue()

        self.v_buf = deque([0.0] * PLOT_POINTS, maxlen=PLOT_POINTS)
        self.w_buf = deque([0.0] * PLOT_POINTS, maxlen=PLOT_POINTS)

        self.sv_voltage = tk.StringVar(value="---")
        self.sv_weight  = tk.StringVar(value="---")
        self.sv_sps     = tk.StringVar(value="---")
        self.sv_piston  = tk.StringVar(value="NEUTRAL")

        self._pending_zero_v: float | None = None  # accumulates cal zero across lines

        self._style()
        self._build_topbar()
        self._build_main()
        self._poll()

    # ── ttk style ─────────────────────────────────────────────────────────────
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

    # ── top connection bar ────────────────────────────────────────────────────
    def _build_topbar(self):
        bar = tk.Frame(self.root, bg=C["panel"], pady=7, padx=12)
        bar.pack(fill=tk.X)

        def lbl(text):
            return tk.Label(bar, text=text, bg=C["panel"], fg=C["fg"],
                            font=("Segoe UI", 9))

        lbl("Port:").pack(side=tk.LEFT)
        self.sv_port = tk.StringVar()
        self.cb_port = ttk.Combobox(bar, textvariable=self.sv_port,
                                    width=11, state="readonly")
        self.cb_port.pack(side=tk.LEFT, padx=(3, 10))

        lbl("Baud:").pack(side=tk.LEFT)
        self.sv_baud = tk.StringVar(value="115200")
        ttk.Combobox(bar, textvariable=self.sv_baud, width=8, state="readonly",
                     values=["9600","19200","38400","57600",
                             "115200","230400","460800","921600"]
                     ).pack(side=tk.LEFT, padx=(3, 10))

        self._flat_btn(bar, "⟳", C["border"], self._refresh_ports,
                       padx=6).pack(side=tk.LEFT, padx=(0, 6))

        self.btn_conn = self._flat_btn(bar, "  Connect  ", C["green"],
                                       self._toggle_connect,
                                       font=("Segoe UI", 9, "bold"))
        self.btn_conn.pack(side=tk.LEFT, padx=(0, 10))

        self.lbl_status = tk.Label(bar, text="● Disconnected",
                                   bg=C["panel"], fg=C["err"],
                                   font=("Segoe UI", 9, "bold"))
        self.lbl_status.pack(side=tk.LEFT)

        self._refresh_ports()

    # ── main split layout ─────────────────────────────────────────────────────
    def _build_main(self):
        main = tk.Frame(self.root, bg=C["bg"])
        main.pack(fill=tk.BOTH, expand=True, padx=8, pady=6)

        # left column — fixed 310 px wide
        left = tk.Frame(main, bg=C["bg"], width=310)
        left.pack(side=tk.LEFT, fill=tk.Y, padx=(0, 6))
        left.pack_propagate(False)

        self._build_readings(left)
        self._build_loadcell(left)
        self._build_actuator(left, "Pressure Actuator  [DIR=GPIO27  PWM=GPIO14]", "PA")
        self._build_actuator(left, "Flow Actuator  [DIR=GPIO12  PWM=GPIO13]", "FA")
        self._build_piston(left)

        self._flat_btn(left, "⛔  ACT STOP ALL", C["red"],
                       lambda: self._send("ACT STOP"),
                       font=("Segoe UI", 10, "bold"), height=2
                       ).pack(fill=tk.X, padx=2, pady=(4, 0))

        # right column — expands to fill remaining space
        right = tk.Frame(main, bg=C["bg"])
        right.pack(side=tk.LEFT, fill=tk.BOTH, expand=True)

        if HAS_PLOT:
            self._build_plot(right)

        self._build_log(right)

    # ── live readings card ────────────────────────────────────────────────────
    def _build_readings(self, parent):
        card = self._card(parent, "Live Readings", fill=tk.X, pady=(0, 5))

        rows = [
            ("Voltage", self.sv_voltage, "V"),
            ("Weight",  self.sv_weight,  "kg"),
            ("SPS",     self.sv_sps,     "Sa/s"),
        ]
        for label, var, unit in rows:
            r = tk.Frame(card, bg=C["widget"])
            r.pack(fill=tk.X, pady=2)
            tk.Label(r, text=label, bg=C["widget"], fg=C["accent"],
                     width=9, anchor="w",
                     font=("Segoe UI", 9)).pack(side=tk.LEFT)
            tk.Label(r, textvariable=var, bg=C["widget"], fg=C["value"],
                     font=("Consolas", 13, "bold"),
                     width=11, anchor="e").pack(side=tk.LEFT)
            tk.Label(r, text=unit, bg=C["widget"], fg=C["sys"],
                     font=("Segoe UI", 9)).pack(side=tk.LEFT, padx=(5, 0))

    # ── load cell card ────────────────────────────────────────────────────────
    def _build_loadcell(self, parent):
        card = self._card(parent, "Load Cell", fill=tk.X, pady=(0, 5))

        r1 = tk.Frame(card, bg=C["widget"])
        r1.pack(fill=tk.X, pady=2)
        self._flat_btn(r1, "▶ RD",   C["green"], lambda: self._send("RD")).pack(side=tk.LEFT, padx=2)
        self._flat_btn(r1, "■ STOP", C["red"],   lambda: self._send("STOP")).pack(side=tk.LEFT, padx=2)
        self._flat_btn(r1, "CAL",    C["blue"],  lambda: self._send("CAL")).pack(side=tk.LEFT, padx=2)
        self._flat_btn(r1, "OK",     C["blue"],  lambda: self._send("OK")).pack(side=tk.LEFT, padx=2)
        self._flat_btn(r1, "↑ Cal",  C["orange"], self._send_saved_cal).pack(side=tk.LEFT, padx=2)

        r2 = tk.Frame(card, bg=C["widget"])
        r2.pack(fill=tk.X, pady=(4, 2))
        tk.Label(r2, text="Known weight:", bg=C["widget"], fg=C["fg"],
                 font=("Segoe UI", 9)).pack(side=tk.LEFT)
        self.ent_kwv = tk.Entry(r2, width=8, bg=C["border"], fg=C["fg"],
                                insertbackground=C["fg"], relief=tk.FLAT,
                                font=("Consolas", 10))
        self.ent_kwv.insert(0, "10.0")
        self.ent_kwv.pack(side=tk.LEFT, padx=(4, 2))
        tk.Label(r2, text="kg", bg=C["widget"], fg=C["sys"],
                 font=("Segoe UI", 9)).pack(side=tk.LEFT)
        self._flat_btn(r2, "Set KWV", C["blue"], self._send_kwv
                       ).pack(side=tk.LEFT, padx=(6, 0))

    # ── actuator card (reused for PA and FA) ──────────────────────────────────
    def _build_actuator(self, parent, title: str, prefix: str):
        card = self._card(parent, title, fill=tk.X, pady=(0, 5))

        spd_row = tk.Frame(card, bg=C["widget"])
        spd_row.pack(fill=tk.X, pady=(0, 4))

        tk.Label(spd_row, text="Speed:", bg=C["widget"], fg=C["fg"],
                 font=("Segoe UI", 9)).pack(side=tk.LEFT)

        spd_var = tk.IntVar(value=50)
        spd_lbl = tk.Label(spd_row, text=" 50%", bg=C["widget"], fg=C["value"],
                           font=("Consolas", 11, "bold"), width=5)
        spd_lbl.pack(side=tk.RIGHT)

        ttk.Scale(spd_row, from_=1, to=100, variable=spd_var,
                  orient=tk.HORIZONTAL,
                  command=lambda v, l=spd_lbl: l.config(text=f"{int(float(v)):3d}%")
                  ).pack(side=tk.LEFT, fill=tk.X, expand=True, padx=(4, 2))

        btn_row = tk.Frame(card, bg=C["widget"])
        btn_row.pack(fill=tk.X)

        self._flat_btn(btn_row, "▲ Extend",
                       C["green"],
                       lambda p=prefix, v=spd_var: self._send(f"{p}+ {v.get()}"),
                       width=9).pack(side=tk.LEFT, padx=2)
        self._flat_btn(btn_row, "▼ Retract",
                       C["orange"],
                       lambda p=prefix, v=spd_var: self._send(f"{p}- {v.get()}"),
                       width=9).pack(side=tk.LEFT, padx=2)
        self._flat_btn(btn_row, "■ Stop",
                       C["red"],
                       lambda p=prefix: self._send(f"{p} STOP"),
                       width=7).pack(side=tk.LEFT, padx=2)

    # ── piston direction card ─────────────────────────────────────────────────
    def _build_piston(self, parent):
        card = self._card(parent, "Piston Direction  [GPIO25 / GPIO26]",
                          fill=tk.X, pady=(0, 5))

        # Mode selector row
        mode_row = tk.Frame(card, bg=C["widget"])
        mode_row.pack(fill=tk.X, pady=(0, 4))
        tk.Label(mode_row, text="Mode:", bg=C["widget"], fg=C["accent"],
                 font=("Segoe UI", 9)).pack(side=tk.LEFT)
        self.sv_piston_mode = tk.StringVar(value="Toggle")
        for mode in ("Study", "Toggle"):
            tk.Radiobutton(mode_row, text=mode, variable=self.sv_piston_mode,
                           value=mode, bg=C["widget"], fg=C["fg"],
                           selectcolor=C["border"], activebackground=C["widget"],
                           activeforeground=C["fg"],
                           font=("Segoe UI", 9)
                           ).pack(side=tk.LEFT, padx=(6, 0))

        # Status row
        status_row = tk.Frame(card, bg=C["widget"])
        status_row.pack(fill=tk.X, pady=(0, 4))
        tk.Label(status_row, text="State:", bg=C["widget"], fg=C["accent"],
                 font=("Segoe UI", 9)).pack(side=tk.LEFT)
        tk.Label(status_row, textvariable=self.sv_piston,
                 bg=C["widget"], fg=C["value"],
                 font=("Consolas", 11, "bold")).pack(side=tk.LEFT, padx=(6, 0))

        # Button row — UP/DOWN use press/release; STOP is always momentary click
        btn_row = tk.Frame(card, bg=C["widget"])
        btn_row.pack(fill=tk.X)

        btn_up   = self._flat_btn(btn_row, "▲ UP",   C["green"], lambda: None, width=8)
        btn_down = self._flat_btn(btn_row, "▼ DOWN",  C["orange"], lambda: None, width=8)
        btn_stop = self._flat_btn(btn_row, "■ STOP",  C["red"],
                                  lambda: self._send("PISTON STOP"), width=8)

        btn_up.pack(side=tk.LEFT, padx=2)
        btn_down.pack(side=tk.LEFT, padx=2)
        btn_stop.pack(side=tk.LEFT, padx=2)

        def _press(cmd):
            self._send(cmd)

        def _release(_event):
            if self.sv_piston_mode.get() == "Toggle":
                self._send("PISTON STOP")

        btn_up.bind("<ButtonPress-1>",   lambda e: _press("PISTON UP"))
        btn_up.bind("<ButtonRelease-1>", _release)
        btn_down.bind("<ButtonPress-1>",   lambda e: _press("PISTON DOWN"))
        btn_down.bind("<ButtonRelease-1>", _release)

    # ── matplotlib plot ───────────────────────────────────────────────────────
    def _build_plot(self, parent):
        card = self._card(parent, "Live ADC Plot",
                          fill=tk.BOTH, expand=True, pady=(0, 5))

        self.fig  = Figure(figsize=(1, 1), dpi=96, facecolor=C["bg"])
        self.ax_v = self.fig.add_subplot(211)
        self.ax_w = self.fig.add_subplot(212)

        for ax, ylabel, colour in (
            (self.ax_v, "Voltage (V)", C["rx"]),
            (self.ax_w, "Weight (kg)", C["value"]),
        ):
            ax.set_facecolor(C["panel"])
            ax.tick_params(colors=C["sys"], labelsize=7)
            ax.set_ylabel(ylabel, color=colour, fontsize=8)
            for sp in ax.spines.values():
                sp.set_edgecolor(C["border"])

        self.ax_w.set_xlabel("samples", color=C["sys"], fontsize=8)
        self.fig.tight_layout(pad=1.2)

        self.line_v, = self.ax_v.plot([], [], color=C["rx"],    lw=1)
        self.line_w, = self.ax_w.plot([], [], color=C["value"], lw=1)

        self.canvas = FigureCanvasTkAgg(self.fig, master=card)
        self.canvas.get_tk_widget().pack(fill=tk.BOTH, expand=True)
        self._refresh_plot()

    def _refresh_plot(self):
        if HAS_PLOT and hasattr(self, "line_v"):
            xs = list(range(PLOT_POINTS))
            vd = list(self.v_buf)
            wd = list(self.w_buf)

            self.line_v.set_data(xs, vd)
            self.line_w.set_data(xs, wd)

            for ax, data in ((self.ax_v, vd), (self.ax_w, wd)):
                ax.set_xlim(0, PLOT_POINTS)
                lo, hi = min(data), max(data)
                margin = max(abs(hi - lo) * 0.1, 1e-4)
                ax.set_ylim(lo - margin, hi + margin)

            self.canvas.draw_idle()
        self.root.after(120, self._refresh_plot)

    # ── serial log ────────────────────────────────────────────────────────────
    def _build_log(self, parent):
        card = self._card(parent, "Serial Log",
                          fill=tk.BOTH, expand=not HAS_PLOT, pady=0)

        self.log = scrolledtext.ScrolledText(
            card, bg=C["bg"], fg=C["fg"],
            font=("Consolas", 9), state=tk.DISABLED,
            height=10 if HAS_PLOT else 30,
            relief=tk.FLAT, insertbackground=C["fg"])
        self.log.pack(fill=tk.BOTH, expand=True)
        self.log.tag_config("rx",  foreground=C["rx"])
        self.log.tag_config("tx",  foreground=C["tx"])
        self.log.tag_config("err", foreground=C["err"])
        self.log.tag_config("sys", foreground=C["sys"])

        tk.Button(card, text="Clear", command=self._clear_log,
                  bg=C["border"], fg=C["fg"], relief=tk.FLAT,
                  font=("Segoe UI", 8), padx=6
                  ).pack(anchor="e", pady=(2, 0))

    # ── serial ────────────────────────────────────────────────────────────────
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
            self.lbl_status.config(text=f"● {port} @ {baud}", fg="#33cc33")
            self._log(f"Connected → {port}  {baud} baud\n", "sys")
            cal = self._load_cal()
            if cal:
                offset_v, scale_kgv = cal
                self.root.after(500, lambda: self._send(f"SET_CAL {offset_v:.6f} {scale_kgv:.6f}"))
        except serial.SerialException as e:
            messagebox.showerror("Connection Error", str(e))

    def _disconnect(self):
        self.running = False
        if self.ser:
            self.ser.close()
            self.ser = None
        self.btn_conn.config(text="  Connect  ", bg=C["green"])
        self.lbl_status.config(text="● Disconnected", fg=C["err"])
        self._log("Disconnected.\n", "sys")

    def _rx_loop(self):
        buf = b""
        while self.running:
            try:
                chunk = self.ser.read(128)
                if chunk:
                    buf += chunk
                    while b"\n" in buf:
                        line, buf = buf.split(b"\n", 1)
                        self.rx_q.put(
                            line.decode("utf-8", errors="replace").rstrip("\r"))
            except Exception:
                break

    def _poll(self):
        try:
            while True:
                self._parse(self.rx_q.get_nowait())
        except queue.Empty:
            pass
        self.root.after(40, self._poll)

    def _parse(self, line: str):
        self._log(line + "\n", "rx")

        # "0.01234V  5.678 kg"  or  "[+CLIP]  0.01234V  5.678 kg"
        m = re.search(r'([\d.]+)V\s+([\d.]+)\s*kg', line)
        if m:
            v, w = float(m.group(1)), float(m.group(2))
            self.sv_voltage.set(f"{v:.5f}")
            self.sv_weight.set(f"{w:.3f}")
            self.v_buf.append(v)
            self.w_buf.append(w)
            return

        # "0.01234V  (not calibrated)"
        m = re.search(r'([\d.]+)V\s+\(not calibrated\)', line)
        if m:
            v = float(m.group(1))
            self.sv_voltage.set(f"{v:.5f}")
            self.sv_weight.set("N/CAL")
            self.v_buf.append(v)
            return

        # "[SPS: 1200]"
        m = re.search(r'\[SPS:\s*(\d+)\]', line)
        if m:
            self.sv_sps.set(m.group(1))

        # "[PISTON] UP / DOWN / NEUTRAL" from actuator_service printf
        m = re.search(r'\[PISTON\]\s*(UP|DOWN|NEUTRAL)', line, re.IGNORECASE)
        if m:
            self.sv_piston.set(m.group(1).upper())

        # Calibration complete — "  Zero voltage  : 0.012345 V"
        m = re.search(r'Zero voltage\s*:\s*([\d.]+)\s*V', line)
        if m:
            self._pending_zero_v = float(m.group(1))

        # "  Scale factor  : 1234.5678 kg/V"  — save both when seen together
        m = re.search(r'Scale factor\s*:\s*([\d.]+)\s*kg/V', line)
        if m and self._pending_zero_v is not None:
            self._save_cal(self._pending_zero_v, float(m.group(1)))
            self._pending_zero_v = None

    def _send(self, cmd: str):
        if not self.ser or not self.ser.is_open:
            self._log("Not connected.\n", "err")
            return
        try:
            self.ser.write((cmd + "\n").encode())
            self._log(f"→ {cmd}\n", "tx")
        except Exception as e:
            self._log(f"TX error: {e}\n", "err")

    def _send_kwv(self):
        val = self.ent_kwv.get().strip()
        try:
            float(val)
        except ValueError:
            messagebox.showerror("Input Error", "Enter a valid numeric weight (kg).")
            return
        self._send(f"KWV - {val}")

    # ── calibration persistence ───────────────────────────────────────────────
    def _save_cal(self, offset_v: float, scale_kgv: float):
        try:
            with open(CAL_FILE, "w") as f:
                json.dump({"offset_v": offset_v, "scale_kgv": scale_kgv}, f, indent=2)
            self._log(f"[CAL SAVED] offset={offset_v:.6f} V  scale={scale_kgv:.6f} kg/V\n", "sys")
        except Exception as e:
            self._log(f"[CAL SAVE ERR] {e}\n", "err")

    def _load_cal(self):
        try:
            with open(CAL_FILE) as f:
                d = json.load(f)
            return float(d["offset_v"]), float(d["scale_kgv"])
        except Exception:
            return None

    def _send_saved_cal(self):
        cal = self._load_cal()
        if cal is None:
            self._log("No saved calibration found.\n", "err")
            return
        offset_v, scale_kgv = cal
        self._send(f"SET_CAL {offset_v:.6f} {scale_kgv:.6f}")

    # ── log helpers ───────────────────────────────────────────────────────────
    def _log(self, text: str, tag: str = "rx"):
        self.log.config(state=tk.NORMAL)
        self.log.insert(tk.END, text, tag)
        self.log.see(tk.END)
        self.log.config(state=tk.DISABLED)

    def _clear_log(self):
        self.log.config(state=tk.NORMAL)
        self.log.delete("1.0", tk.END)
        self.log.config(state=tk.DISABLED)

    # ── widget helpers ────────────────────────────────────────────────────────
    @staticmethod
    def _card(parent, title: str, **pack_kw) -> tk.Frame:
        """
        Creates a titled card widget, packs the outer frame into parent
        using pack_kw, and returns the inner content frame.
        """
        outer = tk.Frame(parent, bg=C["border"], padx=1, pady=1)
        outer.pack(**pack_kw)                           # ← fix: pack outer here
        tk.Label(outer, text=title, bg=C["border"], fg=C["accent"],
                 font=("Segoe UI", 8, "bold"), anchor="w", padx=4
                 ).pack(fill=tk.X)
        inner = tk.Frame(outer, bg=C["widget"], padx=8, pady=6)
        inner.pack(fill=tk.BOTH, expand=True)
        return inner                                    # caller adds widgets here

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


# ──────────────────────────────────────────────────────────────────────────────
if __name__ == "__main__":
    root = tk.Tk()
    app = App(root)
    root.protocol("WM_DELETE_WINDOW", app.on_close)
    root.mainloop()
