# SPDX-License-Identifier: MIT
# See License/MIT-LICENSE.txt. The NatNet SDK files this uses (natnet/) are
# under the OptiTrack Plugins EULA instead: License/License_OptiTrack_Plugin.pdf
"""
theremin_client.py - NatNet client that plays a digital theremin.

Connects to a NatNet server (OptiTrack Motive, or natnet_server.py from this
repo) with the vendored Python NatNetClient and maps rigid body positions
onto the theremin. Pitch and volume are configured separately; each has:

* a rigid body (they can be the same body or two different ones)
* an axis of that body's position (X, Y or Z)
* a zero: the position that means "lowest pitch" / "silent". Press
  "Set zero here" to capture where the body is right now.
* a span: how far (m) you move from zero to reach full scale. Negative
  spans work in the opposite direction.

Defaults: pitch  = body 1, Y, zero 0.0 m, span 2.0 m -> 220..2000 Hz (log)
          volume = body 1, X, zero -1.0 m, span 2.0 m -> 0..1

Everything is editable live in the UI. The theremin's on/off switch, the
Test Sound button and the manual sliders work with or without a stream.

Run it:

    python3 theremin_client.py
    python3 theremin_client.py --server 192.168.1.20 --client 192.168.1.30
    python3 theremin_client.py --pitch-rb 1 --volume-rb 2

Press "Visualizer" to pop out a window showing the sound wave (F11 there
for full screen).

Sound needs sounddevice + numpy (pip install -r requirements.txt); without
them the UI still works and shows a NO SOUND banner.
"""

import argparse
import math
import threading
import time
import tkinter as tk
from tkinter import scrolledtext

from typing import NamedTuple

from natnet import NatNetClient
from theremin import NOTE_NAMES, SCALES, Theremin
from visualizer import Visualizer

# 220 Hz (A3) floor: pure sine tones much lower than this are hard to hear on
# laptop speakers and headphones at normal volume.
PITCH_LO_HZ, PITCH_HI_HZ = 220.0, 2000.0
TICK_MS = 20                 # UI / theremin update period (50 Hz)
STALE_AFTER_S = 1.0          # no data for this long -> "waiting for data"


def map_axis(value: float, in_min: float, in_max: float,
             out_min: float, out_max: float, log: bool = False) -> float:
    """Linear (or log-frequency) map with clamping. Handles inverted ranges."""
    if in_max == in_min:
        return out_min
    t = (value - in_min) / (in_max - in_min)
    t = 0.0 if t < 0.0 else 1.0 if t > 1.0 else t
    if log and out_min > 0.0 and out_max > 0.0:
        # Equal distance = equal musical interval, like a real theremin.
        return out_min * math.exp(t * math.log(out_max / out_min))
    return out_min + t * (out_max - out_min)


class MapConfig(NamedTuple):
    """Plain, immutable copy of one control's mapping settings, so the
    NatNet thread can map positions without touching Tk variables."""
    rb_id: int
    axis: int            # 0 = X, 1 = Y, 2 = Z
    zero: float
    span: float
    out_lo: float
    out_hi: float
    log: bool

    def apply(self, value: float) -> float:
        return map_axis(value - self.zero, 0.0, self.span,
                        self.out_lo, self.out_hi, log=self.log)


class AxisControl:
    """One theremin parameter (pitch or volume) driven by one axis of one
    rigid body: value = map(position[axis] - zero, 0..span -> out range)."""

    def __init__(self, name: str, unit: str, out_lo: float, out_hi: float,
                 rb_id: int, axis: str, zero: float, span: float,
                 log: bool = False) -> None:
        self.name, self.unit = name, unit
        self.out_lo, self.out_hi = out_lo, out_hi
        self.rb_id_v = tk.IntVar(value=rb_id)
        self.axis_v  = tk.StringVar(value=axis)
        self.zero_v  = tk.StringVar(value=f"{zero:.3f}")
        self.span_v  = tk.StringVar(value=f"{span:g}")
        self.log_v   = tk.BooleanVar(value=log)
        self.live_v  = tk.StringVar(value="-")

    def rb_id(self) -> "int | None":
        try:
            return int(self.rb_id_v.get())
        except (ValueError, tk.TclError):
            return None

    def axis_value(self, latest: dict, now: float) -> "float | None":
        """This control's axis of its rigid body, or None if not fresh."""
        sample = latest.get(self.rb_id())
        if sample is None or now - sample[3] > STALE_AFTER_S:
            return None
        return sample["XYZ".index(self.axis_v.get())]

    def config(self) -> "MapConfig | None":
        """Snapshot the settings (Tk thread only); None if the ID is invalid."""
        rb_id = self.rb_id()
        if rb_id is None:
            return None
        return MapConfig(rb_id, "XYZ".index(self.axis_v.get()),
                         _num(self.zero_v.get(), 0.0), _num(self.span_v.get(), 1.0),
                         self.out_lo, self.out_hi, bool(self.log_v.get()))

    def map(self, value: float) -> float:
        cfg = self.config()
        return cfg.apply(value) if cfg else self.out_lo


class ThereminClient:
    def __init__(self, root: tk.Tk, args) -> None:
        self.root = root
        self.running = True

        # ---- NatNet connection state --------------------------------------
        self.server_ip_v  = tk.StringVar(value=args.server)
        self.client_ip_v  = tk.StringVar(value=args.client)
        self.use_mc_v     = tk.BooleanVar(value=not args.unicast)
        self.nn_status_v  = tk.StringVar(value="not connected")
        self._nn: "NatNetClient | None" = None
        self._nn_started_at = 0.0

        # The NatNet SDK calls rigid_body_listener on its own threads, once
        # per rigid body per frame. It stashes the newest sample here under
        # a lock; _tick() on the Tk thread picks it up.
        self._rb_lock = threading.Lock()
        self._rb_latest: dict[int, tuple] = {}     # id -> (x, y, z, t_recv)
        self._rb_count = 0                         # callbacks since last tick
        self._fps = 0.0
        self._fps_t0 = time.monotonic()
        self._fps_n = 0

        # ---- Mapping ------------------------------------------------------
        self.seen_ids_v = tk.StringVar(value="seen: -")
        self.follow_v   = tk.BooleanVar(value=True)
        self._latest: dict[int, tuple] = {}        # Tk-thread copy, for Set zero
        self.pitch_ctl = AxisControl("Pitch", "Hz", PITCH_LO_HZ, PITCH_HI_HZ,
                                     rb_id=args.pitch_rb, axis="Y",
                                     zero=0.0, span=2.0, log=True)
        self.volume_ctl = AxisControl("Volume", "", 0.0, 1.0,
                                      rb_id=args.volume_rb, axis="X",
                                      zero=-1.0, span=2.0)

        # ---- Theremin -----------------------------------------------------
        self.theremin = Theremin()
        self._testing = False          # True while Test Sound owns the synth
        # Mapping used by the NatNet thread to drive the synth directly at
        # stream rate: (pitch MapConfig, volume MapConfig), or None when not
        # following the stream. Republished by the Tk thread every tick;
        # swapping a tuple reference is atomic, so no lock is needed.
        self._live_map: "tuple | None" = None
        self._ui_echo = False          # True while _tick mirrors values onto sliders
        self._direct_n = 0             # synth updates from the NatNet thread
        self.pitch_v  = tk.DoubleVar(value=440.0)
        self.volume_v = tk.DoubleVar(value=0.7)
        self.on_v     = tk.BooleanVar(value=False)
        # Sound shaping (synth only; not driven by NatNet).
        self.glide_v     = tk.DoubleVar(value=args.glide)          # ms
        self.bright_v    = tk.DoubleVar(value=args.brightness)     # 0..1
        self.vib_rate_v  = tk.DoubleVar(value=args.vibrato_rate)   # Hz
        self.vib_depth_v = tk.DoubleVar(value=args.vibrato_depth)  # cents
        self.rev_mix_v   = tk.DoubleVar(value=args.reverb_mix)     # 0..1
        self.rev_decay_v = tk.DoubleVar(value=args.reverb_decay)   # s
        self.lock_v      = tk.BooleanVar(value=args.lock_notes)
        self.scale_v     = tk.StringVar(value=args.scale)
        self.key_v       = tk.StringVar(value=args.key)
        self.note_v      = tk.StringVar(value="")
        self.therm_status_v = tk.StringVar()
        self._viz: "Visualizer | None" = None
        self.theremin.set(pitch=self.pitch_v.get(), volume=self.volume_v.get())

        root.title("NatNet theremin client")
        root.geometry("680x880")
        root.protocol("WM_DELETE_WINDOW", self._close)
        self._build_ui()
        self._refresh_therm_status()
        self._log(f"[theremin] audio: {self.theremin.backend}",
                  "info" if self.theremin.available else "err")
        if args.connect:
            self._connect()
        if args.visualizer:
            self.root.after(200, self._open_visualizer)
        self._tick()

    # ---- UI construction --------------------------------------------------

    def _build_ui(self) -> None:
        tk.Label(self.root, text="THEREMIN  CLIENT",
                 font=("TkDefaultFont", 16, "bold"),
                 bg="#1565C0", fg="white", pady=10).pack(fill="x")

        # --- NatNet connection ------------------------------------------
        nn = tk.LabelFrame(self.root, text="NatNet connection", padx=8, pady=6)
        nn.pack(fill="x", padx=10, pady=(8, 4))
        self._conn_widgets = []
        r1 = tk.Frame(nn); r1.pack(fill="x", pady=2)
        for label, var in (("Server IP:", self.server_ip_v),
                           ("Client IP:", self.client_ip_v)):
            tk.Label(r1, text=label).pack(side="left", padx=(6, 2))
            e = tk.Entry(r1, textvariable=var, width=15, font=("Courier", 10))
            e.pack(side="left")
            self._conn_widgets.append(e)
        for text, val in (("Multicast", True), ("Unicast", False)):
            rb = tk.Radiobutton(r1, text=text, value=val, variable=self.use_mc_v)
            rb.pack(side="left", padx=(8, 0))
            self._conn_widgets.append(rb)
        r2 = tk.Frame(nn); r2.pack(fill="x", pady=(4, 0))
        self.conn_btn = tk.Button(r2, text="Connect", width=12,
                                  command=self._toggle_connection)
        self.conn_btn.pack(side="left")
        tk.Label(r2, textvariable=self.nn_status_v, font=("Courier", 10),
                 fg="#444").pack(side="left", padx=8)

        # --- Mapping ----------------------------------------------------
        mp = tk.LabelFrame(self.root, text="Rigid bodies -> theremin mapping",
                           padx=8, pady=6)
        mp.pack(fill="x", padx=10, pady=4)
        top = tk.Frame(mp); top.pack(fill="x", pady=(0, 2))
        tk.Checkbutton(top, text="Follow rigid bodies", variable=self.follow_v
                       ).pack(side="left")
        tk.Label(top, textvariable=self.seen_ids_v, fg="#666").pack(side="left", padx=8)
        tk.Button(top, text="Set both zeros here",
                  command=lambda: (self._set_zero(self.pitch_ctl),
                                   self._set_zero(self.volume_ctl))
                  ).pack(side="right")
        self._control_ui(mp, self.pitch_ctl, "lowest pitch")
        self._control_ui(mp, self.volume_ctl, "silent")

        # --- Theremin ---------------------------------------------------
        th = tk.LabelFrame(self.root, text="Theremin (digital synth on this machine)",
                           padx=8, pady=6)
        th.pack(fill="x", padx=10, pady=4)
        if not self.theremin.available:
            warn = tk.Frame(th, bg="#FFEBEE", bd=1, relief="solid")
            warn.pack(fill="x", pady=(0, 6))
            tk.Label(warn, text="NO SOUND", bg="#FFEBEE", fg="#B71C1C",
                     font=("TkDefaultFont", 11, "bold")).pack(side="left", padx=8, pady=4)
            tk.Label(warn, text="audio backend not available — "
                     f"{self.theremin.install_hint or self.theremin.backend}",
                     bg="#FFEBEE", fg="#B71C1C", font=("Courier", 10),
                     wraplength=440, justify="left").pack(side="left", padx=4, pady=4)
        ctl = tk.Frame(th); ctl.pack(fill="x", pady=(0, 4))
        self.on_btn = tk.Button(ctl, text="Theremin: OFF", width=16,
                                command=self._toggle_on)
        self.on_btn.pack(side="left")
        tk.Button(ctl, text="Test Sound (1s)", command=self._test_sound,
                  state=("normal" if self.theremin.available else "disabled")
                  ).pack(side="left", padx=6)
        tk.Button(ctl, text="Visualizer ⧉", command=self._open_visualizer
                  ).pack(side="left")
        tk.Label(ctl, text="(F11 in it = full screen)", fg="#666"
                 ).pack(side="left", padx=6)
        tk.Label(th, textvariable=self.therm_status_v, font=("Courier", 10),
                 fg="#444", anchor="w").pack(fill="x")

        self._slider(th, "Pitch (Hz)", PITCH_LO_HZ, PITCH_HI_HZ, self.pitch_v,
                     lambda v: self._to_synth(pitch=v))
        self._slider(th, "Volume", 0.0, 1.0, self.volume_v,
                     lambda v: self._to_synth(volume=v))

        # --- Sound shaping: two columns to keep the window compact -------
        snd = tk.LabelFrame(self.root, text="Sound", padx=8, pady=4)
        snd.pack(fill="x", padx=10, pady=4)
        snd.columnconfigure(1, weight=1)
        snd.columnconfigure(4, weight=1)
        set_ = self.theremin.set
        cells = [
            ("Glide ms",    0.0, 300.0, self.glide_v,     lambda v: set_(glide_ms=v),       "{:.0f}", 1.0),
            ("Brightness",  0.0, 1.0,   self.bright_v,    lambda v: set_(brightness=v),     "{:.2f}", 0.01),
            ("Vibrato Hz",  0.0, 10.0,  self.vib_rate_v,  lambda v: set_(vibrato_hz=v),     "{:.1f}", 0.1),
            ("Vibrato ¢",   0.0, 60.0,  self.vib_depth_v, lambda v: set_(vibrato_cents=v),  "{:.0f}", 1.0),
            ("Reverb mix",  0.0, 1.0,   self.rev_mix_v,   lambda v: set_(reverb_mix=v),     "{:.2f}", 0.01),
            ("Reverb s",    0.2, 6.0,   self.rev_decay_v, lambda v: set_(reverb_decay_s=v), "{:.1f}", 0.1),
        ]
        for i, cell in enumerate(cells):
            self._grid_slider(snd, i // 2, (i % 2) * 3, *cell)
        lock_row = tk.Frame(snd); lock_row.grid(row=3, column=0, columnspan=6, sticky="w")
        tk.Checkbutton(lock_row, text="Lock to nearest note",
                       variable=self.lock_v, command=self._on_lock
                       ).pack(side="left")
        tk.Label(lock_row, text="scale (experimental)").pack(side="left", padx=(6, 2))
        self._scale_menu = tk.OptionMenu(lock_row, self.scale_v, *SCALES,
                                         command=lambda _v: self._on_scale())
        self._scale_menu.config(width=18)
        self._scale_menu.pack(side="left")
        tk.Label(lock_row, text="key").pack(side="left", padx=(6, 2))
        self._key_menu = tk.OptionMenu(lock_row, self.key_v, *NOTE_NAMES,
                                       command=lambda _v: self._on_scale())
        self._key_menu.config(width=3)
        self._key_menu.pack(side="left")
        tk.Label(lock_row, textvariable=self.note_v, font=("Courier", 11, "bold"),
                 fg="#1565C0").pack(side="left", padx=8)
        tk.Label(snd, text="glide 0 = instant · brightness 0 = pure sine · "
                 "vibrato ¢ 0 = off (fades in on held notes) · reverb s = tail length",
                 fg="#666", anchor="w", justify="left", wraplength=560
                 ).grid(row=4, column=0, columnspan=6, sticky="w")
        self._on_scale(log=False)
        self._on_lock(log=False)

        # --- Log --------------------------------------------------------
        lf = tk.LabelFrame(self.root, text="Log", padx=8, pady=6)
        lf.pack(fill="both", expand=True, padx=10, pady=(4, 10))
        tk.Button(lf, text="Clear log", command=self._clear_log).pack(anchor="e")
        self.log = scrolledtext.ScrolledText(lf, height=5, font=("Courier", 10),
                                             state="disabled")
        self.log.pack(fill="both", expand=True)
        self.log.tag_config("info", foreground="#444")
        self.log.tag_config("ok",   foreground="#0a6")
        self.log.tag_config("err",  foreground="#c33")

    def _control_ui(self, parent, ctl: AxisControl, zero_means: str) -> None:
        box = tk.LabelFrame(parent, text=ctl.name, padx=6, pady=4)
        box.pack(fill="x", pady=3)
        r1 = tk.Frame(box); r1.pack(fill="x")
        tk.Label(r1, text="Rigid body").pack(side="left")
        tk.Spinbox(r1, from_=1, to=999, width=4,
                   textvariable=ctl.rb_id_v).pack(side="left", padx=(2, 10))
        tk.Label(r1, text="axis").pack(side="left")
        tk.OptionMenu(r1, ctl.axis_v, "X", "Y", "Z").pack(side="left", padx=(2, 10))
        tk.Label(r1, text="span").pack(side="left")
        tk.Entry(r1, textvariable=ctl.span_v, width=6,
                 font=("Courier", 10)).pack(side="left", padx=2)
        tk.Label(r1, text="m", fg="#666").pack(side="left")
        if ctl.name == "Pitch":
            tk.Checkbutton(r1, text="musical (log) scale",
                           variable=ctl.log_v).pack(side="left", padx=(10, 0))
        r2 = tk.Frame(box); r2.pack(fill="x", pady=(2, 0))
        tk.Label(r2, text=f"zero ({zero_means})").pack(side="left")
        tk.Entry(r2, textvariable=ctl.zero_v, width=8,
                 font=("Courier", 10)).pack(side="left", padx=2)
        tk.Label(r2, text="m", fg="#666").pack(side="left")
        tk.Button(r2, text="Set zero here",
                  command=lambda: self._set_zero(ctl)).pack(side="left", padx=8)
        tk.Label(box, textvariable=ctl.live_v, font=("Courier", 10),
                 fg="#444", anchor="w").pack(fill="x", pady=(2, 0))

    def _set_zero(self, ctl: AxisControl) -> None:
        """Make the rigid body's current position the control's zero."""
        value = ctl.axis_value(self._latest, time.monotonic())
        if value is None:
            self._log(f"!  {ctl.name}: no data for rigid body {ctl.rb_id()} "
                      "yet, so there's nothing to zero to", "err")
            return
        ctl.zero_v.set(f"{value:.3f}")
        self._log(f"[map] {ctl.name} zero = {value:+.3f} m "
                  f"(rigid body {ctl.rb_id()} {ctl.axis_v.get()})", "ok")

    def _on_lock(self, log: bool = True) -> None:
        on = bool(self.lock_v.get())
        self.theremin.set(lock_notes=on)
        # Scale and key only matter while the lock is on.
        for menu in (self._scale_menu, self._key_menu):
            menu.config(state=("normal" if on else "disabled"))
        if not on:
            self.note_v.set("")
        if log:
            self._log(f"[theremin] note lock {'ON' if on else 'OFF'}", "ok")

    def _on_scale(self, log: bool = True) -> None:
        self.theremin.set(scale=self.scale_v.get(), key=self.key_v.get())
        if log:
            self._log(f"[theremin] lock scale: {self.key_v.get()} {self.scale_v.get()}", "ok")

    def _refresh_note(self) -> None:
        if self.lock_v.get():
            note = self.theremin.locked_note()
            self.note_v.set(f"-> {note}" if note else "-> ...")

    def _grid_slider(self, parent, row, col, label, lo, hi, var, apply,
                     fmt, resolution) -> None:
        """Compact label | slider | value cell for the Sound panel."""
        tk.Label(parent, text=label, anchor="w", width=10
                 ).grid(row=row, column=col, sticky="w")
        tk.Scale(parent, variable=var, from_=lo, to=hi, resolution=resolution,
                 orient="horizontal", showvalue=False
                 ).grid(row=row, column=col + 1, sticky="ew", padx=4)
        val = tk.Label(parent, width=5, anchor="e", font=("Courier", 10))
        val.grid(row=row, column=col + 2, sticky="e", padx=(0, 10))

        def on_change(*_):
            try:
                v = float(var.get())
            except (ValueError, tk.TclError):
                return
            val.config(text=fmt.format(v))
            apply(v)
        var.trace_add("write", on_change)
        on_change()

    def _slider(self, parent, label, lo, hi, var, apply, fmt="{:.2f}",
                resolution=None) -> None:
        row = tk.Frame(parent); row.pack(fill="x", pady=2)
        tk.Label(row, text=label, width=11, anchor="w").pack(side="left")
        val = tk.Label(row, width=8, anchor="e", font=("Courier", 10))
        val.pack(side="right")
        tk.Scale(row, variable=var, from_=lo, to=hi,
                 resolution=resolution or (hi - lo) / 400.0,
                 orient="horizontal", showvalue=False
                 ).pack(fill="x", expand=True, side="left", padx=6)

        # A variable trace (not Scale's command=) so both a mouse drag and
        # a programmatic set() from the NatNet mapping reach the synth.
        def on_change(*_):
            try:
                v = float(var.get())
            except (ValueError, tk.TclError):
                return
            val.config(text=fmt.format(v))
            apply(v)
            self._refresh_therm_status()
        var.trace_add("write", on_change)
        on_change()

    # ---- NatNet -----------------------------------------------------------

    def _toggle_connection(self) -> None:
        if self._nn is not None:
            self._disconnect()
        else:
            self._connect()

    def _connect(self) -> None:
        server = self.server_ip_v.get().strip() or "127.0.0.1"
        local = self.client_ip_v.get().strip() or "127.0.0.1"
        multicast = bool(self.use_mc_v.get())

        client = NatNetClient()
        client.set_server_address(server)
        client.set_client_address(local)
        client.set_use_multicast(multicast)
        client.set_print_level(0)        # keep the console quiet
        client.rigid_body_listener = self._on_rigid_body
        try:
            ok = client.run()
        except (Exception, SystemExit) as e:
            # The SDK calls sys.exit() when it can't open the data socket
            # (e.g. bad client IP); don't let that close the window.
            ok = False
            self._log(f"!  NatNet connect error: {e!r}", "err")
        if not ok:
            self._shutdown_client(client)
            self.nn_status_v.set("connect failed (check IPs)")
            self._log("!  could not open NatNet sockets", "err")
            return

        self._nn = client
        self._nn_started_at = time.monotonic()
        with self._rb_lock:
            self._rb_latest.clear()
        mode = "multicast" if multicast else "unicast"
        self.nn_status_v.set(f"connecting to {server} ({mode})...")
        self.conn_btn.config(text="Disconnect")
        for w in self._conn_widgets:
            w.config(state="disabled")
        self._log(f"[natnet] connecting server={server} client={local} ({mode})", "info")

    def _disconnect(self) -> None:
        self._live_map = None
        client, self._nn = self._nn, None
        self._shutdown_client(client)
        self.conn_btn.config(text="Connect")
        self.nn_status_v.set("not connected")
        for ctl in (self.pitch_ctl, self.volume_ctl):
            ctl.live_v.set("-")
        for w in self._conn_widgets:
            w.config(state="normal")
        self._log("[natnet] disconnected", "info")

    @staticmethod
    def _shutdown_client(client) -> None:
        """Stop a NatNetClient without freezing the UI. The SDK's shutdown()
        closes the sockets and joins its threads, and a thread blocked in
        recvfrom() may not wake until the next packet or timeout, so do it
        on a daemon thread."""
        if client is None:
            return
        client.rigid_body_listener = None

        def stop():
            try:
                if client.command_thread is not None and client.data_thread is not None:
                    client.shutdown()
                else:   # run() failed part-way; just close what was opened
                    for s in (client.command_socket, client.data_socket):
                        if s is not None:
                            s.close()
            except Exception:
                pass
        threading.Thread(target=stop, name="natnet-shutdown", daemon=True).start()

    def _on_rigid_body(self, new_id, position, rotation) -> None:
        """NatNet thread: once per rigid body per frame. Keep it tiny."""
        try:
            sample = (float(position[0]), float(position[1]),
                      float(position[2]), time.monotonic())
        except (TypeError, ValueError, IndexError):
            return
        with self._rb_lock:
            self._rb_latest[int(new_id)] = sample
            self._rb_count += 1

        # Drive the synth right here, at stream rate (120 Hz from Motive),
        # instead of waiting up to a UI tick: lower latency, finer motion.
        live = self._live_map
        if live is None or self._testing:
            return
        pitch_cfg, volume_cfg = live
        rb = int(new_id)
        kw = {}
        if pitch_cfg is not None and rb == pitch_cfg.rb_id:
            kw["pitch"] = pitch_cfg.apply(sample[pitch_cfg.axis])
        if volume_cfg is not None and rb == volume_cfg.rb_id:
            kw["volume"] = volume_cfg.apply(sample[volume_cfg.axis])
        if kw:
            self.theremin.set(**kw)
            self._direct_n += 1

    # ---- Main-thread update loop -------------------------------------------

    def _tick(self) -> None:
        if not self.running:
            return
        try:
            self._update_from_natnet()
            self._refresh_note()
        except Exception as e:      # never let one bad frame stop the loop
            self._log(f"!  update error: {e!r}", "err")
        self._after_id = self.root.after(TICK_MS, self._tick)

    def _update_from_natnet(self) -> None:
        client = self._nn
        if client is None:
            return
        now = time.monotonic()
        with self._rb_lock:
            latest = dict(self._rb_latest)
            self._fps_n += self._rb_count
            self._rb_count = 0

        # Rigid body callbacks per second (all bodies).
        if now - self._fps_t0 >= 1.0:
            self._fps = self._fps_n / (now - self._fps_t0)
            self._fps_n, self._fps_t0 = 0, now

        self._latest = latest
        # Publish the current mapping for the NatNet thread.
        self._live_map = ((self.pitch_ctl.config(), self.volume_ctl.config())
                          if self.follow_v.get() else None)
        ids = sorted(latest)
        self.seen_ids_v.set("seen: " + (", ".join(map(str, ids)) if ids else "-"))

        if not client.connected():
            if now - self._nn_started_at > 2.0:
                self.nn_status_v.set("no reply from server - is it streaming?")
            return

        # Each control follows its own rigid body. The NatNet thread has
        # already sent these values to the synth; here we only mirror them
        # onto the sliders and readouts (_ui_echo stops the slider traces
        # from sending a staler copy back to the synth).
        missing = []
        for ctl, var in ((self.pitch_ctl, self.pitch_v),
                         (self.volume_ctl, self.volume_v)):
            value = ctl.axis_value(latest, now)
            if value is None:
                missing.append(ctl.rb_id())
                ctl.live_v.set(f"waiting for rigid body {ctl.rb_id()}")
                continue
            out = ctl.map(value)
            delta = value - _num(ctl.zero_v.get(), 0.0)
            shown = f"{out:.1f} Hz" if ctl.unit == "Hz" else f"{out:.2f}"
            ctl.live_v.set(f"{ctl.axis_v.get()} = {value:+.3f} m   "
                           f"from zero {delta:+.3f} m   -> {shown}")
            if self.follow_v.get():
                self._ui_echo = True
                try:
                    var.set(out)
                finally:
                    self._ui_echo = False

        app = client.get_application_name()
        if missing:
            ids_txt = ", ".join(sorted({str(i) for i in missing}))
            self.nn_status_v.set(f"connected to {app}; waiting for rigid body {ids_txt}")
        else:
            # Callbacks arrive once per rigid body per frame.
            fps = self._fps / max(1, len(ids))
            self.nn_status_v.set(f"streaming from {app} @ ~{fps:.0f} Hz")

    # ---- Theremin controls --------------------------------------------------

    def _toggle_on(self) -> None:
        on = not self.on_v.get()
        self.on_v.set(on)
        self.theremin.set(on=on)
        self.on_btn.config(text=f"Theremin: {'ON' if on else 'OFF'}",
                           relief=("sunken" if on else "raised"))
        self._refresh_therm_status()
        if on and not self.theremin.available:
            self._log(f"[theremin] ON, but audio is silent. Install with: "
                      f"{self.theremin.install_hint}", "err")
        else:
            self._log(f"[theremin] {'ON' if on else 'OFF'}", "ok")

    def _to_synth(self, **kw) -> None:
        """Slider -> synth, except while Test Sound holds the synth at its
        fixed beep, and except when the slider only moved because _tick is
        mirroring the stream (the NatNet thread already set the synth)."""
        if not self._testing and not self._ui_echo:
            self.theremin.set(**kw)

    def _test_sound(self) -> None:
        """Play a 1-second 440 Hz beep so you can confirm audio works."""
        if self._testing:
            return
        self._testing = True
        self.theremin.set(pitch=440.0, volume=0.7, on=True)
        self._log("[theremin] Test Sound: 440 Hz for 1 second", "ok")

        def restore():
            # Back to the sliders and the user's on/off; the sliders may have
            # moved (e.g. following the stream) during the beep.
            self._testing = False
            self.theremin.set(pitch=self.pitch_v.get(), volume=self.volume_v.get(),
                              on=self.on_v.get())
        self.root.after(1000, restore)

    def _open_visualizer(self) -> None:
        """Pop out the waveform window, or bring it forward if it's open."""
        if self._viz is not None:
            self._viz.lift()
            return

        def closed():
            self._viz = None
        self._viz = Visualizer(self.root, self.theremin, on_close=closed)
        self._log("[viz] visualizer open: F11 or double-click for full screen", "ok")

    def _refresh_therm_status(self) -> None:
        if not hasattr(self, "on_v"):
            return
        self.therm_status_v.set(
            f"{'ON ' if self.on_v.get() else 'OFF'} | "
            f"{self.pitch_v.get():7.1f} Hz  vol {self.volume_v.get():.2f} | "
            f"{self.theremin.backend}")

    # ---- Log ----------------------------------------------------------------

    def _log(self, msg: str, tag: str = "info") -> None:
        self.log.configure(state="normal")
        self.log.insert("end", msg + "\n", tag)
        n = int(self.log.index("end-1c").split(".")[0])
        if n > 500:
            self.log.delete("1.0", f"{n - 500}.0")
        self.log.see("end")
        self.log.configure(state="disabled")

    def _clear_log(self) -> None:
        self.log.configure(state="normal")
        self.log.delete("1.0", "end")
        self.log.configure(state="disabled")

    # ---- Shutdown -----------------------------------------------------------

    def _close(self) -> None:
        self.running = False
        if self._viz is not None:
            self._viz.close()
        if getattr(self, "_after_id", None):
            self.root.after_cancel(self._after_id)
        client, self._nn = self._nn, None
        self._shutdown_client(client)
        try:
            self.theremin.close()
        except Exception:
            pass
        self.root.destroy()


def _num(s: str, default: float) -> float:
    try:
        return float(s)
    except (TypeError, ValueError):
        return default


def bring_to_front(root) -> None:
    """Raise a new Tk window above other apps. On macOS a Tk window started
    from a terminal or script can open *behind* the active app, where it's
    easy to miss and clicks go elsewhere. Briefly pin it on top, then let go."""
    root.lift()
    try:
        root.attributes("-topmost", True)
        root.after(500, lambda: root.attributes("-topmost", False))
    except Exception:
        pass
    root.focus_force()


def main() -> None:
    p = argparse.ArgumentParser(description="NatNet-driven digital theremin")
    p.add_argument("--server", default="127.0.0.1",
                   help="NatNet server (Motive) IP (default: 127.0.0.1)")
    p.add_argument("--client", default="127.0.0.1",
                   help="This machine's IP on the server's network (default: 127.0.0.1)")
    p.add_argument("--unicast", action="store_true",
                   help="Use unicast instead of multicast (must match the server)")
    p.add_argument("--rigid-body-id", type=int, default=1,
                   help="Streaming ID of the rigid body for both pitch and volume (default: 1)")
    p.add_argument("--pitch-rb", type=int, default=None,
                   help="Rigid body ID for pitch (default: --rigid-body-id)")
    p.add_argument("--volume-rb", type=int, default=None,
                   help="Rigid body ID for volume (default: --rigid-body-id)")
    p.add_argument("--glide", type=float, default=40.0,
                   help="Pitch glide time in ms; 0 = instant (default: 40)")
    p.add_argument("--brightness", type=float, default=0.5,
                   help="Tone brightness 0..1; 0 = pure sine (default: 0.5)")
    p.add_argument("--vibrato-rate", type=float, default=5.5,
                   help="Vibrato rate in Hz (default: 5.5)")
    p.add_argument("--vibrato-depth", type=float, default=15.0,
                   help="Vibrato depth in cents; 0 = off (default: 15)")
    p.add_argument("--reverb-mix", type=float, default=0.25,
                   help="Reverb mix 0..1; 0 = dry (default: 0.25)")
    p.add_argument("--reverb-decay", type=float, default=1.8,
                   help="Reverb tail length in seconds (default: 1.8)")
    p.add_argument("--no-lock-notes", dest="lock_notes", action="store_false",
                   help="Start with the note lock off (continuous pitch)")
    p.add_argument("--scale", default="Chromatic (all notes)", choices=list(SCALES),
                   help="Scale the note lock uses (experimental; default: all notes)")
    p.add_argument("--key", default="C", choices=list(NOTE_NAMES),
                   help="Root note of --scale (default: C)")
    p.add_argument("--visualizer", action="store_true",
                   help="Open the waveform visualizer window on startup")
    p.add_argument("--no-connect", dest="connect", action="store_false",
                   help="Don't connect on startup; press Connect in the UI")
    args = p.parse_args()
    if args.pitch_rb is None:
        args.pitch_rb = args.rigid_body_id
    if args.volume_rb is None:
        args.volume_rb = args.rigid_body_id

    root = tk.Tk()
    ThereminClient(root, args)
    bring_to_front(root)
    root.mainloop()


if __name__ == "__main__":
    main()
