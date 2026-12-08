# SPDX-License-Identifier: MIT
# See License/MIT-LICENSE.txt. The NatNet SDK files this uses (natnet/) are
# under the OptiTrack Plugins EULA instead: License/License_OptiTrack_Plugin.pdf
"""
theremin_client.py - NatNet client that plays a digital theremin.

Connects to a NatNet server (OptiTrack Motive, or natnet_server.py from this
repo) with the vendored Python NatNetClient, picks one rigid body, and maps
its position onto the theremin:

* one axis -> pitch  (default: Y, 0..2 m -> 220..2000 Hz, musical/log scale)
* one axis -> volume (default: X, -1..1 m -> 0..1)

Everything is editable live in the UI. The theremin's on/off switch, the
Test Sound button and the manual sliders work with or without a stream.

Run it:

    python3 theremin_client.py
    python3 theremin_client.py --server 192.168.1.20 --client 192.168.1.30
    python3 theremin_client.py --unicast --rigid-body-id 2

Sound needs sounddevice + numpy (pip install -r requirements.txt); without
them the UI still works and shows a NO SOUND banner.
"""

import argparse
import math
import queue
import threading
import time
import tkinter as tk
from tkinter import scrolledtext

from natnet import NatNetClient
from theremin import Theremin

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
        self.rb_id_v       = tk.IntVar(value=args.rigid_body_id)
        self.seen_ids_v    = tk.StringVar(value="seen: -")
        self.pos_v         = tk.StringVar(value="position: -")
        self.follow_v      = tk.BooleanVar(value=True)
        self.pitch_axis_v  = tk.StringVar(value="Y")
        self.pitch_min_v   = tk.StringVar(value="0.0")
        self.pitch_max_v   = tk.StringVar(value="2.0")
        self.pitch_log_v   = tk.BooleanVar(value=True)
        self.volume_axis_v = tk.StringVar(value="X")
        self.volume_min_v  = tk.StringVar(value="-1.0")
        self.volume_max_v  = tk.StringVar(value="1.0")

        # ---- Theremin -----------------------------------------------------
        self.theremin = Theremin()
        self._testing = False          # True while Test Sound owns the synth
        self.pitch_v  = tk.DoubleVar(value=440.0)
        self.volume_v = tk.DoubleVar(value=0.7)
        self.on_v     = tk.BooleanVar(value=False)
        self.therm_status_v = tk.StringVar()
        self.theremin.set(pitch=self.pitch_v.get(), volume=self.volume_v.get())

        root.title("NatNet theremin client")
        root.geometry("640x760")
        root.protocol("WM_DELETE_WINDOW", self._close)
        self._build_ui()
        self._refresh_therm_status()
        self._log(f"[theremin] audio: {self.theremin.backend}",
                  "info" if self.theremin.available else "err")
        if args.connect:
            self._connect()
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
        mp = tk.LabelFrame(self.root, text="Rigid body -> theremin mapping",
                           padx=8, pady=6)
        mp.pack(fill="x", padx=10, pady=4)
        rr = tk.Frame(mp); rr.pack(fill="x", pady=2)
        tk.Label(rr, text="Rigid body ID:").pack(side="left")
        tk.Spinbox(rr, from_=1, to=999, width=5,
                   textvariable=self.rb_id_v).pack(side="left", padx=4)
        tk.Label(rr, textvariable=self.seen_ids_v, fg="#666").pack(side="left", padx=6)
        tk.Checkbutton(rr, text="Follow rigid body", variable=self.follow_v
                       ).pack(side="right")
        tk.Label(mp, textvariable=self.pos_v, font=("Courier", 10),
                 fg="#444", anchor="w").pack(fill="x", pady=(0, 4))

        def axis_row(label, axis_var, min_var, max_var, extra=None):
            row = tk.Frame(mp); row.pack(fill="x", pady=2)
            tk.Label(row, text=label, width=11, anchor="w").pack(side="left")
            tk.Label(row, text="axis").pack(side="left")
            tk.OptionMenu(row, axis_var, "X", "Y", "Z").pack(side="left", padx=4)
            tk.Label(row, text="from").pack(side="left", padx=(8, 2))
            tk.Entry(row, textvariable=min_var, width=6,
                     font=("Courier", 10)).pack(side="left")
            tk.Label(row, text="to").pack(side="left", padx=2)
            tk.Entry(row, textvariable=max_var, width=6,
                     font=("Courier", 10)).pack(side="left")
            tk.Label(row, text="m", fg="#666").pack(side="left", padx=2)
            if extra:
                extra(row)

        axis_row("Pitch", self.pitch_axis_v, self.pitch_min_v, self.pitch_max_v,
                 lambda row: tk.Checkbutton(row, text="musical (log) scale",
                                            variable=self.pitch_log_v
                                            ).pack(side="left", padx=8))
        axis_row("Volume", self.volume_axis_v, self.volume_min_v, self.volume_max_v)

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
        tk.Label(th, textvariable=self.therm_status_v, font=("Courier", 10),
                 fg="#444", anchor="w").pack(fill="x")

        self._slider(th, "Pitch (Hz)", PITCH_LO_HZ, PITCH_HI_HZ, self.pitch_v,
                     lambda v: self._to_synth(pitch=v))
        self._slider(th, "Volume", 0.0, 1.0, self.volume_v,
                     lambda v: self._to_synth(volume=v))

        # --- Log --------------------------------------------------------
        lf = tk.LabelFrame(self.root, text="Log", padx=8, pady=6)
        lf.pack(fill="both", expand=True, padx=10, pady=(4, 10))
        tk.Button(lf, text="Clear log", command=self._clear_log).pack(anchor="e")
        self.log = scrolledtext.ScrolledText(lf, height=10, font=("Courier", 10),
                                             state="disabled")
        self.log.pack(fill="both", expand=True)
        self.log.tag_config("info", foreground="#444")
        self.log.tag_config("ok",   foreground="#0a6")
        self.log.tag_config("err",  foreground="#c33")

    def _slider(self, parent, label, lo, hi, var, apply) -> None:
        row = tk.Frame(parent); row.pack(fill="x", pady=2)
        tk.Label(row, text=label, width=11, anchor="w").pack(side="left")
        val = tk.Label(row, width=8, anchor="e", font=("Courier", 10))
        val.pack(side="right")
        tk.Scale(row, variable=var, from_=lo, to=hi, resolution=(hi - lo) / 400.0,
                 orient="horizontal", showvalue=False
                 ).pack(fill="x", expand=True, side="left", padx=6)

        # A variable trace (not Scale's command=) so both a mouse drag and
        # a programmatic set() from the NatNet mapping reach the synth.
        def on_change(*_):
            try:
                v = float(var.get())
            except (ValueError, tk.TclError):
                return
            val.config(text=f"{v:.2f}")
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
        client, self._nn = self._nn, None
        self._shutdown_client(client)
        self.conn_btn.config(text="Connect")
        self.nn_status_v.set("not connected")
        self.pos_v.set("position: -")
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

    # ---- Main-thread update loop -------------------------------------------

    def _tick(self) -> None:
        if not self.running:
            return
        try:
            self._update_from_natnet()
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

        # Callbacks per second for the tracked bodies (~ frame rate).
        if now - self._fps_t0 >= 1.0:
            self._fps = self._fps_n / (now - self._fps_t0)
            self._fps_n, self._fps_t0 = 0, now

        ids = sorted(latest)
        self.seen_ids_v.set("seen: " + (", ".join(map(str, ids)) if ids else "-"))

        if not client.connected():
            if now - self._nn_started_at > 2.0:
                self.nn_status_v.set("no reply from server - is it streaming?")
            return

        try:
            target = int(self.rb_id_v.get())
        except (ValueError, tk.TclError):
            return
        sample = latest.get(target)
        if sample is None or now - sample[3] > STALE_AFTER_S:
            self.nn_status_v.set(f"connected to {client.get_application_name()}; "
                                 f"waiting for rigid body {target}")
            return
        self.nn_status_v.set(f"streaming from {client.get_application_name()} "
                             f"@ ~{self._fps:.0f} Hz")

        x, y, z, _ = sample
        self.pos_v.set(f"position (id={target}):  X={x:+.3f}  Y={y:+.3f}  Z={z:+.3f} m")
        if not self.follow_v.get():
            return

        coords = {"X": x, "Y": y, "Z": z}
        pitch = map_axis(coords.get(self.pitch_axis_v.get(), y),
                         _num(self.pitch_min_v.get(), 0.0),
                         _num(self.pitch_max_v.get(), 2.0),
                         PITCH_LO_HZ, PITCH_HI_HZ, log=self.pitch_log_v.get())
        volume = map_axis(coords.get(self.volume_axis_v.get(), x),
                          _num(self.volume_min_v.get(), -1.0),
                          _num(self.volume_max_v.get(), 1.0),
                          0.0, 1.0)
        # Setting the slider vars fires their traces, which push the values
        # into the synth and refresh the status line.
        self.pitch_v.set(pitch)
        self.volume_v.set(volume)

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
        fixed beep (otherwise the stream would overwrite it within a tick)."""
        if not self._testing:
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
                   help="Streaming ID of the rigid body to follow (default: 1)")
    p.add_argument("--no-connect", dest="connect", action="store_false",
                   help="Don't connect on startup; press Connect in the UI")
    args = p.parse_args()

    root = tk.Tk()
    ThereminClient(root, args)
    bring_to_front(root)
    root.mainloop()


if __name__ == "__main__":
    main()
