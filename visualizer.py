# SPDX-License-Identifier: MIT
# See License/MIT-LICENSE.txt. The NatNet SDK files this uses (natnet/) are
# under the OptiTrack Plugins EULA instead: License/License_OptiTrack_Plugin.pdf
"""
visualizer.py - Popout sound-wave visualizer for the theremin.

A separate window that draws what the synth is playing, read from
Theremin.scope() (the newest output samples), about 60 times a second:

* Oscilloscope: the waveform, triggered on a rising zero crossing so it
  stands still on a held note, and zoomed to the current pitch so it always
  shows the same number of cycles. Height follows the real output level, so
  volume swells are visible. A short phosphor-style trail and glow follow the
  trace; its colour runs from blue (low notes) to red (high notes).
* Spectrum: the frequency content on a log axis along the bottom, so the
  harmonics from Brightness and the reverb's spread are visible.
* HUD: the note, its frequency and the volume.

Keys (window focused):
    F11 / double-click   toggle full screen      Esc   leave full screen
    S                    show/hide spectrum      H     show/hide text
    + / -                more/fewer cycles       Q     close the window

Full screen covers the monitor the window is on, so drag it to a projector
or second screen first. Needs numpy (as the synth does); without it the
window just says so.
"""

import colorsys
import math
import tkinter as tk

from theremin import NOTE_NAMES

FRAME_MS = 16               # ~60 fps
BG = "#05070d"
GRID = "#111826"
AXIS = "#1a2333"
TEXT = "#c8d3e6"
DIM_TEXT = "#4a5870"
TRAILS = 4                  # older frames drawn fainter behind the trace
FULL_SCALE = 0.5            # output level that fills the scope's height (synth max_amp)
PITCH_LO, PITCH_HI = 220.0, 2000.0  # colour range (matches the client's pitch range)
SPEC_N = 4096               # FFT size
SPEC_LO, SPEC_HI = 40.0, 12000.0    # spectrum x axis (Hz, log)
SPEC_FLOOR_DB = -90.0
SPEC_FALL_DB = 2.5          # per frame: peaks fall slowly, like an analyser
HINT = "F11 full screen · S spectrum · H hide text · +/- cycles · Q close"


def _hex(rgb) -> str:
    return "#%02x%02x%02x" % tuple(max(0, min(255, int(c * 255))) for c in rgb)


def _mix(rgb, bg_rgb, a: float):
    """`a` of colour over background (Tk canvas has no alpha)."""
    return tuple(a * c + (1.0 - a) * b for c, b in zip(rgb, bg_rgb))


_BG_RGB = tuple(int(BG[i:i + 2], 16) / 255 for i in (1, 3, 5))


class Visualizer:
    """The popout window. Create with the Tk root (or any widget) and the
    Theremin; call close() or let the user close it. `on_close` runs once
    when the window goes away."""

    def __init__(self, master, theremin, on_close=None) -> None:
        self.theremin = theremin
        self.np = getattr(theremin, "_np", None)
        self.on_close = on_close
        self.cycles = 3.0
        self.show_spectrum = True
        self.show_text = True
        self._spec = None           # smoothed spectrum (dB), per x pixel
        self._trail = []            # coords of recent frames, newest last
        self._after = None
        self._closed = False
        self.w, self.h = 960, 540

        top = self.top = tk.Toplevel(master)
        top.title("Theremin visualizer")
        top.geometry(f"{self.w}x{self.h}")
        top.configure(bg=BG)
        top.protocol("WM_DELETE_WINDOW", self.close)
        c = self.canvas = tk.Canvas(top, bg=BG, highlightthickness=0,
                                    width=self.w, height=self.h)
        c.pack(fill="both", expand=True)

        # Drawing order = stacking order: grid, spectrum, trails, glow, core, text.
        self._grid_items = []
        self._spec_fill = c.create_polygon(0, 0, 0, 0, 0, 0, fill=GRID, outline="")
        self._spec_line = c.create_line(0, 0, 0, 0, fill=AXIS, width=1.5)
        self._trail_items = [c.create_line(0, 0, 0, 0, width=2, fill=BG,
                                           capstyle="round", joinstyle="round")
                             for _ in range(TRAILS)]
        self._glow = [c.create_line(0, 0, 0, 0, width=w, fill=BG,
                                    capstyle="round", joinstyle="round")
                      for w in (16, 9, 5)]
        self._core = c.create_line(0, 0, 0, 0, width=2, fill="white",
                                   capstyle="round", joinstyle="round")
        self._note_t = c.create_text(28, 22, anchor="nw", fill=TEXT, text="",
                                     font=("Segoe UI", 44, "bold"))
        self._freq_t = c.create_text(32, 100, anchor="nw", fill=DIM_TEXT, text="",
                                     font=("Consolas", 16))
        self._vol_t = c.create_text(0, 28, anchor="ne", fill=DIM_TEXT, text="",
                                    font=("Consolas", 16))
        self._hint_t = c.create_text(0, 0, anchor="s", fill=DIM_TEXT, text=HINT,
                                     font=("Segoe UI", 10))
        self._msg_t = c.create_text(0, 0, anchor="center", fill="#e57373", text="",
                                    font=("Segoe UI", 18, "bold"), justify="center")

        c.bind("<Configure>", self._on_resize)
        c.bind("<Double-Button-1>", lambda e: self.toggle_fullscreen())
        for seq, fn in (("<F11>", self.toggle_fullscreen),
                        ("<Escape>", lambda: self.set_fullscreen(False)),
                        ("<s>", self._toggle_spectrum), ("<S>", self._toggle_spectrum),
                        ("<h>", self._toggle_text), ("<H>", self._toggle_text),
                        ("<plus>", lambda: self._zoom(+1)), ("<equal>", lambda: self._zoom(+1)),
                        ("<KP_Add>", lambda: self._zoom(+1)),
                        ("<minus>", lambda: self._zoom(-1)),
                        ("<KP_Subtract>", lambda: self._zoom(-1)),
                        ("<q>", self.close), ("<Q>", self.close)):
            top.bind(seq, lambda e, fn=fn: fn())

        if self.np is None:
            c.itemconfig(self._msg_t, text="No waveform to show: numpy is not installed.\n"
                                           "pip install -r requirements.txt")
        elif not getattr(theremin, "available", False):
            c.itemconfig(self._msg_t, text="No audio stream is running, so there is "
                                           "no waveform to show.\n" + theremin.backend)
        self._layout()
        top.focus_force()
        self._frame()

    # ---- window ----------------------------------------------------------

    def lift(self) -> None:
        self.top.deiconify()
        self.top.lift()
        self.top.focus_force()

    def toggle_fullscreen(self) -> None:
        self.set_fullscreen(not bool(self.top.attributes("-fullscreen")))

    def set_fullscreen(self, on: bool) -> None:
        self.top.attributes("-fullscreen", bool(on))
        self.top.focus_force()

    def close(self) -> None:
        if self._closed:
            return
        self._closed = True
        if self._after is not None:
            try:
                self.top.after_cancel(self._after)
            except tk.TclError:
                pass
        try:
            self.top.destroy()
        except tk.TclError:
            pass
        if self.on_close:
            self.on_close()

    def _toggle_spectrum(self) -> None:
        self.show_spectrum = not self.show_spectrum
        self._spec = None
        if not self.show_spectrum:
            for item in (self._spec_fill, self._spec_line):
                self.canvas.coords(item, 0, 0, 0, 0, 0, 0)
        self._layout()

    def _toggle_text(self) -> None:
        self.show_text = not self.show_text
        state = "normal" if self.show_text else "hidden"
        for item in (self._note_t, self._freq_t, self._vol_t, self._hint_t):
            self.canvas.itemconfig(item, state=state)

    def _zoom(self, step: int) -> None:
        self.cycles = max(1.0, min(24.0, self.cycles * (1.25 if step > 0 else 0.8)))
        self._trail.clear()

    def _on_resize(self, event) -> None:
        if (event.width, event.height) != (self.w, self.h):
            self.w, self.h = max(event.width, 50), max(event.height, 50)
            self._spec = None
            self._trail.clear()
            self._layout()

    def _layout(self) -> None:
        """Place the static parts for the current size."""
        c, w, h = self.canvas, self.w, self.h
        for item in self._grid_items:
            c.delete(item)
        self._grid_items = []
        spec_h = int(h * 0.24) if self.show_spectrum else 0
        self.scope_top, self.scope_bot = 0, h - spec_h
        self.spec_top, self.spec_bot = h - spec_h, h
        mid = (self.scope_top + self.scope_bot) / 2
        # Faint graticule: 10 divisions across, 8 down.
        for i in range(1, 10):
            x = w * i / 10
            self._grid_items.append(c.create_line(x, self.scope_top, x, self.scope_bot, fill=GRID))
        for i in range(1, 8):
            y = self.scope_top + (self.scope_bot - self.scope_top) * i / 8
            self._grid_items.append(c.create_line(0, y, w, y, fill=AXIS if i == 4 else GRID))
        if spec_h:
            self._grid_items.append(c.create_line(0, self.spec_top, w, self.spec_top, fill=AXIS))
            for f in (100, 1000, 10000):
                x = self._spec_x(f)
                self._grid_items.append(c.create_line(x, self.spec_top, x, self.spec_bot, fill=GRID))
                self._grid_items.append(c.create_text(
                    x + 4, self.spec_top + 4, anchor="nw", fill=DIM_TEXT,
                    text=f"{f // 1000}k" if f >= 1000 else str(f), font=("Consolas", 9)))
        for item in self._grid_items:
            c.tag_lower(item)
        c.coords(self._vol_t, w - 28, 28)
        c.coords(self._hint_t, w / 2, self.scope_bot - 8)
        c.coords(self._msg_t, w / 2, mid)
        self._mid = mid

    def _spec_x(self, f: float) -> float:
        return self.w * math.log(f / SPEC_LO) / math.log(SPEC_HI / SPEC_LO)

    # ---- drawing -----------------------------------------------------------

    def _frame(self) -> None:
        if self._closed:
            return
        try:
            self._draw()
        except tk.TclError:
            return          # window went away mid-frame
        self._after = self.top.after(FRAME_MS, self._frame)

    def _draw(self) -> None:
        np, th = self.np, self.theremin
        pitch = th.current_pitch()
        _, volume, on = th.snapshot()
        self._draw_text(pitch, volume, on)
        if np is None:
            return
        buf = th.scope()
        sr = th.sample_rate
        level = float(np.max(np.abs(buf[-2048:])))
        color = self._color(pitch)

        # ---- oscilloscope ----
        period = sr / max(pitch, 20.0)
        span = min(self.cycles * period, len(buf) / 2)    # samples across the screen
        end = len(buf) - span                             # latest possible start
        start = end
        seg = buf[int(max(0, end - 2 * period)):int(end)]
        if level > 1e-4 and len(seg) > 2:
            # Latest rising zero crossing, with sub-sample position, keeps
            # the trace still on a steady note.
            idx = np.nonzero((seg[:-1] < 0.0) & (seg[1:] >= 0.0))[0]
            if len(idx):
                i = idx[-1]
                a, b = float(seg[i]), float(seg[i + 1])
                start = int(max(0, end - 2 * period)) + i + a / (a - b)
        n_pts = max(64, self.w // 2)
        xs = np.linspace(0.0, self.w, n_pts)
        t = start + np.linspace(0.0, span, n_pts)
        ys = np.interp(t, np.arange(len(buf)), buf)
        half = (self.scope_bot - self.scope_top) / 2 * 0.85
        ys = self._mid - np.clip(ys / FULL_SCALE, -1.0, 1.0) * half
        coords = np.column_stack([xs, ys]).ravel().tolist()

        self._trail.append(coords)
        del self._trail[:-(TRAILS + 1)]
        c = self.canvas
        # Brightness follows the level a little, so silence looks quiet.
        glow = min(1.0, 0.35 + 2.5 * level)
        for k, item in enumerate(self._trail_items):
            j = len(self._trail) - 2 - k       # older frames, newest first
            if j < 0:
                c.coords(item, 0, 0, 0, 0)
                continue
            c.coords(item, self._trail[j])
            c.itemconfig(item, fill=_hex(_mix(color, _BG_RGB, 0.22 * glow / (k + 1))))
        for item, a in zip(self._glow, (0.10, 0.22, 0.45)):
            c.coords(item, coords)
            c.itemconfig(item, fill=_hex(_mix(color, _BG_RGB, a * glow)))
        c.coords(self._core, coords)
        c.itemconfig(self._core, fill=_hex(_mix((1, 1, 1), color, 0.55 * glow + 0.2)))

        # ---- spectrum ----
        if self.show_spectrum:
            self._draw_spectrum(buf, sr, color)

    def _draw_spectrum(self, buf, sr, color) -> None:
        np = self.np
        x = buf[-SPEC_N:] * np.hanning(SPEC_N)
        mag = np.abs(np.fft.rfft(x)) / (SPEC_N / 4)       # ~1.0 for a full-scale sine
        db = 20.0 * np.log10(mag + 1e-9)
        n_pts = max(64, self.w // 3)
        px = np.linspace(0.0, self.w, n_pts)
        freqs = SPEC_LO * (SPEC_HI / SPEC_LO) ** (px / self.w)
        bins = np.fft.rfftfreq(SPEC_N, 1.0 / sr)
        # Peak in each pixel's band, so narrow harmonics don't vanish.
        e = np.clip(np.searchsorted(bins, freqs), 0, len(db) - 2)
        val = np.maximum.reduceat(db, np.append(e, e[-1] + 1))[:-1]
        val = np.maximum(val, np.interp(freqs, bins, db))
        if self._spec is None or len(self._spec) != n_pts:
            self._spec = val
        else:
            self._spec = np.maximum(val, self._spec - SPEC_FALL_DB)
        top, bot = self.spec_top + 4, self.spec_bot
        t = np.clip((self._spec - SPEC_FLOOR_DB) / -SPEC_FLOOR_DB, 0.0, 1.0)
        ys = bot - t * (bot - top)
        line = np.column_stack([px, ys]).ravel().tolist()
        c = self.canvas
        c.coords(self._spec_line, line)
        c.coords(self._spec_fill, [0, bot] + line + [self.w, bot])
        c.itemconfig(self._spec_line, fill=_hex(_mix(color, _BG_RGB, 0.8)))
        c.itemconfig(self._spec_fill, fill=_hex(_mix(color, _BG_RGB, 0.18)))

    def _draw_text(self, pitch: float, volume: float, on: bool) -> None:
        if not self.show_text:
            return
        c = self.canvas
        locked = self.theremin.locked_note()
        midi = 69.0 + 12.0 * math.log2(max(pitch, 1.0) / 440.0)
        near = int(round(midi))
        name = locked or f"{NOTE_NAMES[near % 12]}{near // 12 - 1}"
        cents = (midi - near) * 100.0
        c.itemconfig(self._note_t, text=name,
                     fill=TEXT if on else DIM_TEXT)
        detail = f"{pitch:7.1f} Hz"
        if not locked:
            detail += f"   {cents:+3.0f}¢"
        c.itemconfig(self._freq_t, text=detail)
        c.itemconfig(self._vol_t, text=(f"vol {volume:.2f}" if on else "OFF"))

    @staticmethod
    def _color(pitch: float):
        t = math.log(max(pitch, 1.0) / PITCH_LO) / math.log(PITCH_HI / PITCH_LO)
        t = min(1.0, max(0.0, t))
        # Blue (low) through cyan, green and yellow to red (high).
        return colorsys.hsv_to_rgb(0.62 * (1.0 - t), 0.75, 1.0)
