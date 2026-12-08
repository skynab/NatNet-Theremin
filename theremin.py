# SPDX-License-Identifier: MIT
# See License/MIT-LICENSE.txt. The NatNet SDK files this uses (natnet/) are
# under the OptiTrack Plugins EULA instead: License/License_OptiTrack_Plugin.pdf
"""
theremin.py - Tiny digital theremin synth.

Plays a continuous tone at the current pitch and volume on the default audio
output device. The pitch, volume, on/off, glide and brightness can be changed
at any time from any thread (lock-protected).

Two things make it sound like a theremin rather than a test tone:

* Glide: the synth eases toward each new pitch one sample at a time (in
  log-frequency, so every interval takes the same time) instead of jumping
  whenever a new value arrives. That turns 50 Hz control updates into a
  smooth portamento and softens tracking jitter. Volume eases the same way
  with a short fixed time so it never clicks.
* Tone: the oscillator adds a few harmonics on top of the fundamental, like
  a real theremin's slightly distorted oscillator. Brightness 0 is a pure
  sine; higher values sound more voice- or violin-like. The mix is scaled so
  loudness stays about the same at any brightness.

Uses sounddevice + numpy when available; falls back to a silent stub
otherwise (the rest of the app keeps working — you just hear nothing).

Install audio support with:
    pip install sounddevice numpy
"""

import math
import threading


# Relative level of harmonics 2, 3, 4, ... at brightness 1.0. Strong 2nd
# and 3rd, falling off quickly: a warm, vocal theremin-like spectrum.
HARMONICS = (0.45, 0.30, 0.12, 0.08, 0.05, 0.03)

AMP_SMOOTH_MS = 10.0   # volume / on-off easing; short enough to feel instant


class Theremin:
    """
    Theremin voice. Construct one, then call set(pitch=..., volume=...,
    on=..., glide_ms=..., brightness=...) to update it live. Always call
    close() when done.

    Attributes after construction:
        available  True if real audio output is wired up, False if silent.
        backend    Short string describing what's playing (or "silent").
    """

    def __init__(self, sample_rate: int = 44100, max_amp: float = 0.5,
                 start_stream: bool = True) -> None:
        self.sample_rate = sample_rate
        self.max_amp = max_amp        # cap so a stuck "on" doesn't blow ears
        self.pitch = 440.0            # Hz (target; the voice glides to it)
        self.volume = 0.5             # 0..1
        self.on = False
        self.glide_ms = 40.0          # pitch easing time constant
        self.brightness = 0.5         # 0 = pure sine .. 1 = brightest
        # Audio-thread state: where the voice actually is right now.
        self._phase = 0.0
        self._log_f = math.log(self.pitch)
        self._amp = 0.0
        self._lock = threading.Lock()
        self._stream = None
        self.available = False
        # `backend` is a one-line, user-visible string. `install_hint` is
        # an actionable second line for the UI to surface when audio is
        # NOT available.
        self.backend = "silent"
        self.install_hint = ""

        try:
            import sounddevice as sd
            import numpy as np
        except ImportError as e:
            self._sd = None
            self._np = None
            self.backend = f"SILENT ({e.name} not installed)"
            self.install_hint = "pip install sounddevice numpy"
            return

        self._sd = sd
        self._np = np
        if not start_stream:          # render() only, e.g. for tests
            self.backend = "no stream (render only)"
            return
        try:
            self._stream = sd.OutputStream(
                samplerate=sample_rate, channels=1, dtype="float32",
                blocksize=512, callback=self._audio_cb,
            )
            self._stream.start()
        except Exception as e:
            self._stream = None
            self.backend = f"SILENT (audio device error: {e})"
            self.install_hint = ("Check your default audio output device, "
                                 "or run: python3 -m sounddevice")
            return

        self.available = True
        try:
            dev = sd.query_devices(kind="output")
            dev_name = dev["name"] if isinstance(dev, dict) else str(dev)
        except Exception:
            dev_name = "default"
        self.backend = f"sounddevice @ {sample_rate} Hz [{dev_name}]"

    # ---- public control API ----

    def set(self, *, pitch: float | None = None,
            volume: float | None = None,
            on: bool | None = None,
            glide_ms: float | None = None,
            brightness: float | None = None) -> None:
        with self._lock:
            if pitch is not None:
                self.pitch = max(20.0, min(20000.0, float(pitch)))
            if volume is not None:
                self.volume = max(0.0, min(1.0, float(volume)))
            if on is not None:
                self.on = bool(on)
            if glide_ms is not None:
                self.glide_ms = max(0.0, min(2000.0, float(glide_ms)))
            if brightness is not None:
                self.brightness = max(0.0, min(1.0, float(brightness)))

    def snapshot(self) -> tuple[float, float, bool]:
        with self._lock:
            return (self.pitch, self.volume, self.on)

    def close(self) -> None:
        if self._stream is not None:
            try:
                self._stream.stop()
                self._stream.close()
            except Exception:
                pass
            self._stream = None

    # ---- synthesis (runs on the audio thread) ----

    def _ease(self, start: float, target: float, frames: int, tau_ms: float):
        """One-pole smoothing from `start` toward a constant `target`, one
        value per sample: y[n] = target + (start - target) * a**(n+1)."""
        np = self._np
        if tau_ms <= 0.0:
            return np.full(frames, target)
        n = np.arange(1, frames + 1, dtype=np.float64)
        return target + (start - target) * np.exp(-n / (tau_ms * 1e-3 * self.sample_rate))

    def render(self, frames: int):
        """Return the next `frames` mono samples as float64 (needs numpy)."""
        np = self._np
        with self._lock:
            target_log_f = math.log(self.pitch)
            target_amp = (self.volume * self.max_amp) if self.on else 0.0
            glide_ms, bright = self.glide_ms, self.brightness

        log_f = self._ease(self._log_f, target_log_f, frames, glide_ms)
        amp = self._ease(self._amp, target_amp, frames, AMP_SMOOTH_MS)
        self._log_f, self._amp = float(log_f[-1]), float(amp[-1])

        # Integrate frequency into phase so pitch slides stay continuous.
        freq = np.exp(log_f)
        inc = (2.0 * math.pi / self.sample_rate) * freq
        phase = self._phase + np.cumsum(inc) - inc
        self._phase = float((phase[-1] + inc[-1]) % (2.0 * math.pi))

        if amp[0] <= 1e-6 and amp[-1] <= 1e-6:
            return np.zeros(frames)        # silent: skip the trig

        wave = np.sin(phase)
        norm = 1.0
        if bright > 0.0:
            nyquist_guard = 0.45 * self.sample_rate
            f_max = float(freq.max())
            for h, level in enumerate(HARMONICS, start=2):
                if h * f_max >= nyquist_guard:
                    break                  # would alias; drop it and the rest
                a = level * bright
                wave += a * np.sin(h * phase)
                norm += a * a
            wave /= math.sqrt(norm)        # keep loudness (RMS) about constant
        return wave * amp

    # ---- sounddevice callback (runs on the audio thread) ----

    def _audio_cb(self, outdata, frames, time_info, status) -> None:
        try:
            outdata[:, 0] = self.render(frames).astype(self._np.float32)
        except Exception:
            # Never raise out of an audio callback; sounddevice will
            # tear the stream down if we do. Just emit silence.
            outdata.fill(0.0)
