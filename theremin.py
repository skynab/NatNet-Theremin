# SPDX-License-Identifier: MIT
# See License/MIT-LICENSE.txt. The NatNet SDK files this uses (natnet/) are
# under the OptiTrack Plugins EULA instead: License/License_OptiTrack_Plugin.pdf
"""
theremin.py - Tiny digital theremin synth.

Plays a continuous tone at the current pitch and volume on the default audio
output device. Every setting can be changed at any time from any thread
(lock-protected).

What makes it sound like a theremin rather than a test tone:

* Volume curve: the 0..1 volume is a loudness control, not a raw amplitude.
  Hearing is roughly logarithmic, so a straight amplitude ramp crams most of
  the audible change into the quiet end. Amplitude = volume ** 1.66 (Stevens'
  loudness exponent) makes 0.5 sound about half as loud as 1.0, so swells
  feel even across the whole hand movement.
* Glide: the synth eases toward each new pitch one sample at a time (in
  log-frequency, so every interval takes the same time) instead of jumping
  whenever a new value arrives. That turns 50 Hz control updates into a
  smooth portamento and softens tracking jitter. Volume eases the same way
  with a short fixed time so it never clicks.
* Tone: the oscillator adds a few harmonics on top of the fundamental, like
  a real theremin's slightly distorted oscillator. Brightness 0 is a pure
  sine; higher values sound more voice- or violin-like. The mix is scaled so
  loudness stays about the same at any brightness.
* Vibrato: a gentle pitch wobble (rate in Hz, depth in cents) that, like a
  player's, only fades in once a note is held and drops out while the pitch
  is sliding.
* Note lock: the target pitch snaps to the nearest note of the
  equal-tempered scale (A4 = 440 Hz), and glide slides between notes. A
  little hysteresis stops it flickering between two notes when the hand
  hovers at the boundary.
* Scale lock (experimental): the note lock can be limited to the notes of
  a chosen scale and key (major, minor, pentatonic, blues, ...), so every
  note it lands on fits.
* Reverb: the voice is convolved with a synthetic room response (decaying,
  darkening noise) and mixed back in. Partitioned FFT convolution keeps a
  multi-second tail cheap enough for real time with numpy alone.

The last few hundred ms of output are kept in a ring buffer (scope()) so a
visualizer can draw exactly what is being played.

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

# Amplitude = volume ** VOLUME_EXPONENT. Perceived loudness grows roughly as
# amplitude ** 0.6, so this exponent (1 / 0.6) makes the volume control
# perceptually linear: 0.5 -> about -10 dB, i.e. half as loud.
VOLUME_EXPONENT = 1.66

AMP_SMOOTH_MS = 10.0        # volume / on-off easing; short enough to feel instant
VIBRATO_SETTLE_MS = 350.0   # how quickly vibrato fades back in on a held note
VIBRATO_MOVING_SEMITONES = 0.5  # gliding farther than this = "moving", no vibrato
# Note lock: stay on the current note until the pitch is this many semitones
# past the halfway point to the next allowed note, so tracking jitter at a
# boundary doesn't make it flicker between two notes.
NOTE_LOCK_HYSTERESIS = 0.15
NOTE_NAMES = ("C", "C#", "D", "D#", "E", "F", "F#", "G", "G#", "A", "A#", "B")

# Scales for the note lock, as semitones above the key's root note.
SCALES = {
    "Chromatic (all notes)": (0, 1, 2, 3, 4, 5, 6, 7, 8, 9, 10, 11),
    "Major":                 (0, 2, 4, 5, 7, 9, 11),
    "Natural minor":         (0, 2, 3, 5, 7, 8, 10),
    "Harmonic minor":        (0, 2, 3, 5, 7, 8, 11),
    "Major pentatonic":      (0, 2, 4, 7, 9),
    "Minor pentatonic":      (0, 3, 5, 7, 10),
    "Blues":                 (0, 3, 5, 6, 7, 10),
    "Dorian":                (0, 2, 3, 5, 7, 9, 10),
    "Mixolydian":            (0, 2, 4, 5, 7, 9, 10),
}
CHROMATIC = "Chromatic (all notes)"

REVERB_BLOCK = 512          # partition size for the convolution reverb
# How many of the newest output samples to keep for a visualizer (~370 ms at
# 44.1 kHz): enough for a few cycles of the lowest note plus an FFT window.
SCOPE_SIZE = 16384
# Wet level relative to dry. A room boosts some pitches and cuts others, so
# at full level a steady tone through the reverb averages ~3 dB louder than
# dry; this brings the mix back to about the dry loudness with headroom.
REVERB_WET_GAIN = 0.6


class Reverb:
    """Mono convolution reverb (uniformly partitioned, overlap-save).

    The impulse response is synthetic: noise with an exponential decay that
    reaches -60 dB after `decay_s`, getting darker as it decays (like air and
    walls absorbing highs), after a short pre-delay. It is normalised to unit
    energy, so a steady tone comes out of the reverb at roughly the level it
    went in. Not thread-safe by itself; Theremin calls it from the audio
    thread and swaps impulse responses under its lock.
    """

    def __init__(self, np, sample_rate: int, decay_s: float) -> None:
        self.np = np
        self.sr = sample_rate
        self.n = REVERB_BLOCK
        self._in = np.zeros(0)          # input waiting for a full block
        self._out = np.zeros(self.n)    # wet output ready to play (1 block latency)
        self._prev = np.zeros(self.n)   # previous input block (overlap-save)
        self._fdl = None                # frequency-domain delay line
        self._quiet_blocks = 0
        self.H = self.make_partitions(decay_s)

    def make_partitions(self, decay_s: float):
        """Build the impulse response for `decay_s` and return its spectra,
        one row per REVERB_BLOCK-long partition."""
        np, sr, n = self.np, self.sr, self.n
        decay_s = max(0.1, float(decay_s))
        length = int(decay_s * sr)
        t = np.arange(length) / sr
        rng = np.random.default_rng(7)          # same room every time
        bright = rng.standard_normal(length)
        # A short moving average darkens the noise; crossfade from bright to
        # dark over the tail.
        dark = np.convolve(rng.standard_normal(length), np.ones(8) / 8.0, "same") * 2.8
        fade = np.clip(t / (0.5 * decay_s), 0.0, 1.0)
        ir = ((1.0 - fade) * bright + fade * dark) * np.exp(-6.9 * t / decay_s)
        predelay = int(0.012 * sr)
        ir = np.concatenate([np.zeros(predelay), ir])
        ir /= math.sqrt(float(np.sum(ir * ir)))  # unit energy
        parts = -(-len(ir) // n)
        ir = np.concatenate([ir, np.zeros(parts * n - len(ir))]).reshape(parts, n)
        padded = np.concatenate([ir, np.zeros((parts, n))], axis=1)
        return np.fft.rfft(padded, axis=1)       # (parts, n + 1)

    def process(self, x, H):
        """Feed `x` (any length) through the reverb; returns the same number
        of wet samples."""
        np, n = self.np, self.n
        if self._fdl is None or self._fdl.shape != H.shape:
            # New impulse response length: keep what history fits.
            fdl = np.zeros(H.shape, dtype=complex)
            if self._fdl is not None:
                k = min(len(fdl), len(self._fdl))
                fdl[:k] = self._fdl[:k]
            self._fdl = fdl
        self._in = np.concatenate([self._in, x])
        produced = [self._out]
        while len(self._in) >= n:
            block, self._in = self._in[:n], self._in[n:]
            if not block.any():
                self._quiet_blocks += 1
            else:
                self._quiet_blocks = 0
            if self._quiet_blocks > len(H) + 1:
                # The tail has fully died out; skip the FFTs. The delay line
                # would hold only silence by now, so clear it (otherwise old
                # audio would echo back when sound resumes).
                if self._quiet_blocks == len(H) + 2:
                    self._fdl[:] = 0
                self._prev = block
                produced.append(np.zeros(n))
                continue
            spec = np.fft.rfft(np.concatenate([self._prev, block]))
            self._prev = block
            self._fdl = np.roll(self._fdl, 1, axis=0)
            self._fdl[0] = spec
            y = np.fft.irfft(np.einsum("pk,pk->k", self._fdl, H), 2 * n)
            produced.append(y[n:])
        out = np.concatenate(produced)
        self._out = out[len(x):]
        return out[:len(x)]


class Theremin:
    """
    Theremin voice. Construct one, then call set(pitch=..., volume=...,
    on=..., glide_ms=..., brightness=..., vibrato_hz=..., vibrato_cents=...,
    reverb_mix=..., reverb_decay_s=...) to update it live. Always call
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
        self.vibrato_hz = 5.5         # wobble rate
        self.vibrato_cents = 15.0     # wobble depth (+/-); 0 = off
        self.reverb_mix = 0.25        # 0 = dry .. 1 = all reverb
        self.reverb_decay_s = 1.8     # time for the tail to fall by 60 dB
        self.lock_notes = False       # snap pitch to the nearest note
        self.scale = CHROMATIC        # which notes the lock may use (SCALES key)
        self.key = "C"                # root note of the scale (NOTE_NAMES)
        self._allowed = frozenset(range(12))  # allowed pitch classes (0 = C)
        self._locked_midi = None      # note currently locked to (MIDI number)
        # Audio-thread state: where the voice actually is right now.
        self._phase = 0.0
        self._log_f = math.log(self.pitch)
        self._amp = 0.0
        self._vib_phase = 0.0
        self._vib_amount = 0.0        # 0..1, how much vibrato is faded in
        self._reverb = None
        self._reverb_H = None         # impulse response in use (swapped under lock)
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
        # Ring buffer of what was last sent to the speakers, for visualizers.
        self._scope = np.zeros(SCOPE_SIZE, dtype=np.float32)
        self._scope_pos = 0
        self._scope_lock = threading.Lock()
        self._reverb = Reverb(np, sample_rate, self.reverb_decay_s)
        self._reverb_H = self._reverb.H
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
            brightness: float | None = None,
            vibrato_hz: float | None = None,
            vibrato_cents: float | None = None,
            reverb_mix: float | None = None,
            reverb_decay_s: float | None = None,
            lock_notes: bool | None = None,
            scale: str | None = None,
            key: str | None = None) -> None:
        # Building a new impulse response takes a few ms; do it outside the
        # lock so the audio thread never waits on it.
        new_H = None
        if (reverb_decay_s is not None and self._reverb is not None
                and abs(float(reverb_decay_s) - self.reverb_decay_s) > 1e-3):
            reverb_decay_s = max(0.2, min(6.0, float(reverb_decay_s)))
            new_H = self._reverb.make_partitions(reverb_decay_s)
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
            if vibrato_hz is not None:
                self.vibrato_hz = max(0.0, min(15.0, float(vibrato_hz)))
            if vibrato_cents is not None:
                self.vibrato_cents = max(0.0, min(100.0, float(vibrato_cents)))
            if reverb_mix is not None:
                self.reverb_mix = max(0.0, min(1.0, float(reverb_mix)))
            if lock_notes is not None:
                self.lock_notes = bool(lock_notes)
                self._locked_midi = None
            if scale is not None or key is not None:
                if scale is not None:
                    if scale not in SCALES:
                        raise ValueError(f"unknown scale {scale!r}")
                    self.scale = scale
                if key is not None:
                    if key not in NOTE_NAMES:
                        raise ValueError(f"unknown key {key!r}")
                    self.key = key
                root = NOTE_NAMES.index(self.key)
                self._allowed = frozenset((root + i) % 12 for i in SCALES[self.scale])
                self._locked_midi = None
            if new_H is not None:
                self.reverb_decay_s = reverb_decay_s
                self._reverb_H = new_H

    def locked_note(self) -> "str | None":
        """Name of the note the pitch is locked to, e.g. "A4", or None when
        note lock is off."""
        with self._lock:
            midi = self._locked_midi if self.lock_notes else None
        return None if midi is None else note_name(midi)

    def _target_log_f(self) -> float:
        """Target pitch (log Hz), snapped to a note if note lock is on.
        Call with self._lock held."""
        if not self.lock_notes:
            return math.log(self.pitch)
        midi = 69.0 + 12.0 * math.log2(self.pitch / 440.0)
        # Nearest note in the scale (a gap is at most 4 semitones wide).
        base = int(round(midi))
        nearest = min((n for n in range(base - 4, base + 5) if n % 12 in self._allowed),
                      key=lambda n: abs(midi - n))
        cur = self._locked_midi
        # Switch only once the pitch is clearly closer to another note: that
        # puts the switch point HYSTERESIS past the halfway mark either way.
        if (cur is None or cur % 12 not in self._allowed
                or abs(midi - cur) - abs(midi - nearest) > 2 * NOTE_LOCK_HYSTERESIS):
            cur = self._locked_midi = nearest
        return math.log(440.0) + (cur - 69) * math.log(2.0) / 12.0

    def current_pitch(self) -> float:
        """Frequency (Hz) the voice is sounding right now: the glided pitch,
        snapped if note lock is on, without vibrato."""
        return math.exp(self._log_f)

    def scope(self, n: int = SCOPE_SIZE):
        """Copy of the newest `n` output samples (oldest first), or None
        without numpy. Stays silent while no audio stream is running."""
        np = self._np
        if np is None:
            return None
        n = max(1, min(int(n), SCOPE_SIZE))
        with self._scope_lock:
            p = self._scope_pos
            buf = np.concatenate([self._scope[p:], self._scope[:p]])
        return buf[-n:]

    def _scope_write(self, out) -> None:
        n = len(out)
        with self._scope_lock:
            if n >= SCOPE_SIZE:
                self._scope[:] = out[-SCOPE_SIZE:]
                self._scope_pos = 0
                return
            p = self._scope_pos
            k = min(n, SCOPE_SIZE - p)
            self._scope[p:p + k] = out[:k]
            self._scope[:n - k] = out[k:]
            self._scope_pos = (p + n) % SCOPE_SIZE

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

    def _voice(self, frames: int, target_log_f, target_amp, glide_ms, bright,
               vib_hz, vib_cents):
        """Dry theremin voice: glide + vibrato + harmonics."""
        np, sr = self._np, self.sample_rate
        log_f = self._ease(self._log_f, target_log_f, frames, glide_ms)
        amp = self._ease(self._amp, target_amp, frames, AMP_SMOOTH_MS)
        self._log_f, self._amp = float(log_f[-1]), float(amp[-1])

        # Vibrato fades in on held notes and out while the pitch is moving.
        moving = abs(target_log_f - self._log_f) > VIBRATO_MOVING_SEMITONES * math.log(2) / 12
        vib_amt = self._ease(self._vib_amount, 0.0 if moving else 1.0,
                             frames, VIBRATO_SETTLE_MS)
        self._vib_amount = float(vib_amt[-1])
        n = np.arange(frames, dtype=np.float64)
        lfo_phase = self._vib_phase + (2.0 * math.pi * vib_hz / sr) * n
        self._vib_phase = float((lfo_phase[-1] + 2.0 * math.pi * vib_hz / sr) % (2.0 * math.pi))
        if vib_cents > 0.0:
            log_f = log_f + (vib_cents / 1200.0 * math.log(2)) * vib_amt * np.sin(lfo_phase)

        # Integrate frequency into phase so pitch slides stay continuous.
        freq = np.exp(log_f)
        inc = (2.0 * math.pi / sr) * freq
        phase = self._phase + np.cumsum(inc) - inc
        self._phase = float((phase[-1] + inc[-1]) % (2.0 * math.pi))

        if amp[0] <= 1e-6 and amp[-1] <= 1e-6:
            return np.zeros(frames)        # silent: skip the trig

        wave = np.sin(phase)
        if bright > 0.0:
            norm = 1.0
            nyquist_guard = 0.45 * sr
            f_max = float(freq.max())
            for h, level in enumerate(HARMONICS, start=2):
                if h * f_max >= nyquist_guard:
                    break                  # would alias; drop it and the rest
                a = level * bright
                wave += a * np.sin(h * phase)
                norm += a * a
            wave /= math.sqrt(norm)        # keep loudness (RMS) about constant
        return wave * amp

    def render(self, frames: int):
        """Return the next `frames` mono samples as float64 (needs numpy)."""
        np = self._np
        with self._lock:
            target_log_f = self._target_log_f()
            target_amp = ((self.volume ** VOLUME_EXPONENT) * self.max_amp
                          if self.on else 0.0)
            params = (self.glide_ms, self.brightness,
                      self.vibrato_hz, self.vibrato_cents)
            mix, H = self.reverb_mix, self._reverb_H

        dry = self._voice(frames, target_log_f, target_amp, *params)
        # Always run the reverb (even at mix 0 or when silent) so its tail
        # and history stay consistent; it skips work once fully quiet.
        wet = self._reverb.process(dry, H)
        # Equal-power crossfade keeps the overall level steady as mix moves.
        out = (math.cos(mix * math.pi / 2) * dry
               + math.sin(mix * math.pi / 2) * REVERB_WET_GAIN * wet)
        out = np.clip(out, -1.0, 1.0)
        self._scope_write(out)
        return out

    # ---- sounddevice callback (runs on the audio thread) ----

    def _audio_cb(self, outdata, frames, time_info, status) -> None:
        try:
            outdata[:, 0] = self.render(frames).astype(self._np.float32)
        except Exception:
            # Never raise out of an audio callback; sounddevice will
            # tear the stream down if we do. Just emit silence.
            outdata.fill(0.0)


def note_name(midi: int) -> str:
    """MIDI note number -> name with octave, e.g. 69 -> "A4"."""
    return f"{NOTE_NAMES[midi % 12]}{midi // 12 - 1}"
