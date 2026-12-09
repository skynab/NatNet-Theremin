# NatNet Theremin

A small example of using OptiTrack **NatNet** to play a digital theremin:
move a rigid body up and down to change pitch and side to side to change
volume. Everything is Python.

* **`natnet_server.py`** is a small NatNet 4.5 server that stands in for
  Motive. It streams two rigid bodies that either move on their own or
  follow X/Y/Z sliders.
* **`theremin_client.py`** connects with the NatNet SDK's Python
  `NatNetClient` and maps rigid body positions onto a sine-wave synth. Pitch
  and volume can each follow a different rigid body, and each has a
  settable zero point.

Point the client at a real Motive instead of `natnet_server.py` and it works
the same way.

> [!IMPORTANT]
> **This repository uses two licenses.**
>
> * **NatNet SDK code: OptiTrack Plugins EULA.** The files in `natnet/` and
>   `natnet_server.py` (which is adapted from the SDK's sample server) are
>   © NaturalPoint, Inc. d/b/a OptiTrack. They are licensed under the
>   [OptiTrack Plugins EULA](License/License_OptiTrack_Plugin.pdf), **not** the
>   MIT license, and are not open source.
> * **Everything else: MIT.** `theremin_client.py`, `theremin.py` and the rest
>   of the code that is not part of the NatNet SDK are under the
>   [MIT license](License/MIT-LICENSE.txt).
>
> Both license texts are in the [`License/`](License/) folder. Using the NatNet
> SDK files means agreeing to the EULA.

## Layout

```
.
├── natnet_server.py     # NatNet 4.5 server (Tkinter UI, or --headless) [EULA]
├── theremin_client.py   # NatNet client + theremin (Tkinter UI)
├── theremin.py          # sine-wave synth (sounddevice, silent fallback)
├── visualizer.py        # popout sound-wave window (oscilloscope + spectrum)
├── requirements.txt     # sounddevice + numpy, for audio only
├── License/
│   ├── License_OptiTrack_Plugin.pdf   # OptiTrack Plugins EULA (NatNet SDK)
│   └── MIT-LICENSE.txt                # MIT license (everything else)
└── natnet/              # vendored NatNet SDK Python client [EULA]
    ├── __init__.py
    ├── NatNetClient.py
    ├── DataDescriptions.py
    └── MoCapData.py
```

## Run it

Python 3.10+ with Tkinter.

```sh
pip install -r requirements.txt     # for sound; the UIs work without it
python3 natnet_server.py            # terminal 1: starts streaming right away
python3 theremin_client.py          # terminal 2: connects right away
```

In the client, press **Theremin: ON**. The server's default *Animate* mode
sweeps the rigid bodies so you hear pitch and volume move. Switch the server
to *Manual* and drag the X / Y / Z sliders to play it by hand.

Press **Visualizer** to pop out a window that draws the sound wave as it
plays (or start the client with `--visualizer`). See [Visualizer](#visualizer).

To play with two hands, set the client's **Volume → Rigid body** to `2`
(or start it with `--pitch-rb 1 --volume-rb 2`). Pitch then follows
RightHand (ID 1) and volume follows LeftHand (ID 2).

Both ends default to **multicast on 127.0.0.1**, like Motive's loopback
default. For unicast, pick *Unicast* on both, or pass `--unicast` to both.

### With Motive

In Motive's Data Streaming pane, turn on **Broadcast Frame Data**, note
the **Local Interface** IP and transmission type, and check that your
rigid body has **Streaming ID** set. Then:

```sh
python3 theremin_client.py --server <motive-ip> --client <this-pc-ip> --pitch-rb <id> --volume-rb <id>
```

Use the same ID for both to play with one rigid body (or pass
`--rigid-body-id <id>`), and add `--unicast` if Motive is set to unicast. You
can change the IPs in the client UI after pressing **Disconnect**, and the
rigid body IDs at any time.

### Across two machines with `natnet_server.py`

The server's *Local interface* works like Motive's. Loopback (`127.0.0.1`)
keeps the stream on one machine. To reach other machines, use the server
machine's network IP:

```sh
python3 natnet_server.py --server-ip 192.168.1.10
python3 theremin_client.py --server 192.168.1.10 --client 192.168.1.20
```

## Mapping (client)

Pitch and volume are set up separately. Each one has:

| Setting        | Meaning                                                                 |
|----------------|-------------------------------------------------------------------------|
| **Rigid body** | Streaming ID of the body that drives it. Pitch and volume can use the same body or different ones. |
| **Axis**       | Which coordinate of that body's position to use: X, Y or Z.             |
| **Zero**       | The position (m) that means *lowest pitch* or *silent*. **Set zero here** captures where the body is now. |
| **Span**       | How far (m) to move from zero to reach full scale (2000 Hz, or full volume). A negative span works in the opposite direction. |

Defaults:

| Theremin | Rigid body | Axis | Zero   | Span  | Output                              |
|----------|------------|------|--------|-------|-------------------------------------|
| Pitch    | 1          | Y    | 0.0 m  | 2.0 m | 220 … 2000 Hz, musical (log) scale  |
| Volume   | 1          | X    | −1.0 m | 2.0 m | 0 … 1                               |

To set a baseline, hold the rigid body where you want the bottom of the range
and press **Set zero here** for pitch, volume, or **Set both zeros here**.
Moving away from that point by up to the span raises the pitch or volume;
going past the zero in the other direction stays at the bottom of the range.

Positions go straight from the NatNet receive thread to the synth as each
frame arrives (120 Hz from Motive), rather than waiting for the UI, which
refreshes the sliders and readouts 50 times a second. That keeps the lag
from hand to sound low and captures fine hand movement.

Under each control, a live line shows the axis value, the distance from zero,
and the resulting output. Untick **Follow rigid bodies** to play with the
client's own Pitch / Volume sliders instead. The status line shows the frame
rate and which rigid body IDs have been seen.

## Sound

The synth in `theremin.py` aims for a theremin-like voice rather than a test
tone. The client's **Sound** panel has six controls:

| Control        | Default | What it does |
|----------------|---------|--------------|
| **Glide ms**   | 40      | The voice eases toward each new pitch one sample at a time instead of jumping, which turns the stepped control updates into a smooth portamento and softens tracking jitter. 0 is instant; 100–300 ms sounds slow and swoopy. |
| **Brightness** | 0.5     | Adds harmonics (mostly the 2nd and 3rd) on top of the fundamental, like a real theremin's oscillator. 0 is a pure sine; 1 is the most voice- or violin-like. Loudness stays about the same at any setting. |
| **Vibrato Hz** | 5.5     | Speed of the vibrato wobble. |
| **Vibrato ¢**  | 15      | Vibrato depth in cents (±; 100 cents = 1 semitone). 0 turns it off. Like a player's vibrato, it fades in over about a third of a second once a note is held, and drops out while the pitch slides. |
| **Reverb mix** | 0.25    | How much room sound to mix in. 0 is dry; 1 is reverb only. |
| **Reverb s**   | 1.8     | How long the reverb tail rings (time to fade by 60 dB), from 0.2 s (small room) to 6 s (hall). |

**Lock to nearest note** (on by default) snaps the pitch to the nearest note
of the equal-tempered scale (A4 = 440 Hz), so it plays in tune the way a
keyboard would. Glide sets how quickly it slides from one note to the next.
The note being played is shown next to the controls. To stop tracking jitter
making it flicker between two notes when your hand hovers at a boundary, it
only changes note once the pitch is clearly past the halfway point (0.15
semitone of hysteresis). Untick it, or start with `--no-lock-notes`, for the
classic continuous theremin pitch.

**Scale** (experimental) limits the lock to the notes of a scale in the chosen
**key**, so every note it lands on fits. *Chromatic (all notes)* is the default
and allows every note. The others are Major, Natural minor, Harmonic minor,
Major pentatonic, Minor pentatonic, Blues, Dorian and Mixolydian. Pentatonic
scales are the most forgiving: it's hard to play a wrong-sounding note. From
the command line: `--scale "Minor pentatonic" --key A`.

**Volume is perceptual.** The 0–1 volume controls loudness, not raw
amplitude: amplitude = volume^1.66, which follows how hearing works, so 0.5
sounds about half as loud as 1.0 (−10 dB) and swells feel even across the
whole hand movement. Volume always eases over about 10 ms, so it never clicks. Real hands already
wobble, so with live mocap you may want less vibrato than with the sample
server's smooth animation. Every control can also be set on the command line,
e.g. `--glide 120 --brightness 0.8 --vibrato-depth 25 --reverb-mix 0.4
--reverb-decay 3`.

The reverb convolves the voice with a synthetic room response (decaying,
darkening noise) using partitioned FFT convolution, so it needs only numpy.
A 6 s tail uses roughly a tenth of one CPU core's real-time budget.

## Visualizer

**Visualizer** in the client's Theremin panel opens a separate window that
shows exactly what the synth is sending to the speakers, about 60 times a
second:

* **Waveform** (oscilloscope): triggered on a rising zero crossing so a held
  note stands still, and zoomed to the current pitch so it always shows the
  same number of cycles. Its height is the real output level, so volume
  swells show, and its colour runs from blue (low notes) to red (high notes).
* **Spectrum** along the bottom, on a log frequency axis: the fundamental,
  the harmonics that **Brightness** adds, and the reverb's spread.
* The current note, frequency (with cents off the nearest note when note lock
  is off) and volume.

| Key                     | Action                       |
|-------------------------|------------------------------|
| **F11** / double-click  | Toggle full screen           |
| **Esc**                 | Leave full screen            |
| **S**                   | Show / hide the spectrum     |
| **H**                   | Show / hide the text         |
| **+** / **−**           | More / fewer cycles on screen |
| **Q**                   | Close the visualizer         |

Full screen fills the monitor the window is on, so drag it to a projector or
second display first. The visualizer needs an audio stream (sounddevice +
numpy); without one it says why instead of drawing.

## What the server streams

* Command port **1510**: answers `NAT_CONNECT`, `NAT_REQUEST_MODELDEF`,
  `NAT_REQUEST_FRAMEOFDATA`, `NAT_REQUEST` (`Bitstream`, …), `NAT_KEEPALIVE`,
  `NAT_DISCONNECT`.
* Data at 120 Hz (`--rate`):
  * **multicast** to `239.255.42.99:1511`
  * **unicast** back to each client's command socket, the same way Motive
    does it. A unicast client that goes 5 s without sending keep-alives is
    dropped.
* Each frame holds two rigid bodies, `RightHand` (ID 1) and `LeftHand`
  (ID 2), with names and IDs configurable. Each has a marker set with four
  markers circling it, and there are two legacy unlabeled markers.

`python3 natnet_server.py --headless` streams the animated bodies with no UI
(stop it with Ctrl-C). Run `--help` on either script to see every option.

## Vendored NatNet SDK

`natnet/` holds `NatNetClient.py`, `DataDescriptions.py` and `MoCapData.py`
from the NatNet SDK PythonClient sample, and `natnet_server.py` is adapted
from that sample's `NatNetServer.py`. **These are © NaturalPoint and covered by
the [OptiTrack Plugins EULA](License/License_OptiTrack_Plugin.pdf), not this
repo's MIT license.** The vendored files are unchanged except for a few small
patches, listed in `natnet/__init__.py`:

* removed the unused `matplotlib` and `re` imports
* changed the sibling imports to package-relative imports
* the per-frame console print now follows `set_print_level()`
* on macOS/Linux, the multicast data socket binds to the wildcard address.
  Without this, those systems never receive multicast frames. Windows
  behaviour is unchanged.
