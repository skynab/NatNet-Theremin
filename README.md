# NatNet Theremin

A small example of using OptiTrack **NatNet** to play a digital theremin:
move a rigid body up and down to change pitch and side to side to change
volume. Everything is Python.

* **`natnet_server.py`** is a small NatNet 4.5 server that stands in for
  Motive. It streams one rigid body that either moves on its own or follows
  X/Y/Z sliders.
* **`theremin_client.py`** connects with the NatNet SDK's Python
  `NatNetClient`, follows one rigid body by its streaming ID, and maps its
  position onto a sine-wave synth.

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
sweeps the rigid body so you hear pitch and volume move. Switch the server
to *Manual* and drag the X / Y / Z sliders to play it by hand.

Both ends default to **multicast on 127.0.0.1**, like Motive's loopback
default. For unicast, pick *Unicast* on both, or pass `--unicast` to both.

### With Motive

In Motive's Data Streaming pane, turn on **Broadcast Frame Data**, note
the **Local Interface** IP and transmission type, and check that your
rigid body has **Streaming ID** set. Then:

```sh
python3 theremin_client.py --server <motive-ip> --client <this-pc-ip> --rigid-body-id <id>
```

(add `--unicast` if Motive is set to unicast). You can also change these in
the client UI after pressing **Disconnect**.

### Across two machines with `natnet_server.py`

The server's *Local interface* works like Motive's. Loopback (`127.0.0.1`)
keeps the stream on one machine. To reach other machines, use the server
machine's network IP:

```sh
python3 natnet_server.py --server-ip 192.168.1.10
python3 theremin_client.py --server 192.168.1.10 --client 192.168.1.20
```

## Mapping (client)

| Theremin | Default source           | Output range                      |
|----------|--------------------------|-----------------------------------|
| Pitch    | Y axis, 0 … 2 m          | 220 … 2000 Hz, musical (log) scale |
| Volume   | X axis, −1 … 1 m         | 0 … 1                             |

Axes and ranges can be changed live. Inverted ranges (e.g. `2.0` to `0.0`)
flip the direction, and values outside a range are clamped. Untick
**Follow rigid body** to stop following the stream and play with the client's
own Pitch / Volume sliders. The status line shows the stream rate and which
rigid body IDs have been seen.

## What the server streams

* Command port **1510**: answers `NAT_CONNECT`, `NAT_REQUEST_MODELDEF`,
  `NAT_REQUEST_FRAMEOFDATA`, `NAT_REQUEST` (`Bitstream`, …), `NAT_KEEPALIVE`,
  `NAT_DISCONNECT`.
* Data at 120 Hz (`--rate`):
  * **multicast** to `239.255.42.99:1511`
  * **unicast** back to each client's command socket, the same way Motive
    does it. A unicast client that goes 5 s without sending keep-alives is
    dropped.
* Each frame holds one rigid body (`Theremin`, ID 1, configurable), one marker
  set with four markers circling it, and two legacy unlabeled markers.

`python3 natnet_server.py --headless` streams the animated body with no UI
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
