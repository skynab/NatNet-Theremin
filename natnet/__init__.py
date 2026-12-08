"""Vendored OptiTrack NatNet SDK (Python direct depacketization client).

Re-exports the NatNetClient class so callers can write:

    from natnet import NatNetClient

NatNetClient.py, DataDescriptions.py and MoCapData.py come from the NatNet
SDK's PythonClient sample. They are (c) NaturalPoint, Inc. d/b/a OptiTrack and
are governed by the OptiTrack Plugins EULA in License/License_OptiTrack_Plugin.pdf,
NOT by the MIT license that covers the rest of this repository. They are kept
verbatim except for these patches:

  * NatNetClient.py: removed an accidental `from matplotlib.pylab import f`
    (the symbol was never used, and it dragged in matplotlib).
  * NatNetClient.py: changed the sibling imports `import DataDescriptions` /
    `import MoCapData` to the package-relative `from . import ...`.
  * NatNetClient.py: the per-frame "MoCap Frame: N" console line now only
    prints when print_level asks for it, so a GUI can call
    set_print_level(0) and stay quiet at 120 Hz.
  * NatNetClient.py: on macOS/Linux the multicast data socket binds to
    ('', data_port) instead of (local_ip, data_port). POSIX stacks don't
    deliver multicast to a socket bound to a unicast address, so the
    original only received multicast on Windows (which is unchanged).
  * MoCapData.py: removed an accidental `from re import S` (also unused).
"""

from .NatNetClient import NatNetClient

__all__ = ["NatNetClient"]
