# =============================================================================
# Adapted from NatNetServer.py in the OptiTrack NatNet SDK PythonClient sample.
# Part of the NatNet SDK: (c) NaturalPoint, Inc. d/b/a OptiTrack, governed by
# the OptiTrack Plugins EULA (License/License_OptiTrack_Plugin.pdf), NOT by the
# MIT license that covers the rest of this repository.
# =============================================================================
"""
natnet_server.py - A small NatNet 4.5 streaming server with a Tkinter UI.

Stands in for OptiTrack Motive so you can drive the theremin client without
any cameras. It speaks just enough of NatNet for the vendored Python
NatNetClient (natnet/NatNetClient.py) to connect and decode frames:

* Command port (default 1510): answers NAT_CONNECT, NAT_REQUEST_MODELDEF,
  NAT_REQUEST_FRAMEOFDATA, NAT_REQUEST ("Bitstream", ...), NAT_KEEPALIVE
  and NAT_DISCONNECT.
* Data stream: NAT_FRAMEOFDATA at a fixed rate, either multicast to
  239.255.42.99:1511 or unicast to each connected client's command socket
  (the same way Motive does it).

What it streams:

* 2 rigid bodies, "RightHand" (ID 1) and "LeftHand" (ID 2), so the client can
  drive pitch and volume from one body or from two. Their positions are
  either animated (slow Lissajous sweeps) or set by hand with each body's
  X / Y / Z sliders.
* 1 marker set per rigid body, with 4 markers circling it.
* 2 legacy unlabeled markers.

Run it:

    python3 natnet_server.py                    # Tkinter UI
    python3 natnet_server.py --unicast          # stream unicast instead
    python3 natnet_server.py --headless         # console only, Ctrl-C to stop
"""

import argparse
import math
import queue
import socket
import struct
import sys
import threading
import time

# ----- NatNet message IDs (must match natnet/NatNetClient.py) ---------------
NAT_CONNECT             = 0
NAT_SERVERINFO          = 1
NAT_REQUEST             = 2
NAT_RESPONSE            = 3
NAT_REQUEST_MODELDEF    = 4
NAT_MODELDEF            = 5
NAT_REQUEST_FRAMEOFDATA = 6
NAT_FRAMEOFDATA         = 7
NAT_MESSAGESTRING       = 8
NAT_DISCONNECT          = 9
NAT_KEEPALIVE           = 10

# We advertise NatNet 4.5 so the client uses the modern bitstream paths.
NAT_NET_VERSION = (4, 5, 0, 0)
SERVER_VERSION  = (3, 1, 0, 0)          # pretend to be Motive 3.1
SERVER_NAME     = b"NatNetThereminServer"

DEFAULT_MULTICAST    = "239.255.42.99"
DEFAULT_COMMAND_PORT = 1510
DEFAULT_DATA_PORT    = 1511

# Unicast clients that haven't sent anything (keep-alive, request, ...) for
# this long are dropped so we stop streaming at a closed port.
UNICAST_CLIENT_TIMEOUT_S = 5.0

# Slider ranges for manual mode, in meters (Motive is Y-up).
AXIS_RANGES = {"X": (-1.0, 1.0), "Y": (0.0, 2.0), "Z": (-1.0, 1.0)}


# ----- Tiny binary helpers ---------------------------------------------------
def i32(v):  return struct.pack("<i", v)
def u32(v):  return struct.pack("<I", v)
def i16(v):  return struct.pack("<h", v)
def f32(v):  return struct.pack("<f", v)
def f64(v):  return struct.pack("<d", v)
def vec3(x, y, z):      return struct.pack("<fff", x, y, z)
def quat(x, y, z, w):   return struct.pack("<ffff", x, y, z, w)


def cstr(s) -> bytes:
    """Encode a null-terminated string."""
    if isinstance(s, str):
        s = s.encode("utf-8")
    return s + b"\0"


def pack_message(msg_id: int, payload: bytes) -> bytes:
    """Wrap a payload in the NatNet 4-byte header (id + size)."""
    return i16(msg_id) + i16(len(payload)) + payload


def section(payload: bytes) -> bytes:
    """Prepend a 4-byte size field to a section's body (NatNet 4.1+)."""
    return u32(len(payload)) + payload


# ----- Packet builders -------------------------------------------------------
def build_server_info() -> bytes:
    """NAT_SERVERINFO payload: 256-byte name + server version + NatNet version."""
    payload  = SERVER_NAME[:255].ljust(256, b"\0")
    payload += struct.pack("BBBB", *SERVER_VERSION)
    payload += struct.pack("BBBB", *NAT_NET_VERSION)
    return pack_message(NAT_SERVERINFO, payload)


def build_response_int(value: int) -> bytes:
    """4-byte int response (used for generic NAT_REQUEST acks)."""
    return pack_message(NAT_RESPONSE, i32(value))


def build_response_string(text: str) -> bytes:
    """Null-terminated string response (used for the "Bitstream" query etc)."""
    return pack_message(NAT_RESPONSE, cstr(text))


def build_marker_set_description(name: str, marker_names) -> bytes:
    body  = cstr(name)
    body += i32(len(marker_names))
    for m in marker_names:
        body += cstr(m)
    return body


def build_rigid_body_description_4_2(name: str, rb_id: int, parent_id: int,
                                     pos, marker_offsets, marker_names) -> bytes:
    """Layout matches NatNetClient.__unpack_rigid_body_descript_4_2_to_current."""
    body  = cstr(name)
    body += i32(rb_id)
    body += i32(parent_id)
    body += vec3(*pos)
    body += quat(0.0, 0.0, 0.0, 1.0)            # identity orientation offset
    body += i32(len(marker_offsets))
    # Marker offsets (vec3 each), then active labels (int32 each), then names.
    for off in marker_offsets:
        body += vec3(*off)
    for i in range(len(marker_offsets)):
        body += i32(i + 1)                       # active label
    for n in marker_names:
        body += cstr(n)
    return body


MARKER_OFFSETS = [(-0.05, 0.0, 0.0), (0.05, 0.0, 0.0),
                  (0.0, 0.05, 0.0), (0.0, 0.0, 0.05)]


def build_model_def(bodies, marker_names) -> bytes:
    """One markerset + one rigid body per (name, id) in `bodies`."""
    datasets = []
    for name, rb_id in bodies:
        datasets.append((0, build_marker_set_description(name, marker_names)))  # Markerset
        datasets.append((1, build_rigid_body_description_4_2(                  # Rigid Body
            name=name, rb_id=rb_id, parent_id=-1, pos=(0.0, 0.0, 0.0),
            marker_offsets=MARKER_OFFSETS, marker_names=marker_names)))
    payload = i32(len(datasets))
    for type_id, body in datasets:
        payload += i32(type_id)
        payload += i32(len(body))                # NatNet 4.1+ per-dataset size
        payload += body
    return pack_message(NAT_MODELDEF, payload)


def build_frame_of_data(frame_number: int, t: float, bodies, marker_names,
                        poses) -> bytes:
    """NAT_FRAMEOFDATA for NatNet 4.5. Mirrors NatNetClient.__unpack_mocap_data.

    `bodies` is a list of (name, id); `poses` the matching list of
    ((x, y, z), (qx, qy, qz, qw)).
    """
    # --- Frame Prefix --------------------------------------------------------
    body = i32(frame_number)

    # --- Marker Set Data: markers circling each rigid body -------------------
    ms_inner = b""
    radius = 0.10
    for (name, _rb_id), ((px, py, pz), _rot) in zip(bodies, poses):
        ms_inner += cstr(name)
        ms_inner += i32(len(marker_names))
        for i in range(len(marker_names)):
            angle = t + (i * 2.0 * math.pi / len(marker_names))
            ms_inner += vec3(px + radius * math.cos(angle), py,
                             pz + radius * math.sin(angle))
    body += i32(len(bodies)) + section(ms_inner)

    # --- Legacy Other Markers ------------------------------------------------
    legacy_inner = vec3(1.0, 1.0, 0.0) + vec3(-1.0, 1.0, 0.0)
    body += i32(2) + section(legacy_inner)

    # --- Rigid Body Data -----------------------------------------------------
    rb_inner = b""
    for (_name, rb_id), (pos, rot) in zip(bodies, poses):
        rb_inner += i32(rb_id)
        rb_inner += vec3(*pos)
        rb_inner += quat(*rot)
        rb_inner += f32(0.0005)                  # mean marker error (m)
        rb_inner += i16(0x01)                    # param: tracking_valid
    body += i32(len(bodies)) + section(rb_inner)

    # --- Skeleton / Asset / Labeled / Force Plate / Device / IMU / GPIO ------
    # All empty, but each section still needs (count, size) headers.
    empty = section(b"")
    body += i32(0) + empty                       # skeletons
    body += i32(0) + empty                       # assets   (NatNet 4.1+)
    body += i32(0) + empty                       # labeled markers
    body += i32(0) + empty                       # force plates
    body += i32(0) + empty                       # devices
    body += i32(0) + empty                       # IMUs     (NatNet 4.5+)
    # GPIO uses a slightly different layout: count + 4 padding bytes (no size)
    body += i32(0) + b"\0\0\0\0"

    # --- Frame Suffix (NatNet 4.5+) ------------------------------------------
    body += i32(0)                               # timecode
    body += i32(0)                               # timecode_sub
    body += f64(t)                               # timestamp (seconds)
    body += struct.pack("<q", 0)                 # mid-exposure stamp
    body += struct.pack("<q", 0)                 # data-received stamp
    body += struct.pack("<q", 0)                 # transmit stamp
    body += i32(int(t))                          # precision timestamp seconds
    body += i32(int((t % 1.0) * 1e9))            # precision timestamp frac (ns)
    body += i16(0)                               # param flags (recording etc)

    return pack_message(NAT_FRAMEOFDATA, body)


DEFAULT_BODIES = [("RightHand", 1), ("LeftHand", 2)]


def animated_poses(t: float):
    """Default motion: slow Lissajous sweeps, one per rigid body. Each body's
    X (volume by default on the client) and Y (pitch) run at different rates
    so you hear every combination; the bodies also spin about Y."""
    right = ((0.8 * math.sin(0.50 * t),
              1.0 + 0.8 * math.sin(0.31 * t),
              0.3 * math.cos(0.50 * t)),
             (0.0, math.sin(t * 0.5), 0.0, math.cos(t * 0.5)))
    left = ((0.8 * math.sin(0.23 * t + 1.0),
             1.0 + 0.5 * math.sin(0.43 * t),
             -0.3),
            (0.0, -math.sin(t * 0.3), 0.0, math.cos(t * 0.3)))
    return [right, left]


# ----- Server ---------------------------------------------------------------
class NatNetServer:
    """A toy NatNet 4.5 server: one command-port responder + one streamer.

    `bodies` is a list of (name, streaming id). `pose_provider(t)` returns
    a matching list of ((x, y, z), (qx, qy, qz, qw)); it is called once per
    frame from the stream thread and must be thread-safe. `log(msg)` is
    called from background threads too.
    """

    def __init__(self, server_ip="127.0.0.1", multicast_ip=DEFAULT_MULTICAST,
                 command_port=DEFAULT_COMMAND_PORT, data_port=DEFAULT_DATA_PORT,
                 frame_rate=120.0, use_multicast=True,
                 bodies=DEFAULT_BODIES,
                 marker_names=("M1", "M2", "M3", "M4"),
                 pose_provider=animated_poses, log=print):
        self.server_ip     = server_ip
        self.multicast     = multicast_ip
        self.cmd_port      = command_port
        self.data_port     = data_port
        self.frame_rate    = frame_rate
        self.use_multicast = use_multicast
        self.bodies        = [(str(n), int(i)) for n, i in bodies]
        self.markers       = list(marker_names)
        self.pose_provider = pose_provider
        self.log           = log

        self.frames_sent = 0
        self._stop       = threading.Event()
        self._threads: list[threading.Thread] = []
        self._cmd_sock   = None
        self._data_sock  = None
        # Unicast destinations: command-socket address -> last time we heard
        # from it. Motive streams unicast frames back to the address the
        # client's NAT_CONNECT came from, so that's what we do too.
        self._unicast_clients: dict[tuple, float] = {}
        self._lock = threading.Lock()

    # ---------- public -------------------------------------------------------
    @property
    def running(self) -> bool:
        return bool(self._threads) and not self._stop.is_set()

    def client_count(self) -> int:
        with self._lock:
            return len(self._unicast_clients)

    def start(self) -> None:
        """Open sockets and start the command + stream threads. Raises
        OSError if the command port can't be bound."""
        self._stop.clear()
        self.frames_sent = 0
        self._cmd_sock  = self._open_command_socket()
        self._data_sock = self._open_data_socket()
        mode = (f"multicast {self.multicast}:{self.data_port}"
                if self.use_multicast else "unicast to each client")
        self.log(f"[server] command port udp://{self.server_ip}:{self.cmd_port}")
        self.log(f"[server] streaming {mode} @ {self.frame_rate:g} Hz "
                 f"(NatNet {NAT_NET_VERSION[0]}.{NAT_NET_VERSION[1]})")
        for name, rb_id in self.bodies:
            self.log(f"[server] rigid body '{name}' id={rb_id}")
        self._threads = [
            threading.Thread(target=self._command_loop, name="cmd", daemon=True),
            threading.Thread(target=self._stream_loop, name="stream", daemon=True),
        ]
        for th in self._threads:
            th.start()

    def stop(self) -> None:
        self._stop.set()
        for s in (self._cmd_sock, self._data_sock):
            try:
                if s is not None:
                    s.close()
            except Exception:
                pass
        for th in self._threads:
            th.join(timeout=1.0)
        self._threads = []
        self._cmd_sock = self._data_sock = None
        with self._lock:
            self._unicast_clients.clear()
        self.log("[server] stopped")

    def run_forever(self) -> None:
        """Blocking helper for headless use: start, wait for Ctrl-C, stop."""
        self.start()
        self.log("[server] Ctrl-C to stop.")
        try:
            while all(th.is_alive() for th in self._threads):
                time.sleep(0.5)
        except KeyboardInterrupt:
            self.log("\n[server] shutting down...")
        finally:
            self.stop()

    # ---------- socket setup -------------------------------------------------
    def _open_command_socket(self):
        s = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        s.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
        s.bind((self.server_ip, self.cmd_port))
        s.settimeout(0.5)
        return s

    def _open_data_socket(self):
        s = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        s.setsockopt(socket.IPPROTO_IP, socket.IP_MULTICAST_TTL, 2)
        # Loop multicast back to this host so a client on the same machine
        # sees the stream.
        s.setsockopt(socket.IPPROTO_IP, socket.IP_MULTICAST_LOOP, 1)
        # Send multicast out of the local interface, like Motive's "Local
        # Interface" setting: 127.0.0.1 keeps it on this machine, a NIC's IP
        # puts it on that network. 0.0.0.0 lets the OS pick.
        if self.server_ip not in ("0.0.0.0", ""):
            try:
                s.setsockopt(socket.IPPROTO_IP, socket.IP_MULTICAST_IF,
                             socket.inet_aton(self.server_ip))
            except OSError as e:
                self.log(f"[server] IP_MULTICAST_IF {self.server_ip} failed: {e}")
        return s

    # ---------- streaming ---------------------------------------------------
    def _stream_loop(self):
        period = 1.0 / self.frame_rate
        t0     = time.monotonic()
        next_t = t0
        while not self._stop.is_set():
            now = time.monotonic()
            if now < next_t:
                time.sleep(min(period, next_t - now))
                continue
            t = now - t0
            pkt = build_frame_of_data(self.frames_sent, t, self.bodies,
                                      self.markers, self._poses(t))

            if self.use_multicast:
                try:
                    self._data_sock.sendto(pkt, (self.multicast, self.data_port))
                except OSError as e:
                    if self._stop.is_set():
                        return
                    self.log(f"[stream] multicast send failed: {e}")
            else:
                for addr in self._live_unicast_clients(now):
                    try:
                        self._cmd_sock.sendto(pkt, addr)
                    except OSError:
                        if self._stop.is_set():
                            return

            self.frames_sent += 1
            next_t += period
            if next_t < now - 1.0:   # fell way behind (e.g. laptop slept)
                next_t = now

    def _poses(self, t):
        try:
            poses = list(self.pose_provider(t))
            if len(poses) == len(self.bodies):
                return poses
            self.log(f"[stream] pose provider gave {len(poses)} poses "
                     f"for {len(self.bodies)} bodies")
        except Exception as e:
            self.log(f"[stream] pose provider error: {e}")
        return [((0.0, 0.0, 0.0), (0.0, 0.0, 0.0, 1.0))] * len(self.bodies)

    def _live_unicast_clients(self, now):
        with self._lock:
            for addr, seen in list(self._unicast_clients.items()):
                if now - seen > UNICAST_CLIENT_TIMEOUT_S:
                    del self._unicast_clients[addr]
                    self.log(f"[cmd] client {addr[0]}:{addr[1]} timed out")
            return list(self._unicast_clients)

    # ---------- command port -------------------------------------------------
    def _touch_client(self, addr):
        with self._lock:
            self._unicast_clients[addr] = time.monotonic()

    def _handle_command(self, data: bytes, addr):
        if len(data) < 2:
            return
        msg_id = struct.unpack("<h", data[:2])[0]
        who = f"{addr[0]}:{addr[1]}"

        if msg_id == NAT_CONNECT:
            self.log(f"[cmd] NAT_CONNECT from {who} -> ServerInfo")
            self._cmd_sock.sendto(build_server_info(), addr)
            self._touch_client(addr)

        elif msg_id == NAT_REQUEST_MODELDEF:
            self.log(f"[cmd] NAT_REQUEST_MODELDEF from {who} -> ModelDef")
            self._cmd_sock.sendto(
                build_model_def(self.bodies, self.markers), addr)
            self._touch_client(addr)

        elif msg_id == NAT_REQUEST_FRAMEOFDATA:
            self._cmd_sock.sendto(
                build_frame_of_data(self.frames_sent, 0.0, self.bodies,
                                    self.markers, self._poses(0.0)), addr)

        elif msg_id == NAT_REQUEST:
            cmd_str = data[4:].split(b"\0", 1)[0].decode("utf-8", errors="replace")
            self.log(f"[cmd] NAT_REQUEST '{cmd_str}' from {who}")
            if cmd_str.startswith("Bitstream"):
                reply = "Bitstream,{}.{}".format(*NAT_NET_VERSION[:2])
                self._cmd_sock.sendto(build_response_string(reply), addr)
            else:
                self._cmd_sock.sendto(build_response_int(0), addr)  # 0 == ok
            self._touch_client(addr)

        elif msg_id == NAT_KEEPALIVE:
            # No response expected; just keeps a unicast client alive.
            self._touch_client(addr)

        elif msg_id == NAT_DISCONNECT:
            self.log(f"[cmd] NAT_DISCONNECT from {who}")
            with self._lock:
                self._unicast_clients.pop(addr, None)

        else:
            self.log(f"[cmd] unknown msg_id={msg_id} from {who}; ignoring")

    def _command_loop(self):
        while not self._stop.is_set():
            try:
                data, addr = self._cmd_sock.recvfrom(64 * 1024)
            except socket.timeout:
                continue
            except ConnectionResetError:
                # Windows reports ICMP "port unreachable" from an earlier
                # unicast send as an error on the next recvfrom; ignore it.
                continue
            except OSError:
                return  # socket closed by stop()
            try:
                self._handle_command(data, addr)
            except Exception as e:
                self.log(f"[cmd] handler error: {e}")


# ----- Tkinter UI ------------------------------------------------------------
class ServerApp:
    def __init__(self, root, args) -> None:
        import tkinter as tk
        self.tk = tk
        self.root = root
        self.server: "NatNetServer | None" = None

        # Log lines come from background threads; Tk is single-threaded, so
        # they go through a queue that _tick() drains.
        self.log_q: "queue.Queue[str]" = queue.Queue()

        self.server_ip_v  = tk.StringVar(value=args.server_ip)
        self.multicast_v  = tk.StringVar(value=args.multicast)
        self.cmd_port_v   = tk.StringVar(value=str(args.command_port))
        self.data_port_v  = tk.StringVar(value=str(args.data_port))
        self.rate_v       = tk.StringVar(value=f"{args.rate:g}")
        self.use_mc_v     = tk.BooleanVar(value=not args.unicast)
        defaults = [(args.rigid_body, args.rigid_body_id),
                    (args.rigid_body_2, args.rigid_body_2_id)]
        self.rb_name_v = [tk.StringVar(value=n) for n, _ in defaults]
        self.rb_id_v   = [tk.IntVar(value=i) for _, i in defaults]
        self.status_v     = tk.StringVar(value="stopped")
        self.stats_v      = tk.StringVar(value="")
        self.mode_v       = tk.StringVar(value="animate")
        # One {axis: DoubleVar} per rigid body.
        self.axis_v = [{a: tk.DoubleVar(value=(lo + hi) / 2.0)
                        for a, (lo, hi) in AXIS_RANGES.items()}
                       for _ in defaults]

        # Poses shared with the stream thread. Written on the Tk thread from
        # the sliders (manual) and read by _poses() on the stream thread.
        self._pose_lock = threading.Lock()
        self._manual = False
        self._manual_pos = [tuple(v[a].get() for a in "XYZ") for v in self.axis_v]
        self._last_pos = list(self._manual_pos)

        root.title("NatNet server")
        root.geometry("660x860")
        root.protocol("WM_DELETE_WINDOW", self._close)
        self._build_ui()
        self._on_mode()
        self._toggle()          # start streaming right away
        self._tick()

    # ---- UI ---------------------------------------------------------------
    def _build_ui(self) -> None:
        tk = self.tk
        from tkinter import scrolledtext

        tk.Label(self.root, text="NATNET  SERVER",
                 font=("TkDefaultFont", 16, "bold"),
                 bg="#2E7D32", fg="white", pady=10).pack(fill="x")

        # --- Streaming settings -----------------------------------------
        st = tk.LabelFrame(self.root, text="Streaming (like Motive's Data Streaming pane)",
                           padx=8, pady=6)
        st.pack(fill="x", padx=10, pady=(8, 4))
        self._settings = []

        def entry(parent, label, var, width):
            tk.Label(parent, text=label).pack(side="left", padx=(6, 2))
            e = tk.Entry(parent, textvariable=var, width=width, font=("Courier", 10))
            e.pack(side="left")
            self._settings.append(e)

        r1 = tk.Frame(st); r1.pack(fill="x", pady=2)
        entry(r1, "Local interface:", self.server_ip_v, 14)
        entry(r1, "Cmd port:", self.cmd_port_v, 6)
        entry(r1, "Data port:", self.data_port_v, 6)
        r2 = tk.Frame(st); r2.pack(fill="x", pady=2)
        for text, val in (("Multicast", True), ("Unicast", False)):
            rb = tk.Radiobutton(r2, text=text, value=val, variable=self.use_mc_v)
            rb.pack(side="left")
            self._settings.append(rb)
        entry(r2, "group:", self.multicast_v, 14)
        entry(r2, "Rate (Hz):", self.rate_v, 6)
        r4 = tk.Frame(st); r4.pack(fill="x", pady=(6, 2))
        self.start_btn = tk.Button(r4, text="Start", width=10, command=self._toggle)
        self.start_btn.pack(side="left")
        tk.Label(r4, textvariable=self.status_v, font=("Courier", 10),
                 fg="#444").pack(side="left", padx=8)
        tk.Label(st, textvariable=self.stats_v, font=("Courier", 10),
                 fg="#444", anchor="w").pack(fill="x")

        # --- Rigid body poses -------------------------------------------
        pose = tk.LabelFrame(self.root, text="Rigid body positions (meters, Y-up)",
                             padx=8, pady=6)
        pose.pack(fill="x", padx=10, pady=4)
        mr = tk.Frame(pose); mr.pack(fill="x", pady=(0, 4))
        tk.Radiobutton(mr, text="Animate (Lissajous sweeps)", value="animate",
                       variable=self.mode_v, command=self._on_mode).pack(side="left")
        tk.Radiobutton(mr, text="Manual (drag the sliders)", value="manual",
                       variable=self.mode_v, command=self._on_mode
                       ).pack(side="left", padx=12)

        self._scales = []
        for b, axes in enumerate(self.axis_v):
            box = tk.LabelFrame(pose, text=f"Rigid body {b + 1}", padx=6, pady=2)
            box.pack(fill="x", pady=2)
            hdr = tk.Frame(box); hdr.pack(fill="x")
            entry(hdr, "Name:", self.rb_name_v[b], 14)
            tk.Label(hdr, text="Streaming ID:").pack(side="left", padx=(10, 2))
            sp = tk.Spinbox(hdr, from_=1, to=999, width=5,
                            textvariable=self.rb_id_v[b])
            sp.pack(side="left")
            self._settings.append(sp)
            for axis in "XYZ":
                lo, hi = AXIS_RANGES[axis]
                row = tk.Frame(box); row.pack(fill="x")
                tk.Label(row, text=axis, width=3, anchor="w").pack(side="left")
                val = tk.Label(row, width=8, anchor="e", font=("Courier", 10))
                val.pack(side="right")
                sc = tk.Scale(row, variable=axes[axis], from_=lo, to=hi,
                              resolution=(hi - lo) / 400.0, orient="horizontal",
                              showvalue=False)
                sc.pack(fill="x", expand=True, side="left", padx=6)
                self._scales.append(sc)

                def on_change(*_a, _v=axes[axis], _l=val):
                    _l.config(text=f"{_v.get():+.3f}")
                    self._store_manual()
                axes[axis].trace_add("write", on_change)
                on_change()

        # --- Log --------------------------------------------------------
        lf = tk.LabelFrame(self.root, text="Log", padx=8, pady=6)
        lf.pack(fill="both", expand=True, padx=10, pady=(4, 10))
        tk.Button(lf, text="Clear log", command=self._clear_log).pack(anchor="e")
        self.log = scrolledtext.ScrolledText(lf, height=8, font=("Courier", 10),
                                             state="disabled")
        self.log.pack(fill="both", expand=True)

    # ---- Pose plumbing ----------------------------------------------------
    def _store_manual(self) -> None:
        try:
            pos = [tuple(float(v[a].get()) for a in "XYZ") for v in self.axis_v]
        except (ValueError, self.tk.TclError):
            return
        with self._pose_lock:
            self._manual_pos = pos

    def _on_mode(self) -> None:
        manual = self.mode_v.get() == "manual"
        with self._pose_lock:
            self._manual = manual
        for sc in self._scales:
            sc.config(state=("normal" if manual else "disabled"))
        if manual:
            self._store_manual()

    def _poses(self, t: float):
        """Called on the stream thread once per frame."""
        with self._pose_lock:
            if self._manual:
                poses = [(p, (0.0, 0.0, 0.0, 1.0)) for p in self._manual_pos]
            else:
                poses = animated_poses(t)
            self._last_pos = [p for p, _ in poses]
        return poses

    # ---- Start / stop -----------------------------------------------------
    def _toggle(self) -> None:
        if self.server is not None:
            self.server.stop()
            self.server = None
            self.start_btn.config(text="Start")
            self.status_v.set("stopped")
            for w in self._settings:
                w.config(state="normal")
            return
        try:
            srv = NatNetServer(
                server_ip=self.server_ip_v.get().strip() or "127.0.0.1",
                multicast_ip=self.multicast_v.get().strip() or DEFAULT_MULTICAST,
                command_port=int(self.cmd_port_v.get()),
                data_port=int(self.data_port_v.get()),
                frame_rate=max(1.0, float(self.rate_v.get())),
                use_multicast=bool(self.use_mc_v.get()),
                bodies=[(n.get().strip() or f"Body{i + 1}", int(rid.get()))
                        for i, (n, rid) in enumerate(zip(self.rb_name_v, self.rb_id_v))],
                pose_provider=self._poses,
                log=self.log_q.put,
            )
            srv.start()
        except (ValueError, OSError, self.tk.TclError) as e:
            self.log_q.put(f"!  start failed: {e}")
            self.status_v.set("start failed (see log)")
            return
        self.server = srv
        self.start_btn.config(text="Stop")
        mode = "multicast" if srv.use_multicast else "unicast"
        self.status_v.set(f"streaming ({mode})")
        for w in self._settings:
            w.config(state="disabled")

    # ---- Main-thread polling ----------------------------------------------
    def _tick(self) -> None:
        try:
            while True:
                self._add_log(self.log_q.get_nowait())
        except queue.Empty:
            pass
        srv = self.server
        if srv is not None:
            with self._pose_lock:
                manual, positions = self._manual, list(self._last_pos)
            if not manual:
                # Mirror the animated positions onto the (disabled) sliders.
                for axes, pos in zip(self.axis_v, positions):
                    for a, v in zip("XYZ", pos):
                        axes[a].set(round(v, 4))
            clients = (f"unicast clients={srv.client_count()}"
                       if not srv.use_multicast else "multicast")
            self.stats_v.set(f"frames sent={srv.frames_sent}   {clients}")
        self._after_id = self.root.after(50, self._tick)

    def _add_log(self, msg: str) -> None:
        self.log.configure(state="normal")
        self.log.insert("end", msg + "\n")
        n = int(self.log.index("end-1c").split(".")[0])
        if n > 500:
            self.log.delete("1.0", f"{n - 500}.0")
        self.log.see("end")
        self.log.configure(state="disabled")

    def _clear_log(self) -> None:
        self.log.configure(state="normal")
        self.log.delete("1.0", "end")
        self.log.configure(state="disabled")

    def _close(self) -> None:
        if getattr(self, "_after_id", None):
            self.root.after_cancel(self._after_id)
        if self.server is not None:
            self.server.stop()
            self.server = None
        self.root.destroy()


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


def main():
    p = argparse.ArgumentParser(description="Minimal NatNet 4.5 server (Motive stand-in).")
    p.add_argument("--server-ip", default="127.0.0.1",
                   help="Local interface to serve on, like Motive's 'Local Interface' "
                        "(default: 127.0.0.1, this machine only; use your NIC's IP "
                        "for clients on the network).")
    p.add_argument("--multicast", default=DEFAULT_MULTICAST,
                   help=f"Multicast group for the data stream (default: {DEFAULT_MULTICAST}).")
    p.add_argument("--unicast", action="store_true",
                   help="Stream unicast to each connected client instead of multicast.")
    p.add_argument("--command-port", type=int, default=DEFAULT_COMMAND_PORT)
    p.add_argument("--data-port", type=int, default=DEFAULT_DATA_PORT)
    p.add_argument("--rate", type=float, default=120.0,
                   help="Frames per second (default: 120).")
    p.add_argument("--rigid-body", default=DEFAULT_BODIES[0][0],
                   help=f"Name of rigid body 1 (default: {DEFAULT_BODIES[0][0]}).")
    p.add_argument("--rigid-body-id", type=int, default=DEFAULT_BODIES[0][1],
                   help=f"Streaming ID of rigid body 1 (default: {DEFAULT_BODIES[0][1]}).")
    p.add_argument("--rigid-body-2", default=DEFAULT_BODIES[1][0],
                   help=f"Name of rigid body 2 (default: {DEFAULT_BODIES[1][0]}).")
    p.add_argument("--rigid-body-2-id", type=int, default=DEFAULT_BODIES[1][1],
                   help=f"Streaming ID of rigid body 2 (default: {DEFAULT_BODIES[1][1]}).")
    p.add_argument("--headless", action="store_true",
                   help="No UI: stream the animated rigid bodies until Ctrl-C.")
    args = p.parse_args()

    if args.headless:
        NatNetServer(
            server_ip=args.server_ip, multicast_ip=args.multicast,
            command_port=args.command_port, data_port=args.data_port,
            frame_rate=args.rate, use_multicast=not args.unicast,
            bodies=[(args.rigid_body, args.rigid_body_id),
                    (args.rigid_body_2, args.rigid_body_2_id)],
        ).run_forever()
        return

    import tkinter as tk
    root = tk.Tk()
    ServerApp(root, args)
    bring_to_front(root)
    root.mainloop()


if __name__ == "__main__":
    sys.exit(main())
