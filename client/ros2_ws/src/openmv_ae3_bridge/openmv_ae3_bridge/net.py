"""Discovery and a blocking message stream for the OpenMV AE3 camera.

Deliberately blocking and thread-friendly rather than asyncio: the ROS 2 node
runs it on a background thread while rclpy owns the main loop, and the browser
viewer does the same and marshals into its event loop. One implementation
serves both.
"""

from __future__ import annotations

import json
import logging
import socket
import struct
import threading
import time
from typing import Callable, Iterator, NamedTuple

from . import protocol as P

LOG = logging.getLogger(__name__)

DEFAULT_TCP_PORT = 8081
DEFAULT_DISCOVERY_PORT = 8079


# ---------------------------------------------------------------------------
# Discovery
# ---------------------------------------------------------------------------
class Beacon(NamedTuple):
    camera_id: str
    robot_id: str
    ip: str
    port: int
    version: int


def discover(timeout: float = 5.0,
             camera_id: str | None = None,
             discovery_port: int = DEFAULT_DISCOVERY_PORT) -> list[Beacon]:
    """Listen for UDP discovery beacons and return what answered.

    If ``camera_id`` is given, returns as soon as that camera is seen.
    """
    sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    sock.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
    # SO_REUSEPORT so the left and right bridge nodes (and the viewer) can all
    # listen for beacons at once; with SO_REUSEADDR alone only one would get
    # each datagram.
    for name in ("SO_REUSEPORT", "SO_BROADCAST"):
        opt = getattr(socket, name, None)
        if opt is None:
            continue
        try:
            sock.setsockopt(socket.SOL_SOCKET, opt, 1)
        except OSError:
            pass
    sock.bind(("0.0.0.0", discovery_port))
    sock.settimeout(0.5)

    found: dict[str, Beacon] = {}
    deadline = time.monotonic() + timeout
    try:
        while time.monotonic() < deadline:
            try:
                data, addr = sock.recvfrom(1024)
            except socket.timeout:
                continue
            try:
                obj = json.loads(data.decode("utf-8", "replace"))
            except ValueError:
                continue
            if obj.get("proto") != "omv-ae3":
                continue
            beacon = Beacon(
                camera_id=obj.get("camera_id", "?"),
                robot_id=obj.get("robot_id", "?"),
                # Trust the packet's source address over the self-reported IP.
                ip=addr[0],
                port=int(obj.get("port", DEFAULT_TCP_PORT)),
                version=int(obj.get("version", 0)),
            )
            found[beacon.camera_id] = beacon
            if camera_id and beacon.camera_id == camera_id:
                break
    finally:
        sock.close()
    return list(found.values())


def resolve(camera_id: str, host: str | None, port: int,
            discovery_timeout: float = 10.0) -> tuple[str, int]:
    """Return (host, port), discovering the address if none was configured."""
    if host:
        return host, port
    LOG.info("no host configured; listening for %s camera beacon", camera_id)
    for beacon in discover(discovery_timeout, camera_id=camera_id):
        if beacon.camera_id == camera_id:
            LOG.info("discovered %s camera at %s:%d", camera_id,
                     beacon.ip, beacon.port)
            return beacon.ip, beacon.port
    raise TimeoutError(
        f"no discovery beacon from the {camera_id!r} camera within "
        f"{discovery_timeout:g}s. Check it is on the same subnet and that "
        f"UDP/{DEFAULT_DISCOVERY_PORT} broadcast is not blocked, or set the "
        f"'host' parameter explicitly."
    )


# ---------------------------------------------------------------------------
# Message stream
# ---------------------------------------------------------------------------
class Message(NamedTuple):
    header: P.Header
    payload: bytes

    @property
    def msg_type(self) -> int:
        return self.header.msg_type

    @property
    def name(self) -> str:
        return self.header.name


class MessageStream:
    """A framed, blocking reader over one TCP connection to the camera.

    Iterating yields :class:`Message`. ``send_control`` is safe to call from
    another thread.
    """

    def __init__(self, host: str, port: int = DEFAULT_TCP_PORT,
                 connect_timeout: float = 10.0,
                 read_timeout: float = 15.0,
                 max_payload: int = 16 << 20):
        self.host = host
        self.port = port
        self.read_timeout = read_timeout
        self.max_payload = max_payload
        self.hello: dict | None = None
        self._tx_lock = threading.Lock()
        self._tx_seq = 0
        self._closed = False

        self.sock = socket.create_connection((host, port), connect_timeout)
        try:
            self.sock.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)
        except OSError:
            pass
        self.sock.settimeout(read_timeout)

    # -- reading ------------------------------------------------------------
    def _recv_exact(self, n: int) -> bytes:
        buf = bytearray(n)
        view = memoryview(buf)
        got = 0
        while got < n:
            k = self.sock.recv_into(view[got:], n - got)
            if k == 0:
                raise ConnectionError("camera closed the connection")
            got += k
        return bytes(buf)

    def read_message(self) -> Message:
        header = P.unpack_header(self._recv_exact(P.HDR_LEN))
        if header.payload_len > self.max_payload:
            raise ValueError(
                f"payload of {header.payload_len} bytes exceeds the "
                f"{self.max_payload} byte cap -- refusing to allocate"
            )
        payload = self._recv_exact(header.payload_len) if header.payload_len else b""
        if header.msg_type == P.MSG_HELLO:
            self.hello = P.decode_json(payload)
        return Message(header, payload)

    def __iter__(self) -> Iterator[Message]:
        while not self._closed:
            try:
                yield self.read_message()
            except socket.timeout:
                raise TimeoutError(
                    f"no data from {self.host}:{self.port} for "
                    f"{self.read_timeout:g}s"
                ) from None

    # -- writing ------------------------------------------------------------
    def send_control(self, obj: dict) -> None:
        with self._tx_lock:
            self._tx_seq = (self._tx_seq + 1) & 0xFFFFFFFF
            self.sock.sendall(P.pack_control(obj, self._tx_seq))

    def close(self) -> None:
        self._closed = True
        try:
            self.sock.shutdown(socket.SHUT_RDWR)
        except OSError:
            pass
        try:
            self.sock.close()
        except OSError:
            pass

    def __enter__(self) -> "MessageStream":
        return self

    def __exit__(self, *exc) -> None:
        self.close()


def run_forever(camera_id: str, host: str | None, port: int,
                on_message: Callable[[Message, MessageStream], None],
                on_connect: Callable[[MessageStream], None] | None = None,
                should_stop: Callable[[], bool] = lambda: False,
                reconnect_delay: float = 2.0,
                discovery_timeout: float = 10.0) -> None:
    """Connect, pump messages into ``on_message``, and reconnect on failure.

    Intended to be the target of a background thread.
    """
    while not should_stop():
        stream = None
        try:
            resolved_host, resolved_port = resolve(
                camera_id, host, port, discovery_timeout)
            LOG.info("connecting to %s camera at %s:%d",
                     camera_id, resolved_host, resolved_port)
            stream = MessageStream(resolved_host, resolved_port)
            LOG.info("connected to %s camera", camera_id)
            if on_connect:
                on_connect(stream)
            for msg in stream:
                if should_stop():
                    break
                on_message(msg, stream)
        except (OSError, TimeoutError, ConnectionError, ValueError) as e:
            LOG.warning("%s camera link error: %s", camera_id, e)
        finally:
            if stream is not None:
                stream.close()
        if should_stop():
            break
        LOG.info("reconnecting to %s camera in %.1fs", camera_id, reconnect_delay)
        time.sleep(reconnect_delay)
