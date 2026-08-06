#!/usr/bin/env python3
"""Browser viewer for the OpenMV AE3 wrist camera -- bring-up and testing.

Serves ``viewer.html`` over HTTP and relays the camera's binary stream to the
page over a WebSocket, forwarding control messages back the other way.

Deliberately stdlib-only: no websockets, no numpy, no ROS. It runs on a bare
Python 3.9+ install so you can point it at a camera before the ROS workspace is
built, and it needs no re-encoding -- the exact frames the camera sent are
relayed to the browser, which parses the same 24-byte header.

    python3 -m openmv_ae3_bridge.viewer_server --camera-id left
    python3 -m openmv_ae3_bridge.viewer_server --host 10.0.0.42 --http-port 8000

Then open http://localhost:8000/
"""

from __future__ import annotations

import argparse
import asyncio
import base64
import hashlib
import json
import logging
import os
import struct
import sys
import threading
from collections import deque

try:
    from . import net
    from . import protocol as P
except ImportError:  # running the file directly, outside the package
    sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
    from openmv_ae3_bridge import net
    from openmv_ae3_bridge import protocol as P

LOG = logging.getLogger("ae3.viewer")

WS_GUID = b"258EAFA5-E914-47DA-95CA-C5AB0DC85B11"
HERE = os.path.dirname(os.path.abspath(__file__))

# Bulk frames are latest-wins: a browser that falls behind should show the
# newest frame, never a backlog of stale ones.
LATEST_ONLY = P.IMAGE_TYPES
TELEMETRY_MAX = 240


# ---------------------------------------------------------------------------
# Minimal WebSocket framing (server side, RFC 6455)
# ---------------------------------------------------------------------------
def ws_encode(payload: bytes, opcode: int = 0x2) -> bytes:
    """Encode one unfragmented, unmasked server frame."""
    n = len(payload)
    if n < 126:
        head = struct.pack("!BB", 0x80 | opcode, n)
    elif n < 65536:
        head = struct.pack("!BBH", 0x80 | opcode, 126, n)
    else:
        head = struct.pack("!BBQ", 0x80 | opcode, 127, n)
    return head + payload


async def ws_read_frame(reader: asyncio.StreamReader):
    """Read one client frame. Returns (opcode, payload) or None at EOF."""
    head = await reader.readexactly(2)
    b0, b1 = head[0], head[1]
    opcode = b0 & 0x0F
    masked = bool(b1 & 0x80)
    length = b1 & 0x7F
    if length == 126:
        length = struct.unpack("!H", await reader.readexactly(2))[0]
    elif length == 127:
        length = struct.unpack("!Q", await reader.readexactly(8))[0]
    if length > (1 << 20):
        raise ValueError("oversized client frame")
    mask = await reader.readexactly(4) if masked else b""
    data = await reader.readexactly(length) if length else b""
    if masked and data:
        data = bytes(b ^ mask[i & 3] for i, b in enumerate(data))
    return opcode, data


def ws_accept_key(client_key: str) -> str:
    digest = hashlib.sha1(client_key.encode() + WS_GUID).digest()
    return base64.b64encode(digest).decode()


# ---------------------------------------------------------------------------
# Browser client
# ---------------------------------------------------------------------------
class BrowserClient:
    def __init__(self, writer: asyncio.StreamWriter):
        self.writer = writer
        self.latest: dict[int, bytes] = {}
        self.queue: deque[bytes] = deque(maxlen=TELEMETRY_MAX)
        self.wake = asyncio.Event()
        self.alive = True
        self.dropped = 0

    def offer(self, msg_type: int, framed: bytes) -> None:
        if msg_type in LATEST_ONLY:
            if msg_type in self.latest:
                self.dropped += 1
            self.latest[msg_type] = framed
        else:
            if len(self.queue) == self.queue.maxlen:
                self.dropped += 1
            self.queue.append(framed)
        self.wake.set()

    async def pump(self) -> None:
        """Drain into the socket, telemetry first so it stays responsive."""
        while self.alive:
            if not self.queue and not self.latest:
                self.wake.clear()
                try:
                    await asyncio.wait_for(self.wake.wait(), timeout=1.0)
                except asyncio.TimeoutError:
                    continue
            while self.queue:
                await self._send(self.queue.popleft())
            for msg_type in list(self.latest):
                framed = self.latest.pop(msg_type, None)
                if framed is not None:
                    await self._send(framed)

    async def _send(self, framed: bytes) -> None:
        try:
            self.writer.write(ws_encode(framed))
            await self.writer.drain()
        except (ConnectionError, OSError):
            self.alive = False

    async def send_text(self, obj: dict) -> None:
        try:
            self.writer.write(ws_encode(json.dumps(obj).encode(), opcode=0x1))
            await self.writer.drain()
        except (ConnectionError, OSError):
            self.alive = False


# ---------------------------------------------------------------------------
# Hub: camera thread <-> browser clients
# ---------------------------------------------------------------------------
class Hub:
    def __init__(self, camera_id: str, host: str | None, port: int,
                 discovery_timeout: float):
        self.camera_id = camera_id
        self.host = host
        self.port = port
        self.discovery_timeout = discovery_timeout
        self.clients: set[BrowserClient] = set()
        self.loop: asyncio.AbstractEventLoop | None = None
        self.stream: net.MessageStream | None = None
        self.hello_framed: bytes | None = None
        self.connected = False
        self._stop = threading.Event()

    # -- camera side (background thread) ---------------------------------
    def start(self, loop: asyncio.AbstractEventLoop) -> None:
        self.loop = loop
        threading.Thread(target=self._run, daemon=True, name="ae3-link").start()

    def _run(self) -> None:
        net.run_forever(
            camera_id=self.camera_id, host=self.host, port=self.port,
            on_message=self._on_message, on_connect=self._on_connect,
            should_stop=self._stop.is_set,
            discovery_timeout=self.discovery_timeout,
        )

    def _on_connect(self, stream: net.MessageStream) -> None:
        self.stream = stream
        self.connected = True
        self._notify_status()

    def _on_message(self, msg: net.Message, stream: net.MessageStream) -> None:
        framed = P.pack_header(msg.msg_type, msg.header.seq,
                               msg.header.timestamp_us,
                               len(msg.payload), msg.header.flags) + bytes(msg.payload)
        if msg.msg_type == P.MSG_HELLO:
            # Replay to any browser that connects later.
            self.hello_framed = framed
        if self.loop is not None:
            self.loop.call_soon_threadsafe(self._fanout, msg.msg_type, framed)

    def _fanout(self, msg_type: int, framed: bytes) -> None:
        for client in list(self.clients):
            if client.alive:
                client.offer(msg_type, framed)
            else:
                self.clients.discard(client)

    def _notify_status(self) -> None:
        if self.loop is None:
            return

        def announce():
            for client in list(self.clients):
                asyncio.create_task(client.send_text({
                    "type": "status", "connected": self.connected,
                    "camera_id": self.camera_id,
                }))
        self.loop.call_soon_threadsafe(announce)

    def send_control(self, obj: dict) -> tuple[bool, str]:
        stream = self.stream
        if stream is None:
            return False, "not connected to the camera"
        try:
            stream.send_control(obj)
            return True, ""
        except OSError as e:
            self.connected = False
            return False, str(e)

    def stop(self) -> None:
        self._stop.set()


# ---------------------------------------------------------------------------
# HTTP + WebSocket server
# ---------------------------------------------------------------------------
async def handle_conn(reader: asyncio.StreamReader, writer: asyncio.StreamWriter,
                      hub: Hub) -> None:
    peer = writer.get_extra_info("peername")
    try:
        request_line = await asyncio.wait_for(reader.readline(), timeout=10.0)
    except (asyncio.TimeoutError, ConnectionError):
        writer.close()
        return
    if not request_line:
        writer.close()
        return

    headers: dict[str, str] = {}
    while True:
        line = await reader.readline()
        if line in (b"\r\n", b"\n", b""):
            break
        if b":" in line:
            key, _, value = line.decode("latin-1").partition(":")
            headers[key.strip().lower()] = value.strip()

    try:
        method, path, _ = request_line.decode("latin-1").split(maxsplit=2)
    except ValueError:
        writer.close()
        return

    if headers.get("upgrade", "").lower() == "websocket":
        await serve_websocket(reader, writer, headers, hub, peer)
        return

    await serve_http(writer, method, path.split("?", 1)[0], hub)


async def serve_http(writer: asyncio.StreamWriter, method: str, path: str,
                     hub: Hub) -> None:
    def respond(status: str, body: bytes, ctype: str) -> None:
        writer.write(
            f"HTTP/1.1 {status}\r\n"
            f"Content-Type: {ctype}\r\n"
            f"Content-Length: {len(body)}\r\n"
            "Cache-Control: no-store\r\n"
            "Connection: close\r\n\r\n".encode() + body
        )

    if method != "GET":
        respond("405 Method Not Allowed", b"", "text/plain")
    elif path in ("/", "/index.html", "/viewer.html"):
        try:
            with open(os.path.join(HERE, "viewer.html"), "rb") as fh:
                respond("200 OK", fh.read(), "text/html; charset=utf-8")
        except OSError as e:
            respond("500 Internal Server Error",
                    f"cannot read viewer.html: {e}".encode(), "text/plain")
    elif path == "/status":
        body = json.dumps({"connected": hub.connected,
                           "camera_id": hub.camera_id,
                           "clients": len(hub.clients)}).encode()
        respond("200 OK", body, "application/json")
    else:
        respond("404 Not Found", b"not found", "text/plain")

    try:
        await writer.drain()
    except (ConnectionError, OSError):
        pass
    writer.close()


async def serve_websocket(reader, writer, headers, hub: Hub, peer) -> None:
    key = headers.get("sec-websocket-key")
    if not key:
        writer.write(b"HTTP/1.1 400 Bad Request\r\nConnection: close\r\n\r\n")
        writer.close()
        return
    writer.write(
        b"HTTP/1.1 101 Switching Protocols\r\n"
        b"Upgrade: websocket\r\n"
        b"Connection: Upgrade\r\n"
        b"Sec-WebSocket-Accept: " + ws_accept_key(key).encode() + b"\r\n\r\n"
    )
    await writer.drain()
    LOG.info("browser connected from %s", peer)

    client = BrowserClient(writer)
    hub.clients.add(client)
    pump = asyncio.create_task(client.pump())
    await client.send_text({"type": "status", "connected": hub.connected,
                            "camera_id": hub.camera_id})
    if hub.hello_framed:
        client.offer(P.MSG_HELLO, hub.hello_framed)

    try:
        while client.alive:
            try:
                opcode, data = await ws_read_frame(reader)
            except (asyncio.IncompleteReadError, ConnectionError, ValueError):
                break
            if opcode == 0x8:              # close
                break
            if opcode == 0x9:              # ping -> pong
                writer.write(ws_encode(data, opcode=0xA))
                await writer.drain()
                continue
            if opcode != 0x1:
                continue
            try:
                obj = json.loads(data.decode("utf-8", "replace"))
            except ValueError:
                continue
            ok, err = hub.send_control(obj)
            await client.send_text({"type": "control_result", "ok": ok,
                                    "error": err, "sent": obj})
    finally:
        client.alive = False
        client.wake.set()
        hub.clients.discard(client)
        pump.cancel()
        try:
            writer.close()
        except OSError:
            pass
        LOG.info("browser disconnected from %s (dropped %d frames)",
                 peer, client.dropped)


async def run(args) -> None:
    hub = Hub(args.camera_id, args.host or None, args.port,
              args.discovery_timeout)
    hub.start(asyncio.get_running_loop())

    server = await asyncio.start_server(
        lambda r, w: handle_conn(r, w, hub), args.bind, args.http_port)
    where = ", ".join(str(s.getsockname()) for s in server.sockets)
    LOG.info("viewer listening on %s", where)
    display_host = "localhost" if args.bind in ("0.0.0.0", "::", "") else args.bind
    print(f"\n  Open http://{display_host}:{args.http_port}/ in a browser\n")
    async with server:
        await server.serve_forever()


def main(argv=None) -> int:
    parser = argparse.ArgumentParser(
        description="Browser viewer for the OpenMV AE3 wrist camera.")
    parser.add_argument("--camera-id", default="left", choices=["left", "right"],
                        help="which camera to look for via UDP discovery")
    parser.add_argument("--host", default="",
                        help="camera IP; skips discovery when given")
    parser.add_argument("--port", type=int, default=net.DEFAULT_TCP_PORT,
                        help="camera TCP port (default %(default)s)")
    parser.add_argument("--discovery-timeout", type=float, default=10.0)
    parser.add_argument("--http-port", type=int, default=8000,
                        help="port to serve the viewer on (default %(default)s)")
    parser.add_argument("--bind", default="127.0.0.1",
                        help="viewer bind address; use 0.0.0.0 to allow other "
                             "machines on the network to open it "
                             "(default %(default)s)")
    parser.add_argument("-v", "--verbose", action="store_true")
    args = parser.parse_args(argv)

    logging.basicConfig(
        level=logging.DEBUG if args.verbose else logging.INFO,
        format="%(asctime)s %(levelname)-7s %(name)s: %(message)s",
    )
    try:
        asyncio.run(run(args))
    except KeyboardInterrupt:
        print("\nstopped")
    return 0


if __name__ == "__main__":
    sys.exit(main())
