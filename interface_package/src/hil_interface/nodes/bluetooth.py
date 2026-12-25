"""Bluetooth node: the operator app reaches the rig over Bluetooth LE.

The rig advertises one GATT service. The app writes frames to RX and gets
frames as notifications of TX. The frames carry a few byte streams, each one a
TCP connection to the TLS port of a node on this computer, so the app's TLS,
certificate pin and token are the same as over WiFi: this node sees only
encrypted bytes, and it reaches nothing but the three TLS ports. No pairing.

A frame, little endian (hil_app/src-tauri/src/link/ble.rs is the other end):

    u16 session   chosen by the app
    u8  seq       counts the frames of one direction, a gap ends the session
    u8  kind      see Kind
    u8  stream    chosen by the app, 0 without one
    ...           payload

Bluetooth is slow (3.7 KB/s measured on the LattePanda), so the rig keeps only
as many bytes on the way as the link carries in QUEUE_TIME: older data waits in
the nodes, whose streams then skip to the newest message, and the keepalive
pings of the nodes (1 s) are not stuck behind a long queue. The RW and AMB
nodes (status, Stop) go before the telemetry of the hardware node. The app
sends an ACK every 512 bytes and at least every second; without a frame for SESSION_TIMEOUT every
connection is closed, which ends a running goal like a lost WiFi does.

    python -m hil_interface.nodes.bluetooth
"""

import asyncio
import socket
import struct
import time
from collections import deque
from enum import IntEnum

from hil_interface.common import TLS_PORT_OFFSET

SERVICE = "6d1f0001-5e0b-4b0e-9d5c-4e4152495448"
RX = "6d1f0002-5e0b-4b0e-9d5c-4e4152495448"  # app to rig
TX = "6d1f0003-5e0b-4b0e-9d5c-4e4152495448"  # rig to app
VERSION = 2
PORTS = tuple(port + TLS_PORT_OFFSET for port in (50051, 50052, 50053))  # hardware, RW, AMB

HEADER = struct.Struct("<HBBB")
QUEUE_TIME = 0.3  # s, what may be on the way
MIN_WINDOW = 1024  # bytes sent and not acknowledged, room for two frames
MAX_WINDOW = 6144
RATE_TIME = 1.0  # s, the link speed is measured over this
STATUS_IN_A_ROW = 2  # status frames before a waiting telemetry frame
SESSION_TIMEOUT = 3.0  # s
CONNECT_TIMEOUT = 2.0  # s
SOCKET_BUFFER = 4096


class Kind(IntEnum):
    HELLO = 1    # app: u8 version
    WELCOME = 2  # rig: u16 longest frame
    BUSY = 3     # rig: another device is connected
    OPEN = 4     # app: u8 index in PORTS
    OPENED = 5   # rig
    CLOSE = 6    # both, also the answer to an OPEN that failed
    DATA = 7     # both
    ACK = 8      # app: u32 DATA bytes received in the session, modulo 2**32


class Session:
    """The connections of one app"""

    def __init__(self, number, device, frame_size, notify):
        self.number = number
        self.device = device
        self.payload_size = frame_size - HEADER.size
        self.notify = notify
        self.heard = time.monotonic()
        self.seq_in = 1  # HELLO was 0
        self.seq_out = 0
        self.sent = 0
        self.acked = 0
        self.window = MIN_WINDOW
        self.acks = deque([(self.heard, 0)])  # (time, bytes) of the last RATE_TIME
        self.waiting = deque(), deque()  # status, telemetry: (stream, data, future)
        self.in_a_row = 0
        self.writers = {}
        self.tasks = {}

    def send(self, kind, stream=0, payload=b""):
        """Notifies the app of one frame"""
        self.notify(HEADER.pack(self.number, self.seq_out, kind, stream) + payload)
        self.seq_out = (self.seq_out + 1) % 256

    async def send_data(self, stream, data, telemetry):
        """Sends data once it is its turn and the window has room"""
        sent = asyncio.get_running_loop().create_future()
        self.waiting[telemetry].append((stream, data, sent))
        self._flush()
        await sent

    def _flush(self):
        """Sends the waiting frames the window has room for, status first"""
        while True:
            for queue in self.waiting:
                while queue and queue[0][2].done():  # its stream was closed
                    queue.popleft()
            status, telemetry = self.waiting
            queue = status
            if telemetry and (not status or self.in_a_row >= STATUS_IN_A_ROW):
                queue = telemetry
            if not queue:
                return
            stream, data, sent = queue[0]
            if (self.sent - self.acked) % 2**32 + len(data) > self.window:
                return
            queue.popleft()
            self.in_a_row = self.in_a_row + 1 if queue is status else 0
            self.sent = (self.sent + len(data)) % 2**32
            self.send(Kind.DATA, stream, data)
            sent.set_result(None)

    def ack(self, acked):
        """The app has the first `acked` bytes: fits the window to the speed"""
        now = time.monotonic()
        self.acked = acked
        self.acks.append((now, acked))
        while len(self.acks) > 2 and now - self.acks[1][0] > RATE_TIME:
            self.acks.popleft()
        start, first = self.acks[0]
        rate = (acked - first) % 2**32 / max(now - start, 0.001)
        self.window = int(min(max(rate * QUEUE_TIME, MIN_WINDOW), MAX_WINDOW))
        self._flush()

    async def run_stream(self, stream, port, telemetry):
        """One TCP connection, from OPEN until either end closes it"""
        writer = None
        try:
            sock = socket.socket()
            sock.setblocking(False)
            # small, so the nodes notice a slow link instead of filling it
            sock.setsockopt(socket.SOL_SOCKET, socket.SO_RCVBUF, SOCKET_BUFFER)
            try:
                async with asyncio.timeout(CONNECT_TIMEOUT):
                    await asyncio.get_running_loop().sock_connect(sock, ("127.0.0.1", port))
                    reader, writer = await asyncio.open_connection(sock=sock, limit=SOCKET_BUFFER)
            except BaseException:
                sock.close()
                raise
            sock.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)
            self.writers[stream] = writer
            self.send(Kind.OPENED, stream)
            while data := await reader.read(self.payload_size):
                await self.send_data(stream, data, telemetry)
        except OSError:
            pass  # refused, timed out or reset: the app gets the CLOSE
        finally:
            self.writers.pop(stream, None)
            if self.tasks.get(stream) is asyncio.current_task():
                del self.tasks[stream]
                self.send(Kind.CLOSE, stream)
            if writer:
                writer.close()

    def close_stream(self, stream):
        """Closes the connection without telling the app, which asked for it"""
        task = self.tasks.pop(stream, None)
        if task:
            task.cancel()

    def close(self):
        """Closes every connection"""
        for stream in list(self.tasks):
            self.close_stream(stream)


class Bridge:
    """Frames in, frames out. Knows nothing of BlueZ, see main for that"""

    def __init__(self, notify, ports=PORTS):
        """
        Args:
            notify (callable): sends one frame (bytes) to the app
            ports (tuple): local ports an app can open, by index
        """
        self.notify = notify
        self.ports = ports
        self.session = None

    def close(self, why):
        """Ends the session, if there is one"""
        if self.session:
            print(f"app disconnected: {why}", flush=True)
            self.session.close()
            self.session = None

    def check(self):
        """Ends a session that went silent, to be called a few times a second"""
        if self.session and time.monotonic() - self.session.heard > SESSION_TIMEOUT:
            self.close(f"nothing heard for {SESSION_TIMEOUT:g} s")

    def receive(self, frame, device, frame_size):
        """One frame the app wrote

        Args:
            frame (bytes): the frame
            device (str): the device that wrote it
            frame_size (int): the longest frame its connection carries
        """
        if len(frame) < HEADER.size:
            return
        number, seq, kind, stream = HEADER.unpack_from(frame)
        payload = frame[HEADER.size:]
        if kind == Kind.HELLO:
            self._hello(number, device, frame_size, payload)
            return
        session = self.session
        if not session or session.number != number or session.device != device:
            return
        if seq != session.seq_in:
            self.close("a frame was lost")
            return
        session.seq_in = (seq + 1) % 256
        session.heard = time.monotonic()
        if kind == Kind.DATA:
            writer = session.writers.get(stream)
            if writer:
                writer.write(payload)
        elif kind == Kind.ACK and len(payload) == 4:
            session.ack(struct.unpack("<I", payload)[0])
        elif kind == Kind.OPEN and len(payload) == 1:
            session.close_stream(stream)
            if payload[0] < len(self.ports):
                session.tasks[stream] = asyncio.create_task(
                    session.run_stream(stream, self.ports[payload[0]], telemetry=payload[0] == 0))
            else:
                session.send(Kind.CLOSE, stream)
        elif kind == Kind.CLOSE:
            session.close_stream(stream)

    def _hello(self, number, device, frame_size, payload):
        self.check()
        if self.session and self.session.device != device:
            self.notify(HEADER.pack(number, 0, Kind.BUSY, 0))
            return
        self.close("it connects again")
        session = Session(number, device, frame_size, self.notify)
        if payload[:1] != bytes([VERSION]):
            session.send(Kind.CLOSE)
            return
        self.session = session
        print("app connected", flush=True)
        session.send(Kind.WELCOME, payload=struct.pack("<H", frame_size))


def gatt_objects(bridge):
    """The D-Bus objects BlueZ reads: {path: interface}, and TX's one"""
    from dbus_fast import DBusError, PropertyAccess, Variant
    from dbus_fast.service import ServiceInterface, dbus_method, dbus_property

    read = PropertyAccess.READ
    root = "/th/or/narit/hil"

    class Service(ServiceInterface):
        def __init__(self):
            super().__init__("org.bluez.GattService1")

        @dbus_property(access=read)
        def UUID(self) -> "s":
            return SERVICE

        @dbus_property(access=read)
        def Primary(self) -> "b":
            return True

    class Characteristic(ServiceInterface):
        def __init__(self, uuid, flags):
            super().__init__("org.bluez.GattCharacteristic1")
            self.uuid = uuid
            self.flags = flags
            self.value = b""

        @dbus_property(access=read)
        def UUID(self) -> "s":
            return self.uuid

        @dbus_property(access=read)
        def Service(self) -> "o":
            return f"{root}/service"

        @dbus_property(access=read)
        def Flags(self) -> "as":
            return self.flags

        @dbus_property(access=read)
        def Value(self) -> "ay":
            return self.value

        @dbus_method()
        def WriteValue(self, value: "ay", options: "a{sv}"):
            if self.uuid != RX:
                raise DBusError("org.bluez.Error.NotSupported", "not writable")
            option = {name: variant.value for name, variant in options.items()}
            # 3 bytes of the MTU are ATT's own, 512 is the longest attribute
            size = min(option.get("mtu", 23) - 3, 512)
            bridge.receive(bytes(value), option.get("device", ""), size)

        @dbus_method()
        def StartNotify(self):
            pass

        @dbus_method()
        def StopNotify(self):
            bridge.close("Bluetooth connection closed")

    class Advertisement(ServiceInterface):
        def __init__(self):
            super().__init__("org.bluez.LEAdvertisement1")

        @dbus_property(access=read)
        def Type(self) -> "s":
            return "peripheral"

        @dbus_property(access=read)
        def ServiceUUIDs(self) -> "as":
            return [SERVICE]

        @dbus_property(access=read)
        def LocalName(self) -> "s":
            return "HIL rig"

        @dbus_method()
        def Release(self):
            pass

    tx = Characteristic(TX, ["notify"])

    def notify(frame):
        tx.value = frame
        tx.emit_properties_changed({"Value": frame})

    return Variant, notify, root, {
        f"{root}/service": Service(),
        f"{root}/service/rx": Characteristic(RX, ["write"]),
        f"{root}/service/tx": tx,
        "/th/or/narit/hil_advertisement": Advertisement(),
    }


async def run():
    """Registers the service and the advertisement, then runs until BlueZ or
    the adapter is gone (systemd starts the node again)"""
    from dbus_fast import BusType
    from dbus_fast.aio import MessageBus

    bridge = Bridge(None)
    Variant, bridge.notify, root, objects = gatt_objects(bridge)
    bus = await MessageBus(bus_type=BusType.SYSTEM).connect()

    async def proxy(path):
        return bus.get_proxy_object("org.bluez", path, await bus.introspect("org.bluez", path))

    manager = (await proxy("/")).get_interface("org.freedesktop.DBus.ObjectManager")
    adapters = [path for path, interfaces in (await manager.call_get_managed_objects()).items()
                if "org.bluez.LEAdvertisingManager1" in interfaces
                and "org.bluez.GattManager1" in interfaces]
    if not adapters:
        raise RuntimeError("no Bluetooth LE adapter")
    path = sorted(adapters)[0]
    adapter = await proxy(path)
    settings = adapter.get_interface("org.bluez.Adapter1")
    await settings.set_powered(True)
    for object_path, interface in objects.items():
        bus.export(object_path, interface)
    await adapter.get_interface("org.bluez.GattManager1").call_register_application(root, {})
    await adapter.get_interface("org.bluez.LEAdvertisingManager1").call_register_advertisement(
        "/th/or/narit/hil_advertisement", {})
    print(f"advertising on {path}", flush=True)
    try:
        while await settings.get_powered():
            for _ in range(8):
                await asyncio.sleep(0.25)
                bridge.check()
        raise RuntimeError("the Bluetooth adapter was turned off")
    finally:
        bridge.close("node stopped")


def main():
    """Runs the node until Ctrl+C or an error"""
    try:
        asyncio.run(run())
    except KeyboardInterrupt:
        print("Shutting down")


if __name__ == "__main__":
    main()
