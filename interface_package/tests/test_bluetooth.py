"""Tests for nodes/bluetooth.py, no Bluetooth:
    python -m unittest tests/test_bluetooth.py -v
"""

import asyncio
import struct
import unittest
from unittest import mock

from hil_interface.nodes import bluetooth
from hil_interface.nodes.bluetooth import HEADER, MAX_WINDOW, MIN_WINDOW, Bridge, Kind

FRAME_SIZE = 244


class App:
    """The app's end: numbers its frames, sorts the ones it gets"""

    def __init__(self, bridge, session=7, device="phone"):
        self.bridge, self.session, self.device = bridge, session, device
        self.seq = 0
        self.frames = []
        bridge.notify = self.frames.append

    def send(self, kind, stream=0, payload=b""):
        self.bridge.receive(HEADER.pack(self.session, self.seq, kind, stream) + payload,
                            self.device, FRAME_SIZE)
        self.seq = (self.seq + 1) % 256

    def hello(self):
        self.send(Kind.HELLO, payload=bytes([bluetooth.VERSION]))

    def got(self, kind):
        return [f[HEADER.size:] for f in self.frames if HEADER.unpack_from(f)[2] == kind]

    def data(self):
        return b"".join(self.got(Kind.DATA))

    def ack(self):
        self.send(Kind.ACK, payload=struct.pack("<I", len(self.data())))


async def until(condition):
    async with asyncio.timeout(3):
        while not condition():
            await asyncio.sleep(0.005)


class TestBridge(unittest.IsolatedAsyncioTestCase):
    async def asyncSetUp(self):
        self.closed = asyncio.Event()

        async def node(reader, writer):  # echoes, "big" asks for a lot
            while data := await reader.read(1000):
                writer.write(bytes(range(256)) * 400 if data == b"big" else data)
            writer.close()
            self.closed.set()

        self.server = await asyncio.start_server(node, "127.0.0.1", 0)
        self.port = self.server.sockets[0].getsockname()[1]
        self.bridge = Bridge(None, ports=(self.port,))
        self.app = App(self.bridge)

    async def asyncTearDown(self):
        self.bridge.close("test over")
        self.server.close()
        await asyncio.sleep(0)

    async def open(self):
        self.app.hello()
        self.app.send(Kind.OPEN, 1, b"\0")
        await until(lambda: self.app.got(Kind.OPENED))

    async def test_bytes_go_both_ways(self):
        await self.open()
        self.assertEqual(self.app.got(Kind.WELCOME), [struct.pack("<H", FRAME_SIZE)])
        self.app.send(Kind.DATA, 1, b"hello")
        await until(lambda: self.app.data() == b"hello")

    async def test_window_and_frame_size(self):
        await self.open()
        self.app.send(Kind.DATA, 1, b"big")
        await until(lambda: len(self.app.data()) > MIN_WINDOW - FRAME_SIZE)
        await asyncio.sleep(0.05)
        self.assertLessEqual(len(self.app.data()), MIN_WINDOW)

        def all_there():
            self.app.ack()
            return len(self.app.data()) == 256 * 400
        await until(all_there)
        self.assertEqual(self.app.data(), bytes(range(256)) * 400)
        self.assertLessEqual(max(map(len, self.app.frames)), FRAME_SIZE)
        self.assertEqual([f[2] for f in self.app.frames],
                         [n % 256 for n in range(len(self.app.frames))])

    async def test_window_follows_the_speed(self):
        self.app.hello()
        session = self.bridge.session
        now = session.acks[0][0]
        with mock.patch.object(bluetooth.time, "monotonic", lambda: now):
            for rate, window in ((3700, 1110), (100000, MAX_WINDOW), (500, MIN_WINDOW)):
                for _ in range(30):
                    now += 0.1
                    session.ack(session.acked + rate // 10)
                self.assertAlmostEqual(session.window, window, delta=window * 0.1)

    async def test_status_goes_before_telemetry(self):
        self.app.hello()
        session = self.bridge.session
        session.window = 0
        tasks = [asyncio.create_task(session.send_data(stream, b"x", telemetry))
                 for stream, telemetry in ((1, True), (1, True), (2, False), (2, False), (3, False))]
        await asyncio.sleep(0)
        tasks[2].cancel()  # its stream was closed
        await asyncio.sleep(0)
        self.assertEqual(self.app.data(), b"")
        session.ack(0)
        await asyncio.wait(tasks, timeout=1)
        # telemetry is not starved: its turn comes after two status frames
        self.assertEqual([f[4] for f in self.app.frames if f[3] == Kind.DATA], [2, 3, 1, 1])

    async def test_silent_app_loses_its_connections(self):
        await self.open()
        with mock.patch.object(bluetooth, "SESSION_TIMEOUT", 0.05):
            self.bridge.check()
            self.assertIsNotNone(self.bridge.session)
            await asyncio.sleep(0.1)
            self.bridge.check()
        self.assertIsNone(self.bridge.session)
        await asyncio.wait_for(self.closed.wait(), 1)

    async def test_lost_frame_ends_the_session(self):
        await self.open()
        self.app.seq += 1
        self.app.send(Kind.DATA, 1, b"x")
        self.assertIsNone(self.bridge.session)
        await asyncio.wait_for(self.closed.wait(), 1)

    async def test_close_of_one_stream(self):
        await self.open()
        self.app.send(Kind.CLOSE, 1)
        await asyncio.wait_for(self.closed.wait(), 1)
        self.assertIsNotNone(self.bridge.session)
        self.assertEqual(self.app.got(Kind.CLOSE), [])

    async def test_second_device_is_told_busy(self):
        await self.open()
        first = self.bridge.session
        other = App(self.bridge, session=8, device="laptop")
        other.hello()
        self.assertEqual([HEADER.unpack(f) for f in other.frames], [(8, 0, Kind.BUSY, 0)])
        other.send(Kind.DATA, 1, b"x")
        self.assertIs(self.bridge.session, first)

    async def test_unknown_node_and_closed_port(self):
        self.app.hello()
        self.app.send(Kind.OPEN, 1, b"\x09")
        self.assertEqual(len(self.app.got(Kind.CLOSE)), 1)
        self.server.close()
        await self.server.wait_closed()
        self.app.send(Kind.OPEN, 2, b"\0")
        await until(lambda: len(self.app.got(Kind.CLOSE)) == 2)

    async def test_other_version_is_refused(self):
        self.app.send(Kind.HELLO, payload=b"\xff")
        self.assertEqual(len(self.app.got(Kind.CLOSE)), 1)
        self.assertIsNone(self.bridge.session)

    async def test_gatt_write_reaches_the_bridge(self):
        Variant, notify, root, objects = bluetooth.gatt_objects(self.bridge)
        rx = objects[f"{root}/service/rx"]
        write = type(rx).WriteValue.__wrapped__ if hasattr(type(rx).WriteValue, "__wrapped__") else rx.WriteValue
        frame = HEADER.pack(7, 0, Kind.HELLO, 0) + bytes([bluetooth.VERSION])
        options = {"mtu": Variant("q", 185), "device": Variant("o", "/phone")}
        write(rx, frame, options) if write is not rx.WriteValue else write(frame, options)
        self.assertEqual(self.app.got(Kind.WELCOME), [struct.pack("<H", 182)])


if __name__ == "__main__":
    unittest.main()
