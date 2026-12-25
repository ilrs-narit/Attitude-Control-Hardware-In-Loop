"""A rig without hardware and Bluetooth for the app's over_a_slow_link test
(hil_app/src-tauri/src/link/tls.rs): a hardware node with 200 Hz attitude
behind the Bridge of nodes/bluetooth.py. The radio is a TCP connection with a
u16 length before each frame, as slow as Bluetooth LE.

    PYTHONPATH=src python tests/bluetooth_bridge.py --rate 30000
"""

import argparse
import asyncio
import os
import socket
import struct
import subprocess
import tempfile
import time
from pathlib import Path

from hil_interface.common import SERVER_OPTIONS, TLS_PORT_OFFSET, Timer, Topic, serve
from hil_interface.grpc_gen import hardware_pb2, hardware_pb2_grpc
from hil_interface.nodes.bluetooth import Bridge

FRAME_SIZE = 244
DELAY = 0.03  # s, one way


class Hardware(hardware_pb2_grpc.HardwareServiceServicer):
    def __init__(self):
        self.topic = Topic()
        self.seq = 0
        Timer(0.005, self.publish).start()

    def publish(self):
        self.seq += 1
        message = hardware_pb2.Attitude(roll=0.1, pitch=0.2, yaw=0.3, x_rate=0.1, y_rate=0.1, z_rate=0.1)
        message.header.seq = self.seq
        message.header.stamp.FromNanoseconds(time.time_ns())
        self.topic.publish(message)

    def SubscribeAttitude(self, request, context):
        seq = 0
        while context.is_active():
            message = self.topic.wait_next(seq)
            if message:
                seq = message.header.seq
                yield message


async def radio(reader, writer, ports, rate):
    """One app: frames after DELAY, at most rate bytes/s to the app"""
    queue = asyncio.Queue()
    bridge = Bridge(lambda frame: queue.put_nowait((time.monotonic() + DELAY, frame)), ports)

    async def to_app():
        while True:
            due, frame = await queue.get()
            await asyncio.sleep(max(due - time.monotonic(), len(frame) / rate))
            writer.write(struct.pack("<H", len(frame)) + frame)

    task = asyncio.create_task(to_app())
    try:
        while True:
            size, = struct.unpack("<H", await reader.readexactly(2))
            frame = await reader.readexactly(size)
            await asyncio.sleep(DELAY)
            bridge.receive(frame, "app", FRAME_SIZE)
    except (asyncio.IncompleteReadError, ConnectionError):
        task.cancel()
        bridge.close("test over")


async def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--rate", type=int, default=30000, help="bytes/s to the app")
    args = parser.parse_args()
    directory = tempfile.mkdtemp()
    tool = Path(__file__).parents[1] / "tools" / "tls_setup.sh"
    out = subprocess.check_output(["bash", str(tool), directory], text=True)
    fingerprint = out.split("fingerprint:")[1].strip()
    token = Path(directory, "token").read_text().strip()
    os.environ["HIL_TLS_DIR"] = directory
    with socket.socket() as probe:
        probe.bind(("127.0.0.1", 0))
        port = probe.getsockname()[1]
    servicer = Hardware()
    servers = serve(lambda server: hardware_pb2_grpc.add_HardwareServiceServicer_to_server(servicer, server),
                    port, options=SERVER_OPTIONS)
    ports = (port + TLS_PORT_OFFSET, 1, 1)  # nothing listens on port 1
    server = await asyncio.start_server(lambda r, w: radio(r, w, ports, args.rate), "127.0.0.1", 0)
    host, tcp_port = server.sockets[0].getsockname()
    print(f"HIL_BRIDGE={host}:{tcp_port},{fingerprint},{token}", flush=True)
    async with server:
        await server.serve_forever()
    del servers


if __name__ == "__main__":
    asyncio.run(main())
