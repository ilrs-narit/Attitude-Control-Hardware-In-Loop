"""A rig without hardware and Bluetooth for the app's over_a_slow_link test
(hil_app/src-tauri/src/link/tls.rs): the telemetry and status streams of the
three nodes behind the Bridge of nodes/bluetooth.py. The radio is a TCP
connection with a u16 length before each frame, as slow as the one measured on
the LattePanda: 3.7 KB/s to the app, one write of the app per 60 ms.

    PYTHONPATH=src python tests/bluetooth_bridge.py --rate 3700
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
from hil_interface.grpc_gen import (amb_control_pb2, amb_control_pb2_grpc, hardware_pb2,
                                    hardware_pb2_grpc, rw_control_pb2, rw_control_pb2_grpc)
from hil_interface.nodes.bluetooth import Bridge

FRAME_SIZE = 244
DELAY = 0.03  # s, one way


def stream(rate, make):
    """A server stream of make(), rate Hz, that skips to the newest message"""
    topic = Topic()
    seq = 0

    def publish():
        nonlocal seq
        seq += 1
        message = make()
        message.header.seq = seq
        message.header.stamp.FromNanoseconds(time.time_ns())
        topic.publish(message)

    Timer(1 / rate, publish).start()

    def subscribe(self, request, context):
        last = 0
        while context.is_active():
            message = topic.wait_next(last)
            if message:
                last = message.header.seq
                yield message
    return subscribe


class Hardware(hardware_pb2_grpc.HardwareServiceServicer):
    SubscribeAttitude = stream(200, lambda: hardware_pb2.Attitude(
        roll=.1, pitch=.2, yaw=.3, x_rate=.1, y_rate=.1, z_rate=.1, q_w=.9, q_x=.1, q_y=.1, q_z=.1))
    SubscribeMassDist = stream(200, lambda: hardware_pb2.MassDistance(
        dist_one=.1, dist_two=.1, dist_three=.1, dist_four=.1))
    SubscribeRWTele = stream(200, lambda: hardware_pb2.RWTele(motors=[
        hardware_pb2.RWMotor(motor_id=n, rpm=900, power=3, vin=24, torque=.01) for n in range(1, 5)]))


class RW(rw_control_pb2_grpc.RWControlServiceServicer):
    # the goal and the watcher of a running HOVER
    SubscribeStatus = Execute = stream(50, lambda: rw_control_pb2.RWStatus(
        state=rw_control_pb2.RW_HOVER, torque_x=.01, torque_y=.01, torque_z=.01, goal=1,
        wheel_torques=[.01] * 4, failed=[False] * 4, measured_torque=[.01] * 3))

    def Stop(self, request, context):
        return rw_control_pb2.RWStatus(reason="Stop command")


class AMB(amb_control_pb2_grpc.AMBControlServiceServicer):
    SubscribeStatus = stream(50, lambda: amb_control_pb2.AMBStatus(reason="Stop command " * 8))


def free_port():
    """A port that is free together with the TLS port that belongs to it"""
    while True:
        with socket.socket() as plain, socket.socket() as tls:
            plain.bind(("127.0.0.1", 0))
            port = plain.getsockname()[1]
            try:
                tls.bind(("0.0.0.0", port + TLS_PORT_OFFSET))
            except OSError:
                continue
            return port


async def radio(reader, writer, ports, rate):
    """One app: frames after DELAY, at most rate bytes/s to the app, one write
    of the app at a time (with response, two connection intervals)"""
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
            await asyncio.sleep(2 * DELAY)
            bridge.receive(frame, "app", FRAME_SIZE)
    except (asyncio.IncompleteReadError, ConnectionError):
        task.cancel()
        bridge.close("test over")


async def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--rate", type=int, default=3700, help="bytes/s to the app")
    args = parser.parse_args()
    directory = tempfile.mkdtemp()
    tool = Path(__file__).parents[1] / "tools" / "tls_setup.sh"
    out = subprocess.check_output(["bash", str(tool), directory], text=True)
    fingerprint = out.split("fingerprint:")[1].strip()
    token = Path(directory, "token").read_text().strip()
    os.environ["HIL_TLS_DIR"] = directory
    nodes = ((hardware_pb2_grpc.add_HardwareServiceServicer_to_server, Hardware()),
             (rw_control_pb2_grpc.add_RWControlServiceServicer_to_server, RW()),
             (amb_control_pb2_grpc.add_AMBControlServiceServicer_to_server, AMB()))
    ports, servers = [], []
    for add, servicer in nodes:
        port = free_port()
        servers.append(serve(lambda server, add=add, servicer=servicer: add(servicer, server),
                             port, options=SERVER_OPTIONS))
        ports.append(port + TLS_PORT_OFFSET)
    server = await asyncio.start_server(lambda r, w: radio(r, w, ports, args.rate), "127.0.0.1", 0)
    host, tcp_port = server.sockets[0].getsockname()
    print(f"HIL_BRIDGE={host}:{tcp_port},{fingerprint},{token}", flush=True)
    async with server:
        await server.serve_forever()
    del servers


if __name__ == "__main__":
    asyncio.run(main())
