import grpc
import threading
import time
import os
import argparse
from concurrent import futures

from hil_interface.drivers.rs_interface import RSInterface
from hil_interface.drivers.vn_interface import VNInterface
from hil_interface.drivers.vesc_interface import VESCInterface
from hil_interface.grpc_gen import hardware_pb2, hardware_pb2_grpc
from hil_interface.rate_loop import RateLoop

import numpy as np
import quaternion

LOOP_HZ = 200
_X, _Y, _Z = np.eye(3)

def ypr_to_quaternion(roll, pitch, yaw):
    """Euler angles to quaternion function, 3-2-1 (yaw, pitch, roll) order

    Args:
        roll (float): rotation about x (deg)
        pitch (float): rotation about y (deg)
        yaw (float): rotation about z (deg)

    Returns:
        np.quaternion: body to reference frame rotation, w >= 0
    """
    roll, pitch, yaw = np.radians([roll, pitch, yaw])
    q = (
        quaternion.from_rotation_vector(yaw * _Z)
        * quaternion.from_rotation_vector(pitch * _Y)
        * quaternion.from_rotation_vector(roll * _X)
    )
    return -q if q.w < 0 else q

class HardwareInterfaceNode:
    def __init__(self, rate=LOOP_HZ, rt_priority=None, cpu=None):
        """Hardware interface node, reads the plant in a fixed rate loop and
        keeps the newest sample for the gRPC streams. Call start to run it.

        Args:
            rate (int): control loop rate (Hz), the VN-100 streams at the same rate
            rt_priority (int): SCHED_FIFO priority of the loop thread, None for normal
            cpu (int): CPU core to pin the loop thread to, None for any core
        """
        self.vn = VNInterface(rate=rate)
        self.rs = RSInterface()
        self.loop = RateLoop(
            rate, self.control_step, name="control_loop", rt_priority=rt_priority, cpu=cpu
        )
        # newest sample, read by the gRPC threads, seq goes up by 1 per sample
        self._sample_cond = threading.Condition()
        self._sample_seq = 0
        self._sample_stamp_ns = 0
        self._sample_q = None
        self._stopped = False

    def start(self):
        """Node start function, connects the hardware then starts the loop"""
        self.vn.vn_init()
        self.loop.start()

    def stop(self):
        """Node stop function, stops the loop then frees the hardware. Safe to call twice"""
        self.loop.stop()
        with self._sample_cond:
            self._stopped = True
            self._sample_cond.notify_all()  # wake the streams so they end
        self.vn.vn_close()

    def control_step(self):
        """One loop tick, runs every 1 / rate s on the loop thread.
        Keep it short: no prints, no blocking reads
        """
        stamp_ns = time.time_ns()
        roll, pitch, yaw = self.vn.vn_read()
        omega_z, yaw = self.rs.yaw_imu_read() 
        q = ypr_to_quaternion(roll, pitch, yaw)
        with self._sample_cond:
            self._sample_q = q
            self._sample_stamp_ns = stamp_ns
            self._sample_seq += 1
            self._sample_cond.notify_all()

    def wait_sample(self, last_seq, timeout=0.1):
        """Newer sample wait function, for the gRPC streams

        Args:
            last_seq (int): seq of the sample the caller already has
            timeout (float): max wait (s)

        Returns:
            tuple: (seq, stamp_ns, np.quaternion), None on timeout or when the node stops
        """
        with self._sample_cond:
            self._sample_cond.wait_for(
                lambda: self._sample_seq != last_seq or self._stopped, timeout
            )
            if self._stopped or self._sample_seq == last_seq:
                return None
            return self._sample_seq, self._sample_stamp_ns, self._sample_q

class PlantServicer(hardware_pb2_grpc.PlantServiceServicer):
    def __init__(self, node):
        """gRPC PlantService, streams the node's plant samples

        Args:
            node (HardwareInterfaceNode): node that owns the samples
        """
        self.node = node

    def StreamPlant(self, request, context):
        """Plant quaternion stream, one message per loop tick until the client
        leaves or the node stops. A slow client skips samples, it never lags behind
        """
        seq = 0
        while context.is_active() and self.node.loop.is_running():
            sample = self.node.wait_sample(seq)
            if sample is None:
                continue
            seq, stamp_ns, q = sample
            msg = hardware_pb2.PlantQuaternion(
                q=hardware_pb2.Quaternion(w=q.w, x=q.x, y=q.y, z=q.z)
            )
            msg.stamp.FromNanoseconds(stamp_ns)
            yield msg

def main():
    parser = argparse.ArgumentParser(description="HIL hardware interface node")
    parser.add_argument("--port", type=int, default=50051, help="gRPC port")
    parser.add_argument("--rate", type=int, default=LOOP_HZ, help="control loop rate (Hz)")
    parser.add_argument(
        "--rt-priority", type=int, default=None,
        help="SCHED_FIFO priority 1-99 for the loop, needs root or CAP_SYS_NICE",
    )
    parser.add_argument("--cpu", type=int, default=None, help="CPU core for the loop")
    args = parser.parse_args()

    node = HardwareInterfaceNode(rate=args.rate, rt_priority=args.rt_priority, cpu=args.cpu)
    # each open stream holds one worker thread
    server = grpc.server(futures.ThreadPoolExecutor(max_workers=8))
    hardware_pb2_grpc.add_PlantServiceServicer_to_server(PlantServicer(node), server)
    server.add_insecure_port(f"[::]:{args.port}")

    node.start()
    server.start()
    print(f"loop at {args.rate} Hz, gRPC on port {args.port}, Ctrl+C to stop")
    try:
        while node.loop.is_running():
            time.sleep(1.0)
            loop = node.loop
            print(
                f"ticks {loop.ticks}  overruns {loop.overruns}  "
                f"max late {loop.max_late_ns / 1e6:.3f} ms"
            )
    except KeyboardInterrupt:
        pass
    finally:
        server.stop(grace=0.5)
        node.stop()

if __name__ == "__main__":
    main()
