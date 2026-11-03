"""Building blocks shared by every node of the rig: Timer runs a callback at
a fixed rate in its own thread, Topic holds the newest message for the gRPC
streams, like a ROS timer and a ROS topic with depth 1. euler_to_quaternion
is the one attitude convention of the rig. SERVER_OPTIONS are the gRPC
server options of the control nodes.

    from hil_interface.common import SERVER_OPTIONS, Timer, Topic, euler_to_quaternion
"""

import threading
import time

import quaternion

# the server pings every client each second and drops one that does not answer
# within 1 s: a UI that is gone without closing (WiFi lost, frozen) ends its
# goal stream, which stops the wheels or the masses. Without these the goal
# keeps running.
# ping_timeout_ms is the one that closes the connection in grpcio 1.84
SERVER_OPTIONS = [
    ("grpc.keepalive_time_ms", 1000),
    ("grpc.keepalive_timeout_ms", 1000),
    ("grpc.http2.ping_timeout_ms", 1000),
    ("grpc.http2.max_pings_without_data", 0),
]


class Timer:
    """Calls callback every timer_period_sec in its own daemon thread.

    The period is kept from the start time, so it does not drift. A callback
    longer than the period is not caught up: the next one runs at once. An
    error in the callback stops the timer and is kept in error.
    """

    def __init__(self, timer_period_sec, callback):
        """
        Args:
            timer_period_sec (float): period (s), 0 runs the callback again at once
            callback (callable): called with no arguments
        """
        self.timer_period = timer_period_sec
        self.callback = callback
        self.is_running = False
        self.thread = None
        self.error = None  # the exception that stopped the timer

    def start(self):
        """Starts the timer thread"""
        self.is_running = True
        self.thread = threading.Thread(target=self._run, daemon=True)
        self.thread.start()

    def _run(self):
        """Timer thread loop"""
        next_time = time.perf_counter()
        while self.is_running:
            try:
                self.callback()
            except Exception as error:
                self.error = error
                print(f"timer stopped by {error!r}")
                return

            next_time += self.timer_period
            sleep_time = next_time - time.perf_counter()
            if sleep_time > 0:
                time.sleep(sleep_time)
            else:
                next_time = time.perf_counter()  # late, start the period again from now

    def is_alive(self):
        """
        Returns:
            bool: the timer thread runs
        """
        return self.thread is not None and self.thread.is_alive()

    def cancel(self):
        """Stops the timer after the callback that runs now"""
        self.is_running = False


class Topic:
    """Newest message of one topic, like a ROS topic with depth 1.

    The publish timer publishes, every gRPC stream waits for the next message.
    The message must have header.seq, that is how a new one is found.
    """

    def __init__(self):
        self._cond = threading.Condition()
        self._msg = None

    def publish(self, msg):
        """Replaces the message and wakes every subscriber

        Args:
            msg: protobuf message with header.seq
        """
        with self._cond:
            self._msg = msg
            self._cond.notify_all()

    def wait_next(self, last_seq, timeout=0.1):
        """Waits for a message newer than last_seq

        Args:
            last_seq (int): seq of the last message the caller got, 0 for none
            timeout (float): s to wait

        Returns:
            message, or None after timeout s, so the caller can check its client
        """
        with self._cond:
            self._cond.wait_for(
                lambda: self._msg is not None and self._msg.header.seq != last_seq, timeout
            )
            if self._msg is None or self._msg.header.seq == last_seq:
                return None
            return self._msg


def euler_to_quaternion(roll, pitch, yaw):
    """Unit quaternion of a ZYX (yaw, pitch, roll) attitude. Not
    quaternion.from_euler_angles, that one is ZYZ.

    Args:
        roll (float): rad about x
        pitch (float): rad about y
        yaw (float): rad about z

    Returns:
        quaternion.quaternion: with w >= 0, q and -q are the same attitude
    """
    q = (
        quaternion.from_rotation_vector([0.0, 0.0, yaw])
        * quaternion.from_rotation_vector([0.0, pitch, 0.0])
        * quaternion.from_rotation_vector([roll, 0.0, 0.0])
    )
    return -q if q.w < 0 else q
