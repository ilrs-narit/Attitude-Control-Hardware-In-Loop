"""Building blocks shared by every node of the rig: Timer runs a callback at
a fixed rate in its own thread, Topic holds the newest message for the gRPC
streams, like a ROS timer and a ROS topic with depth 1. euler_to_quaternion
is the one attitude convention of the rig. SERVER_OPTIONS are the gRPC
server options of the control nodes; serve starts a node's gRPC servers.

    from hil_interface.common import SERVER_OPTIONS, Timer, Topic, euler_to_quaternion, serve
"""

import hmac
import os
import threading
import time
from concurrent import futures
from pathlib import Path

import grpc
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

# the TLS server of a node listens on its port + this (50061 hardware, 50062
# RW, 50063 AMB), next to the plain one on loopback
TLS_PORT_OFFSET = 10


class TokenAuth(grpc.ServerInterceptor):
    """Refuses every call without `authorization: Bearer <token>`"""

    def __init__(self, token):
        self._expected = f"Bearer {token}".encode()
        self._deny = grpc.unary_unary_rpc_method_handler(
            lambda request, context: context.abort(grpc.StatusCode.UNAUTHENTICATED, "token rejected"))

    def intercept_service(self, continuation, handler_call_details):
        sent = dict(handler_call_details.invocation_metadata or ()).get("authorization", "")
        if hmac.compare_digest(sent.encode(), self._expected):
            return continuation(handler_call_details)
        return self._deny


def thin(messages, period):
    """At most one message per period, always the newest. A change of state is
    not held back, and the last message (why a goal stopped) always comes.

    Args:
        messages (generator): of one server stream, still runs at its own rate
        period (float): s
    """
    held = None
    state = None
    due = 0.0
    try:
        for message in messages:
            now = time.monotonic()
            new_state = getattr(message, "state", None)
            if now < due and new_state == state:
                held = message
                continue
            held, state, due = None, new_state, now + period
            yield message
        if held is not None:
            yield held
    finally:
        messages.close()


class SlowLink(grpc.ServerInterceptor):
    """Thins the streams of an app that sends `hil-slow-link` with its call: it
    is on Bluetooth, where the full 200 Hz telemetry would delay the status and
    the keepalive pings"""

    SUBSCRIBE_PERIOD = 0.5  # s
    GOAL_PERIOD = 0.2  # s, the app calls a status stale after 0.5 s

    def intercept_service(self, continuation, handler_call_details):
        handler = continuation(handler_call_details)
        if (not handler or not handler.unary_stream
                or "hil-slow-link" not in dict(handler_call_details.invocation_metadata or ())):
            return handler
        method = handler_call_details.method.rsplit("/", 1)[-1]
        period = self.SUBSCRIBE_PERIOD if method.startswith("Subscribe") else self.GOAL_PERIOD
        return grpc.unary_stream_rpc_method_handler(
            lambda request, context: thin(handler.unary_stream(request, context), period),
            handler.request_deserializer, handler.response_serializer)


def tls_files(directory):
    """(server credentials, token) from cert.pem, key.pem and token in
    directory (tools/tls_setup.sh makes them), None without the directory"""
    if not directory:
        return None
    path = Path(directory)
    try:
        cert = (path / "cert.pem").read_bytes()
        key = (path / "key.pem").read_bytes()
        token = (path / "token").read_text().strip()
    except OSError as error:
        print(f"no TLS server: {error}", flush=True)
        return None
    if len(token) < 16:
        print(f"no TLS server: the token in {path} is shorter than 16 characters", flush=True)
        return None
    return grpc.ssl_server_credentials([(key, cert)]), token


def serve(add_servicer, port, workers=8, options=None):
    """Starts a node's gRPC servers and returns them.

    The plain one on HIL_BIND_ADDRESS:port (127.0.0.1 by default) is for the
    other nodes and the SSH tunnel of the laptop UI. When HIL_TLS_DIR holds the
    TLS files, a second one on HIL_TLS_ADDRESS (default every interface) at
    port + TLS_PORT_OFFSET is for the phone app: encrypted, and every call
    needs the token. Both get the same options, so a client that drops off
    the WiFi ends its goal the same way.

    Args:
        add_servicer (callable): adds the node's one servicer to a server
        port (int): the node's plain port
    """
    def server(interceptors=()):
        s = grpc.server(futures.ThreadPoolExecutor(max_workers=workers),
                        interceptors=interceptors, options=options)
        add_servicer(s)
        return s

    plain = server()
    plain.add_insecure_port(f"{os.environ.get('HIL_BIND_ADDRESS', '127.0.0.1')}:{port}")
    servers = [plain]
    tls = tls_files(os.environ.get("HIL_TLS_DIR"))
    if tls:
        credentials, token = tls
        secure = server([TokenAuth(token), SlowLink()])
        address = f"{os.environ.get('HIL_TLS_ADDRESS', '0.0.0.0')}:{port + TLS_PORT_OFFSET}"
        secure.add_secure_port(address, credentials)
        servers.append(secure)
        print(f"TLS gRPC on {address}, token needed", flush=True)
    for s in servers:
        s.start()
    return servers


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
