"""The UI side of the RW and AMB control nodes, no Qt: one goal stream at a
time and its newest status, which the window reads every refresh."""

import threading
import time

import grpc

from ..grpc_gen import (
    amb_control_pb2,
    amb_control_pb2_grpc,
    rw_control_pb2,
    rw_control_pb2_grpc,
)

COMMAND_TIMEOUT = 2.0  # s for one unary command


class GoalClient:
    """The UI side of a control node (RW or AMB), no Qt: one goal stream at
    a time, its newest status. The window reads snapshot() every refresh.
    """

    NAME = ""  # for the status line
    STOPPED = ""  # what Stop did, for the status line

    def __init__(self, host, stub_class, stop_request):
        """
        Args:
            host (str): address of the control node
            stub_class: its gRPC stub class
            stop_request: its Stop request message
        """
        self.channel = grpc.insecure_channel(host)
        self.stub = stub_class(self.channel)
        self.stop_request = stop_request
        self.lock = threading.Lock()
        self.stream = None  # the goal stream the window follows
        self.status = None  # newest status
        self.arrival = None  # time.monotonic of self.status
        self.error = None  # why the last goal was refused or its stream broke

    def execute(self, goal):
        """Starts goal, it replaces the running one. Returns at once, the
        statuses and a refusal come in snapshot()

        Args:
            goal: the goal message of the node
        """
        # the old stream is not cancelled: the node ends it when the new goal
        # takes over, cancelling it first would stop the wheels in between
        stream = self.stub.Execute(goal)
        with self.lock:
            self.stream, self.error = stream, None
        threading.Thread(target=self._read, args=(stream,), daemon=True).start()

    def _read(self, stream):
        """Reader thread of one goal stream"""
        try:
            for status in stream:
                with self.lock:
                    if stream is self.stream:
                        self.status, self.arrival = status, time.monotonic()
        except grpc.RpcError as error:
            with self.lock:
                if stream is self.stream and error.code() != grpc.StatusCode.CANCELLED:
                    self.error = f"{error.code().name}: {error.details()}"

    def stop(self, raise_on_error=False):
        """Stop command, blocks up to COMMAND_TIMEOUT. If the node does not
        answer, the goal stream is cancelled, which stops it too.

        Args:
            raise_on_error (bool): propagate RPC failures so dependent commands can be refused

        Returns:
            str: what happened, for the status line
        """
        try:
            status = self.stub.Stop(self.stop_request, timeout=COMMAND_TIMEOUT)
        except grpc.RpcError as error:
            self.cancel()
            if raise_on_error:
                raise
            return f"{self.NAME} Stop: {error.code().name}, goal stream cancelled"
        with self.lock:
            self.status, self.arrival = status, time.monotonic()
        return f"{self.NAME} Stop: {self.STOPPED}"

    def snapshot(self):
        """
        Returns:
            tuple: (newest status or None, s since it came or None, error or None)
        """
        with self.lock:
            age = None if self.arrival is None else time.monotonic() - self.arrival
            return self.status, age, self.error

    def cancel(self):
        """Cancels the goal stream, the node stops"""
        with self.lock:
            stream, self.stream = self.stream, None
        if stream is not None:
            stream.cancel()

    def close(self):
        self.cancel()
        self.channel.close()


class RWClient(GoalClient):
    """The UI side of the RW control node"""

    NAME, STOPPED = "RW", "wheel torques 0"

    def __init__(self, host):
        """
        Args:
            host (str): address of the RW control node
        """
        super().__init__(host, rw_control_pb2_grpc.RWControlServiceStub, rw_control_pb2.RWStopRequest())

    def set_gains(self, gains):
        """SetPDGains, blocks up to COMMAND_TIMEOUT

        Args:
            gains (rw_control_pb2.PDGains): the node checks them

        Returns:
            str: what happened, for the status line
        """
        try:
            self.stub.SetPDGains(gains, timeout=COMMAND_TIMEOUT)
        except grpc.RpcError as error:
            return f"PD gains refused, {error.code().name}: {error.details()}"
        return "PD gains set"

    def set_lqr_weights(self, weights):
        """SetLQRWeights, blocks up to COMMAND_TIMEOUT

        Args:
            weights (rw_control_pb2.LQRWeights): the node checks them

        Returns:
            str: what happened, for the status line
        """
        try:
            self.stub.SetLQRWeights(weights, timeout=COMMAND_TIMEOUT)
        except grpc.RpcError as error:
            return f"LQR weights refused, {error.code().name}: {error.details()}"
        return "LQR weights set"


class AMBClient(GoalClient):
    """The UI side of the AMB control node"""

    NAME, STOPPED = "AMB", "masses stopped"

    def __init__(self, host):
        """
        Args:
            host (str): address of the AMB control node
        """
        super().__init__(host, amb_control_pb2_grpc.AMBControlServiceStub, amb_control_pb2.AMBStopRequest())
