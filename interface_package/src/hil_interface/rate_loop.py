import gc
import os
import threading
import time

class RateLoop:
    def __init__(self, hz, callback, name="rate_loop", rt_priority=None, cpu=None):
        """Fixed rate loop, runs callback every 1 / hz s on its own thread,
        like a ROS timer. The next deadline is the last deadline + period, so
        the time spent in callback and the sleep error do not add up (no drift).
        Call start to run it.

        Args:
            hz (float): loop rate (Hz)
            callback (callable): called once per tick with no arguments
            name (str): thread name, shows in logs and htop
            rt_priority (int): SCHED_FIFO priority 1-99 for the loop thread,
                None keeps the normal scheduler. Needs root or CAP_SYS_NICE,
                without it a warning is printed and the loop runs normally
            cpu (int): pin the loop thread to this CPU core, None for any core
        """
        if hz <= 0:
            raise ValueError(f"hz {hz} must be positive")
        self.hz = hz
        self.period_ns = int(1e9 / hz)
        self.callback = callback
        self.rt_priority = rt_priority
        self.cpu = cpu
        self.ticks = 0
        self.overruns = 0  # ticks where callback ran past its deadline
        self.max_late_ns = 0  # worst wake up after the deadline
        self.error = None  # exception that stopped the loop, None if none
        self._stop = threading.Event()
        self._thread = threading.Thread(target=self._run, name=name, daemon=True)

    def start(self):
        """Loop start function, returns right away"""
        self._thread.start()

    def stop(self, timeout=1.0):
        """Loop stop function, waits for the current tick to finish. Safe to call twice

        Args:
            timeout (float): max wait for the thread (s)
        """
        self._stop.set()
        if self._thread.is_alive() and self._thread is not threading.current_thread():
            self._thread.join(timeout)

    def is_running(self):
        """Loop running check function

        Returns:
            bool: True while the loop thread runs
        """
        return self._thread.is_alive()

    def _setup_thread(self):
        """Real-time priority and CPU pin function, runs inside the loop thread
        so only this thread gets them, not gRPC or the driver threads
        """
        if self.cpu is not None:
            os.sched_setaffinity(0, {self.cpu})
        if self.rt_priority is not None:
            try:
                os.sched_setscheduler(0, os.SCHED_FIFO, os.sched_param(self.rt_priority))
            except PermissionError:
                print(
                    f"[{self._thread.name}] no permission for SCHED_FIFO, running "
                    "with the normal scheduler (needs root or CAP_SYS_NICE)"
                )

    def _run(self):
        """Loop thread function. An exception in callback stops the loop and
        is kept in self.error, the owner checks it with is_running
        """
        self._setup_thread()
        gc.freeze()  # objects made at startup are never scanned by the GC again
        next_t = time.perf_counter_ns()
        while not self._stop.is_set():
            try:
                self.callback()
            except Exception as error:
                self.error = error
                print(f"[{self._thread.name}] stopped by {error!r}")
                return
            self.ticks += 1

            next_t += self.period_ns
            remaining = next_t - time.perf_counter_ns()
            if remaining > 0:
                time.sleep(remaining / 1e9)
                late = time.perf_counter_ns() - next_t
                if late > self.max_late_ns:
                    self.max_late_ns = late
            else:
                # overran: run the next tick right away, but skip any whole
                # ticks missed instead of running them back to back
                self.overruns += 1
                next_t += (-remaining // self.period_ns) * self.period_ns
