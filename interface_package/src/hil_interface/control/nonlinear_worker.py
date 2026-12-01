"""Runs SDRE or NMPC in its own process, started by nodes/rw_control.py.

CasADi and IPOPT are not safe in a thread of the multithreaded control node: a
solve can crash the whole process. Here a solver crash only ends this process,
the node sees that and stops the wheels. Imports no gRPC and starts quickly.

Over the pipe, one reply per request:
    first message to the node   ("ready", wheel inertia) or ("error", text)
    request                     ("solve", settings or None, new goal, q_c, w_c, q_d, h)
    reply                       ("ok", torques), ("not_converged",) or ("error", text)
    None or a closed pipe       ends the process
"""

import math
import signal

import numpy as np
import quaternion

SDRE, NMPC = "sdre", "nmpc"


def apply_settings(control, kind, s):
    """Puts plain settings into a NonLinearReactionWheelControl

    Args:
        control (NonLinearReactionWheelControl): the controller
        kind (str): SDRE or NMPC
        s (dict): the fields of SDRESettings or NMPCSettings, already checked
    """
    if kind == SDRE:
        control.SDRE_Gain_setter(s["q"], s["r"])
        control.NMPC_Constraint_setter(tau_max=s["tau_max"])
        return
    control.nmpc_w_q, control.nmpc_w_h = s["w_q"], s["w_h"]
    control.nmpc_Q_w, control.nmpc_R = np.array(s["q_w"], float), np.array(s["r"], float)
    off = lambda values: [v if v > 0 else np.inf for v in values]  # 0 on the wire: limit off
    control.NMPC_Constraint_setter(tau_max=s["tau_max"], omega_max=s["rpm_max"] * 2 * math.pi / 60,
                                   w_max=off(s["rate_max"]), du_max=off(s["du_max"]))


def _solve(control, kind, q_c, w_c, q_d, h):
    step = control.SDRE_controller if kind == SDRE else control.NMPC_controller
    return np.asarray(step(q_c, w_c, q_d, [0.0] * 3, h), float)


def run(conn, kind, settings, period, tau_max):
    """The process: sets up, answers solve requests until the node goes away

    Args:
        conn (multiprocessing.connection.Connection): pipe to the node
        kind (str): SDRE or NMPC
        settings (dict): see apply_settings
        period (float): s, the control period
        tau_max (float): Nm, the rig torque limit
    """
    signal.signal(signal.SIGINT, signal.SIG_IGN)  # Ctrl+C goes to the node, which closes the pipe
    try:
        from .non_linear_reaction_wheel import NonLinearReactionWheelControl
    except ImportError as error:
        conn.send(("error", f"SDRE and NMPC need casadi on the rig: {error}"))
        return
    try:
        control = NonLinearReactionWheelControl(tau_max=tau_max, Ts=period)
        apply_settings(control, kind, settings)
        _solve(control, kind, quaternion.one, [0.0] * 3, quaternion.one, np.zeros(4))
        if kind == NMPC and not control.nmpc_ok:
            raise ValueError("NMPC did not converge at rest")
    except Exception as error:  # control and CasADi raise their own error types
        conn.send(("error", f"controller setup failed: {error}"))
        return
    conn.send(("ready", control._Jw))

    while True:
        try:
            request = conn.recv()
        except (EOFError, OSError):
            return
        if request is None:
            return
        _, new_settings, new_goal, q_c, w_c, q_d, h = request
        try:
            if new_settings is not None:
                apply_settings(control, kind, new_settings)
            if new_goal:
                control.NMPC_reset()
            u = _solve(control, kind, quaternion.quaternion(*q_c), w_c, quaternion.quaternion(*q_d), h)
            converged = np.all(np.isfinite(u)) and (kind == SDRE or control.nmpc_ok)
            reply = ("ok", u) if converged else ("not_converged",)
        except Exception as error:
            reply = ("error", f"solver failed: {error}")
        try:
            conn.send(reply)
        except (BrokenPipeError, OSError):
            return
