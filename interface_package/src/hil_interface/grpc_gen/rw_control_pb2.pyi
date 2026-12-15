import datetime

from google.protobuf import timestamp_pb2 as _timestamp_pb2
from google.protobuf.internal import containers as _containers
from google.protobuf.internal import enum_type_wrapper as _enum_type_wrapper
from google.protobuf import descriptor as _descriptor
from google.protobuf import message as _message
from collections.abc import Iterable as _Iterable, Mapping as _Mapping
from typing import ClassVar as _ClassVar, Optional as _Optional, Union as _Union

DESCRIPTOR: _descriptor.FileDescriptor

class RWState(int, metaclass=_enum_type_wrapper.EnumTypeWrapper):
    __slots__ = ()
    RW_STOP: _ClassVar[RWState]
    RW_HOVER: _ClassVar[RWState]
    RW_MOVETO: _ClassVar[RWState]
    RW_MANUAL: _ClassVar[RWState]

class RWController(int, metaclass=_enum_type_wrapper.EnumTypeWrapper):
    __slots__ = ()
    RW_PD: _ClassVar[RWController]
    RW_LQR: _ClassVar[RWController]
    RW_MPC: _ClassVar[RWController]
    RW_EXMPC: _ClassVar[RWController]
    RW_SDRE: _ClassVar[RWController]
    RW_NMPC: _ClassVar[RWController]

class ExmpcChoice(int, metaclass=_enum_type_wrapper.EnumTypeWrapper):
    __slots__ = ()
    EXMPC_AUTO: _ClassVar[ExmpcChoice]
    EXMPC_SAVED_N3: _ClassVar[ExmpcChoice]
    EXMPC_EXACT_N1: _ClassVar[ExmpcChoice]
RW_STOP: RWState
RW_HOVER: RWState
RW_MOVETO: RWState
RW_MANUAL: RWState
RW_PD: RWController
RW_LQR: RWController
RW_MPC: RWController
RW_EXMPC: RWController
RW_SDRE: RWController
RW_NMPC: RWController
EXMPC_AUTO: ExmpcChoice
EXMPC_SAVED_N3: ExmpcChoice
EXMPC_EXACT_N1: ExmpcChoice

class Header(_message.Message):
    __slots__ = ("stamp", "seq")
    STAMP_FIELD_NUMBER: _ClassVar[int]
    SEQ_FIELD_NUMBER: _ClassVar[int]
    stamp: _timestamp_pb2.Timestamp
    seq: int
    def __init__(self, stamp: _Optional[_Union[datetime.datetime, _timestamp_pb2.Timestamp, _Mapping]] = ..., seq: _Optional[int] = ...) -> None: ...

class RWGoal(_message.Message):
    __slots__ = ("state", "roll", "pitch", "yaw", "torque_motor1", "torque_motor2", "torque_motor3", "torque_motor4", "controller")
    STATE_FIELD_NUMBER: _ClassVar[int]
    ROLL_FIELD_NUMBER: _ClassVar[int]
    PITCH_FIELD_NUMBER: _ClassVar[int]
    YAW_FIELD_NUMBER: _ClassVar[int]
    TORQUE_MOTOR1_FIELD_NUMBER: _ClassVar[int]
    TORQUE_MOTOR2_FIELD_NUMBER: _ClassVar[int]
    TORQUE_MOTOR3_FIELD_NUMBER: _ClassVar[int]
    TORQUE_MOTOR4_FIELD_NUMBER: _ClassVar[int]
    CONTROLLER_FIELD_NUMBER: _ClassVar[int]
    state: RWState
    roll: float
    pitch: float
    yaw: float
    torque_motor1: float
    torque_motor2: float
    torque_motor3: float
    torque_motor4: float
    controller: RWController
    def __init__(self, state: _Optional[_Union[RWState, str]] = ..., roll: _Optional[float] = ..., pitch: _Optional[float] = ..., yaw: _Optional[float] = ..., torque_motor1: _Optional[float] = ..., torque_motor2: _Optional[float] = ..., torque_motor3: _Optional[float] = ..., torque_motor4: _Optional[float] = ..., controller: _Optional[_Union[RWController, str]] = ...) -> None: ...

class RWStatus(_message.Message):
    __slots__ = ("header", "state", "holding", "torque_x", "torque_y", "torque_z", "reason", "goal", "controller", "wheel_torques", "failed", "measured_torque", "solve_time", "solver_overrun", "solver_overruns")
    HEADER_FIELD_NUMBER: _ClassVar[int]
    STATE_FIELD_NUMBER: _ClassVar[int]
    HOLDING_FIELD_NUMBER: _ClassVar[int]
    TORQUE_X_FIELD_NUMBER: _ClassVar[int]
    TORQUE_Y_FIELD_NUMBER: _ClassVar[int]
    TORQUE_Z_FIELD_NUMBER: _ClassVar[int]
    REASON_FIELD_NUMBER: _ClassVar[int]
    GOAL_FIELD_NUMBER: _ClassVar[int]
    CONTROLLER_FIELD_NUMBER: _ClassVar[int]
    WHEEL_TORQUES_FIELD_NUMBER: _ClassVar[int]
    FAILED_FIELD_NUMBER: _ClassVar[int]
    MEASURED_TORQUE_FIELD_NUMBER: _ClassVar[int]
    SOLVE_TIME_FIELD_NUMBER: _ClassVar[int]
    SOLVER_OVERRUN_FIELD_NUMBER: _ClassVar[int]
    SOLVER_OVERRUNS_FIELD_NUMBER: _ClassVar[int]
    header: Header
    state: RWState
    holding: bool
    torque_x: float
    torque_y: float
    torque_z: float
    reason: str
    goal: int
    controller: RWController
    wheel_torques: _containers.RepeatedScalarFieldContainer[float]
    failed: _containers.RepeatedScalarFieldContainer[bool]
    measured_torque: _containers.RepeatedScalarFieldContainer[float]
    solve_time: float
    solver_overrun: bool
    solver_overruns: int
    def __init__(self, header: _Optional[_Union[Header, _Mapping]] = ..., state: _Optional[_Union[RWState, str]] = ..., holding: _Optional[bool] = ..., torque_x: _Optional[float] = ..., torque_y: _Optional[float] = ..., torque_z: _Optional[float] = ..., reason: _Optional[str] = ..., goal: _Optional[int] = ..., controller: _Optional[_Union[RWController, str]] = ..., wheel_torques: _Optional[_Iterable[float]] = ..., failed: _Optional[_Iterable[bool]] = ..., measured_torque: _Optional[_Iterable[float]] = ..., solve_time: _Optional[float] = ..., solver_overrun: _Optional[bool] = ..., solver_overruns: _Optional[int] = ...) -> None: ...

class RWStopRequest(_message.Message):
    __slots__ = ()
    def __init__(self) -> None: ...

class RWStatusRequest(_message.Message):
    __slots__ = ()
    def __init__(self) -> None: ...

class ControllerWeights(_message.Message):
    __slots__ = ("controller", "q", "r", "exmpc_horizon", "exmpc_solution", "exmpc_choice")
    CONTROLLER_FIELD_NUMBER: _ClassVar[int]
    Q_FIELD_NUMBER: _ClassVar[int]
    R_FIELD_NUMBER: _ClassVar[int]
    EXMPC_HORIZON_FIELD_NUMBER: _ClassVar[int]
    EXMPC_SOLUTION_FIELD_NUMBER: _ClassVar[int]
    EXMPC_CHOICE_FIELD_NUMBER: _ClassVar[int]
    controller: RWController
    q: _containers.RepeatedScalarFieldContainer[float]
    r: _containers.RepeatedScalarFieldContainer[float]
    exmpc_horizon: int
    exmpc_solution: str
    exmpc_choice: ExmpcChoice
    def __init__(self, controller: _Optional[_Union[RWController, str]] = ..., q: _Optional[_Iterable[float]] = ..., r: _Optional[_Iterable[float]] = ..., exmpc_horizon: _Optional[int] = ..., exmpc_solution: _Optional[str] = ..., exmpc_choice: _Optional[_Union[ExmpcChoice, str]] = ...) -> None: ...

class WheelFailures(_message.Message):
    __slots__ = ("failed",)
    FAILED_FIELD_NUMBER: _ClassVar[int]
    failed: _containers.RepeatedScalarFieldContainer[bool]
    def __init__(self, failed: _Optional[_Iterable[bool]] = ...) -> None: ...

class SDRESettings(_message.Message):
    __slots__ = ("q", "r", "tau_max")
    Q_FIELD_NUMBER: _ClassVar[int]
    R_FIELD_NUMBER: _ClassVar[int]
    TAU_MAX_FIELD_NUMBER: _ClassVar[int]
    q: _containers.RepeatedScalarFieldContainer[float]
    r: _containers.RepeatedScalarFieldContainer[float]
    tau_max: float
    def __init__(self, q: _Optional[_Iterable[float]] = ..., r: _Optional[_Iterable[float]] = ..., tau_max: _Optional[float] = ...) -> None: ...

class NMPCSettings(_message.Message):
    __slots__ = ("w_q", "q_w", "r", "w_h", "tau_max", "rpm_max", "rate_max", "du_max")
    W_Q_FIELD_NUMBER: _ClassVar[int]
    Q_W_FIELD_NUMBER: _ClassVar[int]
    R_FIELD_NUMBER: _ClassVar[int]
    W_H_FIELD_NUMBER: _ClassVar[int]
    TAU_MAX_FIELD_NUMBER: _ClassVar[int]
    RPM_MAX_FIELD_NUMBER: _ClassVar[int]
    RATE_MAX_FIELD_NUMBER: _ClassVar[int]
    DU_MAX_FIELD_NUMBER: _ClassVar[int]
    w_q: float
    q_w: _containers.RepeatedScalarFieldContainer[float]
    r: _containers.RepeatedScalarFieldContainer[float]
    w_h: float
    tau_max: float
    rpm_max: float
    rate_max: _containers.RepeatedScalarFieldContainer[float]
    du_max: _containers.RepeatedScalarFieldContainer[float]
    def __init__(self, w_q: _Optional[float] = ..., q_w: _Optional[_Iterable[float]] = ..., r: _Optional[_Iterable[float]] = ..., w_h: _Optional[float] = ..., tau_max: _Optional[float] = ..., rpm_max: _Optional[float] = ..., rate_max: _Optional[_Iterable[float]] = ..., du_max: _Optional[_Iterable[float]] = ...) -> None: ...

class MPCLimits(_message.Message):
    __slots__ = ("u_min", "u_max")
    U_MIN_FIELD_NUMBER: _ClassVar[int]
    U_MAX_FIELD_NUMBER: _ClassVar[int]
    u_min: _containers.RepeatedScalarFieldContainer[float]
    u_max: _containers.RepeatedScalarFieldContainer[float]
    def __init__(self, u_min: _Optional[_Iterable[float]] = ..., u_max: _Optional[_Iterable[float]] = ...) -> None: ...

class RWSettings(_message.Message):
    __slots__ = ("gains", "weights", "failed", "sdre", "nmpc", "mpc_limits")
    GAINS_FIELD_NUMBER: _ClassVar[int]
    WEIGHTS_FIELD_NUMBER: _ClassVar[int]
    FAILED_FIELD_NUMBER: _ClassVar[int]
    SDRE_FIELD_NUMBER: _ClassVar[int]
    NMPC_FIELD_NUMBER: _ClassVar[int]
    MPC_LIMITS_FIELD_NUMBER: _ClassVar[int]
    gains: PDGains
    weights: _containers.RepeatedCompositeFieldContainer[ControllerWeights]
    failed: _containers.RepeatedScalarFieldContainer[bool]
    sdre: SDRESettings
    nmpc: NMPCSettings
    mpc_limits: MPCLimits
    def __init__(self, gains: _Optional[_Union[PDGains, _Mapping]] = ..., weights: _Optional[_Iterable[_Union[ControllerWeights, _Mapping]]] = ..., failed: _Optional[_Iterable[bool]] = ..., sdre: _Optional[_Union[SDRESettings, _Mapping]] = ..., nmpc: _Optional[_Union[NMPCSettings, _Mapping]] = ..., mpc_limits: _Optional[_Union[MPCLimits, _Mapping]] = ...) -> None: ...

class LQRWeights(_message.Message):
    __slots__ = ("q_att_x", "q_att_y", "q_att_z", "q_rate_x", "q_rate_y", "q_rate_z", "r", "r_wheels")
    Q_ATT_X_FIELD_NUMBER: _ClassVar[int]
    Q_ATT_Y_FIELD_NUMBER: _ClassVar[int]
    Q_ATT_Z_FIELD_NUMBER: _ClassVar[int]
    Q_RATE_X_FIELD_NUMBER: _ClassVar[int]
    Q_RATE_Y_FIELD_NUMBER: _ClassVar[int]
    Q_RATE_Z_FIELD_NUMBER: _ClassVar[int]
    R_FIELD_NUMBER: _ClassVar[int]
    R_WHEELS_FIELD_NUMBER: _ClassVar[int]
    q_att_x: float
    q_att_y: float
    q_att_z: float
    q_rate_x: float
    q_rate_y: float
    q_rate_z: float
    r: float
    r_wheels: _containers.RepeatedScalarFieldContainer[float]
    def __init__(self, q_att_x: _Optional[float] = ..., q_att_y: _Optional[float] = ..., q_att_z: _Optional[float] = ..., q_rate_x: _Optional[float] = ..., q_rate_y: _Optional[float] = ..., q_rate_z: _Optional[float] = ..., r: _Optional[float] = ..., r_wheels: _Optional[_Iterable[float]] = ...) -> None: ...

class PDGains(_message.Message):
    __slots__ = ("wn_x", "wn_y", "wn_z", "zeta_x", "zeta_y", "zeta_z")
    WN_X_FIELD_NUMBER: _ClassVar[int]
    WN_Y_FIELD_NUMBER: _ClassVar[int]
    WN_Z_FIELD_NUMBER: _ClassVar[int]
    ZETA_X_FIELD_NUMBER: _ClassVar[int]
    ZETA_Y_FIELD_NUMBER: _ClassVar[int]
    ZETA_Z_FIELD_NUMBER: _ClassVar[int]
    wn_x: float
    wn_y: float
    wn_z: float
    zeta_x: float
    zeta_y: float
    zeta_z: float
    def __init__(self, wn_x: _Optional[float] = ..., wn_y: _Optional[float] = ..., wn_z: _Optional[float] = ..., zeta_x: _Optional[float] = ..., zeta_y: _Optional[float] = ..., zeta_z: _Optional[float] = ...) -> None: ...
