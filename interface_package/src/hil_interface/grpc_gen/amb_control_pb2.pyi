import datetime

from google.protobuf import timestamp_pb2 as _timestamp_pb2
from google.protobuf.internal import containers as _containers
from google.protobuf.internal import enum_type_wrapper as _enum_type_wrapper
from google.protobuf import descriptor as _descriptor
from google.protobuf import message as _message
from collections.abc import Iterable as _Iterable, Mapping as _Mapping
from typing import ClassVar as _ClassVar, Optional as _Optional, Union as _Union

DESCRIPTOR: _descriptor.FileDescriptor

class AMBState(int, metaclass=_enum_type_wrapper.EnumTypeWrapper):
    __slots__ = ()
    AMB_STOP: _ClassVar[AMBState]
    AMB_BALANCE: _ClassVar[AMBState]

class AMBController(int, metaclass=_enum_type_wrapper.EnumTypeWrapper):
    __slots__ = ()
    AMB_MPC: _ClassVar[AMBController]
    AMB_LQI: _ClassVar[AMBController]

class AMBMode(int, metaclass=_enum_type_wrapper.EnumTypeWrapper):
    __slots__ = ()
    AMB_XY: _ClassVar[AMBMode]
    AMB_Z: _ClassVar[AMBMode]
    AMB_RLS: _ClassVar[AMBMode]
AMB_STOP: AMBState
AMB_BALANCE: AMBState
AMB_MPC: AMBController
AMB_LQI: AMBController
AMB_XY: AMBMode
AMB_Z: AMBMode
AMB_RLS: AMBMode

class Header(_message.Message):
    __slots__ = ("stamp", "seq")
    STAMP_FIELD_NUMBER: _ClassVar[int]
    SEQ_FIELD_NUMBER: _ClassVar[int]
    stamp: _timestamp_pb2.Timestamp
    seq: int
    def __init__(self, stamp: _Optional[_Union[datetime.datetime, _timestamp_pb2.Timestamp, _Mapping]] = ..., seq: _Optional[int] = ...) -> None: ...

class AMBWeights(_message.Message):
    __slots__ = ("q", "r", "du_max", "d_track_tol")
    Q_FIELD_NUMBER: _ClassVar[int]
    R_FIELD_NUMBER: _ClassVar[int]
    DU_MAX_FIELD_NUMBER: _ClassVar[int]
    D_TRACK_TOL_FIELD_NUMBER: _ClassVar[int]
    q: _containers.RepeatedScalarFieldContainer[float]
    r: _containers.RepeatedScalarFieldContainer[float]
    du_max: float
    d_track_tol: float
    def __init__(self, q: _Optional[_Iterable[float]] = ..., r: _Optional[_Iterable[float]] = ..., du_max: _Optional[float] = ..., d_track_tol: _Optional[float] = ...) -> None: ...

class AMBZSettings(_message.Message):
    __slots__ = ("kr", "batch_s", "period_s", "du_max", "d_track_tol")
    KR_FIELD_NUMBER: _ClassVar[int]
    BATCH_S_FIELD_NUMBER: _ClassVar[int]
    PERIOD_S_FIELD_NUMBER: _ClassVar[int]
    DU_MAX_FIELD_NUMBER: _ClassVar[int]
    D_TRACK_TOL_FIELD_NUMBER: _ClassVar[int]
    kr: _containers.RepeatedScalarFieldContainer[float]
    batch_s: float
    period_s: float
    du_max: float
    d_track_tol: float
    def __init__(self, kr: _Optional[_Iterable[float]] = ..., batch_s: _Optional[float] = ..., period_s: _Optional[float] = ..., du_max: _Optional[float] = ..., d_track_tol: _Optional[float] = ...) -> None: ...

class RlsSettings(_message.Message):
    __slots__ = ("rail_axes", "wheel_inertia", "desired_com", "window_s", "min_s", "max_s", "stable_s", "regression_std", "max_condition", "max_prediction_nis", "gain", "max_step", "settle_s", "com_tolerance")
    RAIL_AXES_FIELD_NUMBER: _ClassVar[int]
    WHEEL_INERTIA_FIELD_NUMBER: _ClassVar[int]
    DESIRED_COM_FIELD_NUMBER: _ClassVar[int]
    WINDOW_S_FIELD_NUMBER: _ClassVar[int]
    MIN_S_FIELD_NUMBER: _ClassVar[int]
    MAX_S_FIELD_NUMBER: _ClassVar[int]
    STABLE_S_FIELD_NUMBER: _ClassVar[int]
    REGRESSION_STD_FIELD_NUMBER: _ClassVar[int]
    MAX_CONDITION_FIELD_NUMBER: _ClassVar[int]
    MAX_PREDICTION_NIS_FIELD_NUMBER: _ClassVar[int]
    GAIN_FIELD_NUMBER: _ClassVar[int]
    MAX_STEP_FIELD_NUMBER: _ClassVar[int]
    SETTLE_S_FIELD_NUMBER: _ClassVar[int]
    COM_TOLERANCE_FIELD_NUMBER: _ClassVar[int]
    rail_axes: _containers.RepeatedScalarFieldContainer[float]
    wheel_inertia: _containers.RepeatedScalarFieldContainer[float]
    desired_com: _containers.RepeatedScalarFieldContainer[float]
    window_s: float
    min_s: float
    max_s: float
    stable_s: float
    regression_std: float
    max_condition: float
    max_prediction_nis: float
    gain: float
    max_step: float
    settle_s: float
    com_tolerance: float
    def __init__(self, rail_axes: _Optional[_Iterable[float]] = ..., wheel_inertia: _Optional[_Iterable[float]] = ..., desired_com: _Optional[_Iterable[float]] = ..., window_s: _Optional[float] = ..., min_s: _Optional[float] = ..., max_s: _Optional[float] = ..., stable_s: _Optional[float] = ..., regression_std: _Optional[float] = ..., max_condition: _Optional[float] = ..., max_prediction_nis: _Optional[float] = ..., gain: _Optional[float] = ..., max_step: _Optional[float] = ..., settle_s: _Optional[float] = ..., com_tolerance: _Optional[float] = ...) -> None: ...

class RlsStatus(_message.Message):
    __slots__ = ("phase", "detail", "rank", "windows", "adjustments", "com_std", "inertia")
    PHASE_FIELD_NUMBER: _ClassVar[int]
    DETAIL_FIELD_NUMBER: _ClassVar[int]
    RANK_FIELD_NUMBER: _ClassVar[int]
    WINDOWS_FIELD_NUMBER: _ClassVar[int]
    ADJUSTMENTS_FIELD_NUMBER: _ClassVar[int]
    COM_STD_FIELD_NUMBER: _ClassVar[int]
    INERTIA_FIELD_NUMBER: _ClassVar[int]
    phase: str
    detail: str
    rank: int
    windows: int
    adjustments: int
    com_std: _containers.RepeatedScalarFieldContainer[float]
    inertia: _containers.RepeatedScalarFieldContainer[float]
    def __init__(self, phase: _Optional[str] = ..., detail: _Optional[str] = ..., rank: _Optional[int] = ..., windows: _Optional[int] = ..., adjustments: _Optional[int] = ..., com_std: _Optional[_Iterable[float]] = ..., inertia: _Optional[_Iterable[float]] = ...) -> None: ...

class AMBGoal(_message.Message):
    __slots__ = ("roll", "pitch", "controller", "post_balance", "weights", "mode", "acc", "z", "rls")
    ROLL_FIELD_NUMBER: _ClassVar[int]
    PITCH_FIELD_NUMBER: _ClassVar[int]
    CONTROLLER_FIELD_NUMBER: _ClassVar[int]
    POST_BALANCE_FIELD_NUMBER: _ClassVar[int]
    WEIGHTS_FIELD_NUMBER: _ClassVar[int]
    MODE_FIELD_NUMBER: _ClassVar[int]
    ACC_FIELD_NUMBER: _ClassVar[int]
    Z_FIELD_NUMBER: _ClassVar[int]
    RLS_FIELD_NUMBER: _ClassVar[int]
    roll: float
    pitch: float
    controller: AMBController
    post_balance: bool
    weights: AMBWeights
    mode: AMBMode
    acc: int
    z: AMBZSettings
    rls: RlsSettings
    def __init__(self, roll: _Optional[float] = ..., pitch: _Optional[float] = ..., controller: _Optional[_Union[AMBController, str]] = ..., post_balance: _Optional[bool] = ..., weights: _Optional[_Union[AMBWeights, _Mapping]] = ..., mode: _Optional[_Union[AMBMode, str]] = ..., acc: _Optional[int] = ..., z: _Optional[_Union[AMBZSettings, _Mapping]] = ..., rls: _Optional[_Union[RlsSettings, _Mapping]] = ...) -> None: ...

class AMBStatus(_message.Message):
    __slots__ = ("header", "state", "reason", "goal", "cycle", "tracking", "roll_est", "pitch_est", "targets", "centering", "busy", "controller", "zeroing", "homing", "mode", "com_est", "com_identified", "acc", "com_nominal", "z_batch_s", "z_samples", "z_rank", "z_condition", "z_tilt_span", "z_note", "z_result", "z_batch_target_s", "z_period_s", "z_kr", "rls")
    HEADER_FIELD_NUMBER: _ClassVar[int]
    STATE_FIELD_NUMBER: _ClassVar[int]
    REASON_FIELD_NUMBER: _ClassVar[int]
    GOAL_FIELD_NUMBER: _ClassVar[int]
    CYCLE_FIELD_NUMBER: _ClassVar[int]
    TRACKING_FIELD_NUMBER: _ClassVar[int]
    ROLL_EST_FIELD_NUMBER: _ClassVar[int]
    PITCH_EST_FIELD_NUMBER: _ClassVar[int]
    TARGETS_FIELD_NUMBER: _ClassVar[int]
    CENTERING_FIELD_NUMBER: _ClassVar[int]
    BUSY_FIELD_NUMBER: _ClassVar[int]
    CONTROLLER_FIELD_NUMBER: _ClassVar[int]
    ZEROING_FIELD_NUMBER: _ClassVar[int]
    HOMING_FIELD_NUMBER: _ClassVar[int]
    MODE_FIELD_NUMBER: _ClassVar[int]
    COM_EST_FIELD_NUMBER: _ClassVar[int]
    COM_IDENTIFIED_FIELD_NUMBER: _ClassVar[int]
    ACC_FIELD_NUMBER: _ClassVar[int]
    COM_NOMINAL_FIELD_NUMBER: _ClassVar[int]
    Z_BATCH_S_FIELD_NUMBER: _ClassVar[int]
    Z_SAMPLES_FIELD_NUMBER: _ClassVar[int]
    Z_RANK_FIELD_NUMBER: _ClassVar[int]
    Z_CONDITION_FIELD_NUMBER: _ClassVar[int]
    Z_TILT_SPAN_FIELD_NUMBER: _ClassVar[int]
    Z_NOTE_FIELD_NUMBER: _ClassVar[int]
    Z_RESULT_FIELD_NUMBER: _ClassVar[int]
    Z_BATCH_TARGET_S_FIELD_NUMBER: _ClassVar[int]
    Z_PERIOD_S_FIELD_NUMBER: _ClassVar[int]
    Z_KR_FIELD_NUMBER: _ClassVar[int]
    RLS_FIELD_NUMBER: _ClassVar[int]
    header: Header
    state: AMBState
    reason: str
    goal: int
    cycle: int
    tracking: bool
    roll_est: float
    pitch_est: float
    targets: _containers.RepeatedScalarFieldContainer[float]
    centering: bool
    busy: _containers.RepeatedScalarFieldContainer[int]
    controller: AMBController
    zeroing: bool
    homing: bool
    mode: AMBMode
    com_est: _containers.RepeatedScalarFieldContainer[float]
    com_identified: bool
    acc: int
    com_nominal: _containers.RepeatedScalarFieldContainer[float]
    z_batch_s: float
    z_samples: int
    z_rank: int
    z_condition: float
    z_tilt_span: _containers.RepeatedScalarFieldContainer[float]
    z_note: str
    z_result: str
    z_batch_target_s: float
    z_period_s: float
    z_kr: _containers.RepeatedScalarFieldContainer[float]
    rls: RlsStatus
    def __init__(self, header: _Optional[_Union[Header, _Mapping]] = ..., state: _Optional[_Union[AMBState, str]] = ..., reason: _Optional[str] = ..., goal: _Optional[int] = ..., cycle: _Optional[int] = ..., tracking: _Optional[bool] = ..., roll_est: _Optional[float] = ..., pitch_est: _Optional[float] = ..., targets: _Optional[_Iterable[float]] = ..., centering: _Optional[bool] = ..., busy: _Optional[_Iterable[int]] = ..., controller: _Optional[_Union[AMBController, str]] = ..., zeroing: _Optional[bool] = ..., homing: _Optional[bool] = ..., mode: _Optional[_Union[AMBMode, str]] = ..., com_est: _Optional[_Iterable[float]] = ..., com_identified: _Optional[bool] = ..., acc: _Optional[int] = ..., com_nominal: _Optional[_Iterable[float]] = ..., z_batch_s: _Optional[float] = ..., z_samples: _Optional[int] = ..., z_rank: _Optional[int] = ..., z_condition: _Optional[float] = ..., z_tilt_span: _Optional[_Iterable[float]] = ..., z_note: _Optional[str] = ..., z_result: _Optional[str] = ..., z_batch_target_s: _Optional[float] = ..., z_period_s: _Optional[float] = ..., z_kr: _Optional[_Iterable[float]] = ..., rls: _Optional[_Union[RlsStatus, _Mapping]] = ...) -> None: ...

class AMBStopRequest(_message.Message):
    __slots__ = ()
    def __init__(self) -> None: ...

class AMBZeroRequest(_message.Message):
    __slots__ = ()
    def __init__(self) -> None: ...

class AMBHomeRequest(_message.Message):
    __slots__ = ()
    def __init__(self) -> None: ...

class AMBStatusRequest(_message.Message):
    __slots__ = ()
    def __init__(self) -> None: ...
