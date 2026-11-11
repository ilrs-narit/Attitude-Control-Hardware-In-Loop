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
AMB_STOP: AMBState
AMB_BALANCE: AMBState
AMB_MPC: AMBController
AMB_LQI: AMBController
AMB_XY: AMBMode
AMB_Z: AMBMode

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

class AMBGoal(_message.Message):
    __slots__ = ("roll", "pitch", "controller", "post_balance", "weights", "mode", "acc", "z")
    ROLL_FIELD_NUMBER: _ClassVar[int]
    PITCH_FIELD_NUMBER: _ClassVar[int]
    CONTROLLER_FIELD_NUMBER: _ClassVar[int]
    POST_BALANCE_FIELD_NUMBER: _ClassVar[int]
    WEIGHTS_FIELD_NUMBER: _ClassVar[int]
    MODE_FIELD_NUMBER: _ClassVar[int]
    ACC_FIELD_NUMBER: _ClassVar[int]
    Z_FIELD_NUMBER: _ClassVar[int]
    roll: float
    pitch: float
    controller: AMBController
    post_balance: bool
    weights: AMBWeights
    mode: AMBMode
    acc: int
    z: AMBZSettings
    def __init__(self, roll: _Optional[float] = ..., pitch: _Optional[float] = ..., controller: _Optional[_Union[AMBController, str]] = ..., post_balance: _Optional[bool] = ..., weights: _Optional[_Union[AMBWeights, _Mapping]] = ..., mode: _Optional[_Union[AMBMode, str]] = ..., acc: _Optional[int] = ..., z: _Optional[_Union[AMBZSettings, _Mapping]] = ...) -> None: ...

class AMBStatus(_message.Message):
    __slots__ = ("header", "state", "reason", "goal", "cycle", "tracking", "roll_est", "pitch_est", "targets", "centering", "busy", "controller", "zeroing", "homing", "mode", "com_est", "com_identified", "acc", "com_nominal", "z_batch_s", "z_samples", "z_rank", "z_condition", "z_tilt_span", "z_note", "z_result", "z_batch_target_s", "z_period_s", "z_kr")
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
    def __init__(self, header: _Optional[_Union[Header, _Mapping]] = ..., state: _Optional[_Union[AMBState, str]] = ..., reason: _Optional[str] = ..., goal: _Optional[int] = ..., cycle: _Optional[int] = ..., tracking: _Optional[bool] = ..., roll_est: _Optional[float] = ..., pitch_est: _Optional[float] = ..., targets: _Optional[_Iterable[float]] = ..., centering: _Optional[bool] = ..., busy: _Optional[_Iterable[int]] = ..., controller: _Optional[_Union[AMBController, str]] = ..., zeroing: _Optional[bool] = ..., homing: _Optional[bool] = ..., mode: _Optional[_Union[AMBMode, str]] = ..., com_est: _Optional[_Iterable[float]] = ..., com_identified: _Optional[bool] = ..., acc: _Optional[int] = ..., com_nominal: _Optional[_Iterable[float]] = ..., z_batch_s: _Optional[float] = ..., z_samples: _Optional[int] = ..., z_rank: _Optional[int] = ..., z_condition: _Optional[float] = ..., z_tilt_span: _Optional[_Iterable[float]] = ..., z_note: _Optional[str] = ..., z_result: _Optional[str] = ..., z_batch_target_s: _Optional[float] = ..., z_period_s: _Optional[float] = ..., z_kr: _Optional[_Iterable[float]] = ...) -> None: ...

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
