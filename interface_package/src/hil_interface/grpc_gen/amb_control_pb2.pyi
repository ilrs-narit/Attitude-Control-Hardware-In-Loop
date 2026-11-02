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
AMB_STOP: AMBState
AMB_BALANCE: AMBState

class Header(_message.Message):
    __slots__ = ("stamp", "seq")
    STAMP_FIELD_NUMBER: _ClassVar[int]
    SEQ_FIELD_NUMBER: _ClassVar[int]
    stamp: _timestamp_pb2.Timestamp
    seq: int
    def __init__(self, stamp: _Optional[_Union[datetime.datetime, _timestamp_pb2.Timestamp, _Mapping]] = ..., seq: _Optional[int] = ...) -> None: ...

class AMBGoal(_message.Message):
    __slots__ = ("roll", "pitch")
    ROLL_FIELD_NUMBER: _ClassVar[int]
    PITCH_FIELD_NUMBER: _ClassVar[int]
    roll: float
    pitch: float
    def __init__(self, roll: _Optional[float] = ..., pitch: _Optional[float] = ...) -> None: ...

class AMBStatus(_message.Message):
    __slots__ = ("header", "state", "reason", "goal", "cycle", "tracking", "roll_est", "pitch_est", "targets", "centering")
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
    def __init__(self, header: _Optional[_Union[Header, _Mapping]] = ..., state: _Optional[_Union[AMBState, str]] = ..., reason: _Optional[str] = ..., goal: _Optional[int] = ..., cycle: _Optional[int] = ..., tracking: _Optional[bool] = ..., roll_est: _Optional[float] = ..., pitch_est: _Optional[float] = ..., targets: _Optional[_Iterable[float]] = ..., centering: _Optional[bool] = ...) -> None: ...

class AMBStopRequest(_message.Message):
    __slots__ = ()
    def __init__(self) -> None: ...
