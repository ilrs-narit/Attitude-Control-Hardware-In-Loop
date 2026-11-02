import datetime

from google.protobuf import timestamp_pb2 as _timestamp_pb2
from google.protobuf.internal import enum_type_wrapper as _enum_type_wrapper
from google.protobuf import descriptor as _descriptor
from google.protobuf import message as _message
from collections.abc import Mapping as _Mapping
from typing import ClassVar as _ClassVar, Optional as _Optional, Union as _Union

DESCRIPTOR: _descriptor.FileDescriptor

class RWState(int, metaclass=_enum_type_wrapper.EnumTypeWrapper):
    __slots__ = ()
    RW_STOP: _ClassVar[RWState]
    RW_HOVER: _ClassVar[RWState]
    RW_MOVETO: _ClassVar[RWState]
    RW_MANUAL: _ClassVar[RWState]
RW_STOP: RWState
RW_HOVER: RWState
RW_MOVETO: RWState
RW_MANUAL: RWState

class Header(_message.Message):
    __slots__ = ("stamp", "seq")
    STAMP_FIELD_NUMBER: _ClassVar[int]
    SEQ_FIELD_NUMBER: _ClassVar[int]
    stamp: _timestamp_pb2.Timestamp
    seq: int
    def __init__(self, stamp: _Optional[_Union[datetime.datetime, _timestamp_pb2.Timestamp, _Mapping]] = ..., seq: _Optional[int] = ...) -> None: ...

class RWGoal(_message.Message):
    __slots__ = ("state", "roll", "pitch", "yaw", "torque_motor1", "torque_motor2", "torque_motor3", "torque_motor4")
    STATE_FIELD_NUMBER: _ClassVar[int]
    ROLL_FIELD_NUMBER: _ClassVar[int]
    PITCH_FIELD_NUMBER: _ClassVar[int]
    YAW_FIELD_NUMBER: _ClassVar[int]
    TORQUE_MOTOR1_FIELD_NUMBER: _ClassVar[int]
    TORQUE_MOTOR2_FIELD_NUMBER: _ClassVar[int]
    TORQUE_MOTOR3_FIELD_NUMBER: _ClassVar[int]
    TORQUE_MOTOR4_FIELD_NUMBER: _ClassVar[int]
    state: RWState
    roll: float
    pitch: float
    yaw: float
    torque_motor1: float
    torque_motor2: float
    torque_motor3: float
    torque_motor4: float
    def __init__(self, state: _Optional[_Union[RWState, str]] = ..., roll: _Optional[float] = ..., pitch: _Optional[float] = ..., yaw: _Optional[float] = ..., torque_motor1: _Optional[float] = ..., torque_motor2: _Optional[float] = ..., torque_motor3: _Optional[float] = ..., torque_motor4: _Optional[float] = ...) -> None: ...

class RWStatus(_message.Message):
    __slots__ = ("header", "state", "holding", "torque_x", "torque_y", "torque_z", "reason", "goal")
    HEADER_FIELD_NUMBER: _ClassVar[int]
    STATE_FIELD_NUMBER: _ClassVar[int]
    HOLDING_FIELD_NUMBER: _ClassVar[int]
    TORQUE_X_FIELD_NUMBER: _ClassVar[int]
    TORQUE_Y_FIELD_NUMBER: _ClassVar[int]
    TORQUE_Z_FIELD_NUMBER: _ClassVar[int]
    REASON_FIELD_NUMBER: _ClassVar[int]
    GOAL_FIELD_NUMBER: _ClassVar[int]
    header: Header
    state: RWState
    holding: bool
    torque_x: float
    torque_y: float
    torque_z: float
    reason: str
    goal: int
    def __init__(self, header: _Optional[_Union[Header, _Mapping]] = ..., state: _Optional[_Union[RWState, str]] = ..., holding: _Optional[bool] = ..., torque_x: _Optional[float] = ..., torque_y: _Optional[float] = ..., torque_z: _Optional[float] = ..., reason: _Optional[str] = ..., goal: _Optional[int] = ...) -> None: ...

class RWStopRequest(_message.Message):
    __slots__ = ()
    def __init__(self) -> None: ...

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
