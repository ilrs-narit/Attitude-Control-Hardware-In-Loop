import datetime

from google.protobuf import timestamp_pb2 as _timestamp_pb2
from google.protobuf import descriptor as _descriptor
from google.protobuf import message as _message
from collections.abc import Mapping as _Mapping
from typing import ClassVar as _ClassVar, Optional as _Optional, Union as _Union

DESCRIPTOR: _descriptor.FileDescriptor

class Header(_message.Message):
    __slots__ = ("stamp", "seq")
    STAMP_FIELD_NUMBER: _ClassVar[int]
    SEQ_FIELD_NUMBER: _ClassVar[int]
    stamp: _timestamp_pb2.Timestamp
    seq: int
    def __init__(self, stamp: _Optional[_Union[datetime.datetime, _timestamp_pb2.Timestamp, _Mapping]] = ..., seq: _Optional[int] = ...) -> None: ...

class Attitude(_message.Message):
    __slots__ = ("header", "roll", "pitch", "yaw", "x_rate", "y_rate", "z_rate")
    HEADER_FIELD_NUMBER: _ClassVar[int]
    ROLL_FIELD_NUMBER: _ClassVar[int]
    PITCH_FIELD_NUMBER: _ClassVar[int]
    YAW_FIELD_NUMBER: _ClassVar[int]
    X_RATE_FIELD_NUMBER: _ClassVar[int]
    Y_RATE_FIELD_NUMBER: _ClassVar[int]
    Z_RATE_FIELD_NUMBER: _ClassVar[int]
    header: Header
    roll: float
    pitch: float
    yaw: float
    x_rate: float
    y_rate: float
    z_rate: float
    def __init__(self, header: _Optional[_Union[Header, _Mapping]] = ..., roll: _Optional[float] = ..., pitch: _Optional[float] = ..., yaw: _Optional[float] = ..., x_rate: _Optional[float] = ..., y_rate: _Optional[float] = ..., z_rate: _Optional[float] = ...) -> None: ...

class MassDistance(_message.Message):
    __slots__ = ("header", "dist_one", "dist_two", "dist_three", "dist_four")
    HEADER_FIELD_NUMBER: _ClassVar[int]
    DIST_ONE_FIELD_NUMBER: _ClassVar[int]
    DIST_TWO_FIELD_NUMBER: _ClassVar[int]
    DIST_THREE_FIELD_NUMBER: _ClassVar[int]
    DIST_FOUR_FIELD_NUMBER: _ClassVar[int]
    header: Header
    dist_one: float
    dist_two: float
    dist_three: float
    dist_four: float
    def __init__(self, header: _Optional[_Union[Header, _Mapping]] = ..., dist_one: _Optional[float] = ..., dist_two: _Optional[float] = ..., dist_three: _Optional[float] = ..., dist_four: _Optional[float] = ...) -> None: ...

class AttitudeSubscribeRequest(_message.Message):
    __slots__ = ()
    def __init__(self) -> None: ...

class MassDistSubscribeRequest(_message.Message):
    __slots__ = ()
    def __init__(self) -> None: ...
