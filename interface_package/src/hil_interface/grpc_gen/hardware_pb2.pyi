import datetime

from google.protobuf import timestamp_pb2 as _timestamp_pb2
from google.protobuf.internal import containers as _containers
from google.protobuf import descriptor as _descriptor
from google.protobuf import message as _message
from collections.abc import Iterable as _Iterable, Mapping as _Mapping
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
    __slots__ = ("header", "roll", "pitch", "yaw", "x_rate", "y_rate", "z_rate", "q_w", "q_x", "q_y", "q_z")
    HEADER_FIELD_NUMBER: _ClassVar[int]
    ROLL_FIELD_NUMBER: _ClassVar[int]
    PITCH_FIELD_NUMBER: _ClassVar[int]
    YAW_FIELD_NUMBER: _ClassVar[int]
    X_RATE_FIELD_NUMBER: _ClassVar[int]
    Y_RATE_FIELD_NUMBER: _ClassVar[int]
    Z_RATE_FIELD_NUMBER: _ClassVar[int]
    Q_W_FIELD_NUMBER: _ClassVar[int]
    Q_X_FIELD_NUMBER: _ClassVar[int]
    Q_Y_FIELD_NUMBER: _ClassVar[int]
    Q_Z_FIELD_NUMBER: _ClassVar[int]
    header: Header
    roll: float
    pitch: float
    yaw: float
    x_rate: float
    y_rate: float
    z_rate: float
    q_w: float
    q_x: float
    q_y: float
    q_z: float
    def __init__(self, header: _Optional[_Union[Header, _Mapping]] = ..., roll: _Optional[float] = ..., pitch: _Optional[float] = ..., yaw: _Optional[float] = ..., x_rate: _Optional[float] = ..., y_rate: _Optional[float] = ..., z_rate: _Optional[float] = ..., q_w: _Optional[float] = ..., q_x: _Optional[float] = ..., q_y: _Optional[float] = ..., q_z: _Optional[float] = ...) -> None: ...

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

class RWMotor(_message.Message):
    __slots__ = ("motor_id", "rpm", "power", "vin", "torque")
    MOTOR_ID_FIELD_NUMBER: _ClassVar[int]
    RPM_FIELD_NUMBER: _ClassVar[int]
    POWER_FIELD_NUMBER: _ClassVar[int]
    VIN_FIELD_NUMBER: _ClassVar[int]
    TORQUE_FIELD_NUMBER: _ClassVar[int]
    motor_id: int
    rpm: float
    power: float
    vin: float
    torque: float
    def __init__(self, motor_id: _Optional[int] = ..., rpm: _Optional[float] = ..., power: _Optional[float] = ..., vin: _Optional[float] = ..., torque: _Optional[float] = ...) -> None: ...

class RWTele(_message.Message):
    __slots__ = ("header", "motors")
    HEADER_FIELD_NUMBER: _ClassVar[int]
    MOTORS_FIELD_NUMBER: _ClassVar[int]
    header: Header
    motors: _containers.RepeatedCompositeFieldContainer[RWMotor]
    def __init__(self, header: _Optional[_Union[Header, _Mapping]] = ..., motors: _Optional[_Iterable[_Union[RWMotor, _Mapping]]] = ...) -> None: ...

class AttitudeSubscribeRequest(_message.Message):
    __slots__ = ()
    def __init__(self) -> None: ...

class MassDistSubscribeRequest(_message.Message):
    __slots__ = ()
    def __init__(self) -> None: ...

class RWTeleSubscribeRequest(_message.Message):
    __slots__ = ()
    def __init__(self) -> None: ...

class MassPositionCommand(_message.Message):
    __slots__ = ("motor_id", "position", "speed", "acc")
    MOTOR_ID_FIELD_NUMBER: _ClassVar[int]
    POSITION_FIELD_NUMBER: _ClassVar[int]
    SPEED_FIELD_NUMBER: _ClassVar[int]
    ACC_FIELD_NUMBER: _ClassVar[int]
    motor_id: int
    position: float
    speed: int
    acc: int
    def __init__(self, motor_id: _Optional[int] = ..., position: _Optional[float] = ..., speed: _Optional[int] = ..., acc: _Optional[int] = ...) -> None: ...

class MassRelativeCommand(_message.Message):
    __slots__ = ("motor_id", "distance", "speed", "acc")
    MOTOR_ID_FIELD_NUMBER: _ClassVar[int]
    DISTANCE_FIELD_NUMBER: _ClassVar[int]
    SPEED_FIELD_NUMBER: _ClassVar[int]
    ACC_FIELD_NUMBER: _ClassVar[int]
    motor_id: int
    distance: float
    speed: int
    acc: int
    def __init__(self, motor_id: _Optional[int] = ..., distance: _Optional[float] = ..., speed: _Optional[int] = ..., acc: _Optional[int] = ...) -> None: ...

class MassGoHomeCommand(_message.Message):
    __slots__ = ()
    def __init__(self) -> None: ...

class MassKeepaliveCommand(_message.Message):
    __slots__ = ()
    def __init__(self) -> None: ...

class MassStopCommand(_message.Message):
    __slots__ = ("motor_id", "acc")
    MOTOR_ID_FIELD_NUMBER: _ClassVar[int]
    ACC_FIELD_NUMBER: _ClassVar[int]
    motor_id: int
    acc: int
    def __init__(self, motor_id: _Optional[int] = ..., acc: _Optional[int] = ...) -> None: ...

class RWTorqueCommand(_message.Message):
    __slots__ = ("torque_motor1", "torque_motor2", "torque_motor3", "torque_motor4")
    TORQUE_MOTOR1_FIELD_NUMBER: _ClassVar[int]
    TORQUE_MOTOR2_FIELD_NUMBER: _ClassVar[int]
    TORQUE_MOTOR3_FIELD_NUMBER: _ClassVar[int]
    TORQUE_MOTOR4_FIELD_NUMBER: _ClassVar[int]
    torque_motor1: float
    torque_motor2: float
    torque_motor3: float
    torque_motor4: float
    def __init__(self, torque_motor1: _Optional[float] = ..., torque_motor2: _Optional[float] = ..., torque_motor3: _Optional[float] = ..., torque_motor4: _Optional[float] = ...) -> None: ...

class RWTorqueReply(_message.Message):
    __slots__ = ("stamp",)
    STAMP_FIELD_NUMBER: _ClassVar[int]
    stamp: _timestamp_pb2.Timestamp
    def __init__(self, stamp: _Optional[_Union[datetime.datetime, _timestamp_pb2.Timestamp, _Mapping]] = ...) -> None: ...

class ZeroYawCommand(_message.Message):
    __slots__ = ()
    def __init__(self) -> None: ...

class ZeroYawReply(_message.Message):
    __slots__ = ("offset",)
    OFFSET_FIELD_NUMBER: _ClassVar[int]
    offset: float
    def __init__(self, offset: _Optional[float] = ...) -> None: ...

class MassCommandReply(_message.Message):
    __slots__ = ("stamp",)
    STAMP_FIELD_NUMBER: _ClassVar[int]
    stamp: _timestamp_pb2.Timestamp
    def __init__(self, stamp: _Optional[_Union[datetime.datetime, _timestamp_pb2.Timestamp, _Mapping]] = ...) -> None: ...
