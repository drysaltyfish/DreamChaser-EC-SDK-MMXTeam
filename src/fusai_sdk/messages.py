"""Payload encoders, decoders, and small value objects.

The frame layer is in fusai_sdk.framing; this module owns the bytes inside a
frame.  All multi-byte integers are little-endian, matching the STM32
implementation.

Protocol 2.1 has two status frames: GIMBAL_STATUS is sent on the Raspberry Pi
link and CHASSIS_STATUS on the Bluetooth link.  Both carry the health flags of
both links, so either client can observe the other endpoint.  Protocol 2.2
adds ARM_STATUS on the Bluetooth link; unlike the other status frames it is
sent only in response to GET_ARM_POSITIONS, never periodically.
"""

from __future__ import annotations

import struct
from dataclasses import dataclass
from typing import Any, Sequence, Tuple, Union

from .constants import (
    AckFlags,
    AckMotionFlags,
    ARM_JOINT_COUNT,
    ArmState,
    Command,
    CoordType,
    CustomMessageFlag,
    GimbalState,
    LineTrackAction,
    MAX_CUSTOM_MESSAGE_LEN,
    MAX_DATA_LEN,
    MAX_STREAM_POINTS,
    MOTOR_COUNT,
    Mode,
    MotionState,
    Owner,
    PUZZLE_FORMAT_VERSION,
    PUZZLE_HEIGHT,
    PUZZLE_POINTS_MAX,
    PUZZLE_WIDTH,
    ReadyFlags,
    StatusFlags,
)
from .exceptions import ProtocolError
from .framing import Frame


@dataclass(frozen=True)
class Ack:
    command: int
    seq: int
    flags: int

    @property
    def accepted(self) -> bool:
        return bool(self.flags & AckFlags.ACCEPTED)

    @property
    def rejected(self) -> bool:
        return bool(self.flags & AckFlags.REJECTED)

    @property
    def at_target(self) -> bool:
        return bool(self.flags & AckFlags.AT_TARGET)

    @property
    def clamped(self) -> bool:
        return bool(self.flags & AckFlags.CLAMPED)


@dataclass(frozen=True)
class AckMotion:
    seq: int
    motion_state: int
    flags: int

    @property
    def accepted(self) -> bool:
        return bool(self.flags & AckMotionFlags.ACCEPTED)

    @property
    def clamped(self) -> bool:
        return bool(self.flags & AckMotionFlags.CLAMPED)

    @property
    def stopped(self) -> bool:
        return bool(self.flags & AckMotionFlags.STOPPED)

    @property
    def busy_rejected(self) -> bool:
        return self.motion_state == int(MotionState.BUSY_REJECT)


@dataclass(frozen=True)
class NackBusy:
    command: int
    seq: int
    owner: int


@dataclass(frozen=True)
class NackSeqLost:
    command: int
    expected_seq: int


@dataclass(frozen=True)
class ErrorEvent:
    code: int
    detail: int


class _StatusMixin:
    """Properties shared by GIMBAL_STATUS, CHASSIS_STATUS and ARM_STATUS.

    Fields are declared by the frozen dataclasses below; this mixin only adds
    flag and enum-name helpers so every status object behaves consistently.
    """

    owner: int
    error_count: int
    flags: int

    @property
    def emergency(self) -> bool:
        return bool(self.flags & StatusFlags.EMERGENCY)

    @property
    def pi_heartbeat_ok(self) -> bool:
        return bool(self.flags & StatusFlags.PI_HEARTBEAT_OK)

    @property
    def bt_heartbeat_ok(self) -> bool:
        return bool(self.flags & StatusFlags.BT_HEARTBEAT_OK)

    @property
    def chassis_stopped(self) -> bool:
        return bool(self.flags & StatusFlags.CHASSIS_STOPPED)

    @property
    def pi_link_lost(self) -> bool:
        return bool(self.flags & StatusFlags.PI_LINK_LOST)

    @property
    def bt_link_lost(self) -> bool:
        return bool(self.flags & StatusFlags.BT_LINK_LOST)

    @property
    def owner_name(self) -> str:
        return _enum_label(Owner, self.owner)


@dataclass(frozen=True)
class GimbalStatus(_StatusMixin):
    """GIMBAL_STATUS (0x81), sent only on the Raspberry Pi link."""

    gimbal_state: int
    owner: int
    pan: int
    tilt: int
    error_count: int
    flags: int

    @property
    def heartbeat_ok(self) -> bool:
        return self.pi_heartbeat_ok

    @property
    def link_lost(self) -> bool:
        return self.pi_link_lost

    @property
    def gimbal_state_name(self) -> str:
        return _enum_label(GimbalState, self.gimbal_state)


@dataclass(frozen=True)
class ChassisStatus(_StatusMixin):
    """CHASSIS_STATUS (0x88), sent only on the Bluetooth link."""

    motion_state: int
    owner: int
    velocity_x: int
    velocity_y: int
    omega: int
    error_count: int
    flags: int

    @property
    def heartbeat_ok(self) -> bool:
        return self.bt_heartbeat_ok

    @property
    def link_lost(self) -> bool:
        return self.bt_link_lost

    @property
    def motion_state_name(self) -> str:
        return _enum_label(MotionState, self.motion_state)

    @property
    def moving(self) -> bool:
        return self.motion_state == int(MotionState.MOVING)


@dataclass(frozen=True)
class ArmStatus(_StatusMixin):
    """ARM_STATUS (0x89), sent only on the Bluetooth link on GET.

    There is no periodic arm telemetry: one ARM_STATUS answers one
    GET_ARM_POSITIONS.  ``not_commanded`` is set until the first
    SET_ARM_ANGLES is accepted after power-on, so the reported angles are the
    model's reset value rather than a reached position.
    """

    arm_state: int
    owner: int
    yaw: int
    joint1: int
    joint2: int
    joint3: int
    gripper: int
    error_count: int
    flags: int

    @property
    def heartbeat_ok(self) -> bool:
        return self.bt_heartbeat_ok

    @property
    def link_lost(self) -> bool:
        return self.bt_link_lost

    @property
    def arm_state_name(self) -> str:
        return _enum_label(ArmState, self.arm_state)

    @property
    def not_commanded(self) -> bool:
        return bool(self.flags & StatusFlags.ARM_NOT_COMMANDED)


LinkStatus = Union[GimbalStatus, ChassisStatus]


@dataclass(frozen=True)
class Ready:
    version_major: int
    version_minor: int
    flags: int

    @property
    def version(self) -> Tuple[int, int]:
        return (self.version_major, self.version_minor)

    @property
    def has_gimbal(self) -> bool:
        return bool(self.flags & ReadyFlags.HAS_GIMBAL)

    @property
    def has_chassis(self) -> bool:
        return bool(self.flags & ReadyFlags.HAS_CHASSIS)

    @property
    def has_motor_telemetry(self) -> bool:
        return bool(self.flags & ReadyFlags.HAS_MOTOR_TELEMETRY)

    @property
    def has_arm(self) -> bool:
        return bool(self.flags & ReadyFlags.HAS_ARM)


@dataclass(frozen=True)
class CustomMessage:
    """CUSTOM_MESSAGE (0x06): one flag byte plus an opaque body.

    ``flag`` is an application value (see CustomMessageFlag). ``text`` decodes
    the body as UTF-8 for LOG display; invalid sequences become U+FFFD.
    """

    flag: int
    data: bytes

    @property
    def text(self) -> str:
        return self.data.decode("utf-8", errors="replace")

    def __str__(self) -> str:
        return self.text


@dataclass(frozen=True)
class PuzzlePoint:
    """Pixel coordinate in the 640x380 maze image."""

    x: int
    y: int

    def __post_init__(self) -> None:
        if not 0 <= self.x < PUZZLE_WIDTH:
            raise ValueError("x must be in 0..%d" % (PUZZLE_WIDTH - 1))
        if not 0 <= self.y < PUZZLE_HEIGHT:
            raise ValueError("y must be in 0..%d" % (PUZZLE_HEIGHT - 1))


@dataclass(frozen=True)
class PuzzleDetail:
    """Maze outline, start/end and ordered path points."""

    box: Tuple[PuzzlePoint, ...]
    start: PuzzlePoint
    end: PuzzlePoint
    path: Tuple[PuzzlePoint, ...] = ()

    def __post_init__(self) -> None:
        if len(self.box) != 4:
            raise ValueError("box must contain exactly 4 points")
        if len(self.path) > PUZZLE_POINTS_MAX:
            raise ValueError(
                "path must contain at most %d points" % PUZZLE_POINTS_MAX
            )


@dataclass(frozen=True)
class MotorStatus:
    """Real-time wheel speeds in A/B/C/D order.

    present_mask bit n is set when wheel n has a valid feedback source.
    A missing wheel reports 0 RPM and must be shown as a placeholder by the UI.
    """

    present_mask: int
    rpm: Tuple[int, int, int, int]

    def present(self, index: int) -> bool:
        if not 0 <= index < MOTOR_COUNT:
            raise IndexError("motor index must be 0..%d" % (MOTOR_COUNT - 1))
        return bool(self.present_mask & (1 << index))


Inbound = Union[
    Ack,
    AckMotion,
    NackBusy,
    NackSeqLost,
    ErrorEvent,
    GimbalStatus,
    ChassisStatus,
    ArmStatus,
    Ready,
    MotorStatus,
    CustomMessage,
    Frame,
]


def _enum_label(enum_type: Any, value: int) -> str:
    try:
        return enum_type(value).name
    except ValueError:
        return str(value)


def _u8(value: int, name: str) -> int:
    if not isinstance(value, int) or not 0 <= value <= 0xFF:
        raise ValueError("%s must be an integer in 0..255" % name)
    return value


def _i16(value: int, name: str) -> int:
    if not isinstance(value, int) or not -0x8000 <= value <= 0x7FFF:
        raise ValueError("%s must be an int16" % name)
    return value


def _require_len(data: bytes, expected: int, command: str) -> None:
    if len(data) != expected:
        raise ProtocolError(
            "%s payload must be %d bytes, got %d" % (command, expected, len(data))
        )


def encode_set_target(seq: int, pan: int, tilt: int) -> bytes:
    return struct.pack(
        "<BBhh",
        _u8(seq, "seq"),
        int(CoordType.GIMBAL_ANGLE),
        _i16(pan, "pan"),
        _i16(tilt, "tilt"),
    )


def encode_set_delta(seq: int, dpan: int, dtilt: int) -> bytes:
    return struct.pack("<Bhh", _u8(seq, "seq"), _i16(dpan, "dpan"), _i16(dtilt, "dtilt"))


def encode_set_velocity(seq: int, vx: int, vy: int, omega: int) -> bytes:
    return struct.pack(
        "<Bhhh",
        _u8(seq, "seq"),
        _i16(vx, "vx"),
        _i16(vy, "vy"),
        _i16(omega, "omega"),
    )


def encode_set_mode(mode: int) -> bytes:
    value = int(mode)
    if value not in (
        int(Mode.RELEASE),
        int(Mode.TRACK_GIMBAL),
        int(Mode.EMERGENCY_STOP),
        int(Mode.ARM),
    ):
        raise ValueError("mode must be 0, 1, 3, or 4 in protocol v2.2")
    return struct.pack("<B", value)


def encode_set_target_stream(seq: int, points: Sequence[Tuple[int, int]]) -> bytes:
    point_list = list(points)
    if not 1 <= len(point_list) <= MAX_STREAM_POINTS:
        raise ValueError("stream must contain 1..%d points" % MAX_STREAM_POINTS)

    data = bytearray(
        struct.pack(
            "<BBB",
            _u8(seq, "seq"),
            int(CoordType.GIMBAL_ANGLE),
            len(point_list),
        )
    )
    for index, point in enumerate(point_list):
        if len(point) != 2:
            raise ValueError("point %d must be (pan, tilt)" % index)
        data.extend(struct.pack("<hh", _i16(point[0], "pan"), _i16(point[1], "tilt")))
    if len(data) > MAX_DATA_LEN:
        raise ValueError("stream payload is too long")
    return bytes(data)


def encode_set_arm_angles(
    seq: int,
    yaw: int,
    joint1: int,
    joint2: int,
    joint3: int,
    gripper: int,
) -> bytes:
    """Encode SET_ARM_ANGLES DATA: seq plus five little-endian int16 angles."""

    values = (yaw, joint1, joint2, joint3, gripper)
    return struct.pack(
        "<Bhhhhh",
        _u8(seq, "seq"),
        *(
            _i16(value, name)
            for value, name in zip(values, ("yaw", "joint1", "joint2", "joint3", "gripper"))
        ),
    )


def encode_get_arm_positions() -> bytes:
    """GET_ARM_POSITIONS has an empty DATA field."""

    return b""


def encode_heartbeat() -> bytes:
    return b""


def encode_custom_message(
    flag: Union[int, CustomMessageFlag], body: Union[str, bytes]
) -> bytes:
    """Encode CUSTOM_MESSAGE DATA ([flag][body]); body is at most 240 bytes."""

    try:
        flag_value = int(flag)
    except (TypeError, ValueError) as exc:
        raise ValueError("flag must be an 8-bit integer") from exc
    if not 0 <= flag_value <= 0xFF:
        raise ValueError("flag must be an 8-bit integer")

    if isinstance(body, str):
        payload = body.encode("utf-8")
    elif isinstance(body, (bytes, bytearray, memoryview)):
        payload = bytes(body)
    else:
        raise TypeError("body must be str or bytes")

    if len(payload) > MAX_CUSTOM_MESSAGE_LEN:
        raise ValueError(
            "custom message body is %d bytes; maximum is %d"
            % (len(payload), MAX_CUSTOM_MESSAGE_LEN)
        )
    return bytes((flag_value,)) + payload


def encode_line_track(action: Union[int, LineTrackAction]) -> bytes:
    """Encode a LINE_TRACK body: exactly one action byte.

    START (0x01) begins line following on the PI and also clears a previous
    line-following emergency stop.  EMERGENCY_STOP (0x02) stops immediately.
    """

    try:
        value = int(action)
    except (TypeError, ValueError) as exc:
        raise ValueError("action must be LineTrackAction.START or EMERGENCY_STOP") from exc
    if value not in (int(LineTrackAction.START), int(LineTrackAction.EMERGENCY_STOP)):
        raise ValueError(
            "action must be LINE_TRACK START (1) or EMERGENCY_STOP (2)"
        )
    return bytes((value,))


def decode_line_track(body: bytes) -> LineTrackAction:
    """Decode a LINE_TRACK body into its action."""

    payload = bytes(body)
    if len(payload) != 1:
        raise ProtocolError(
            "LINE_TRACK body must be 1 byte, got %d" % len(payload)
        )
    try:
        return LineTrackAction(payload[0])
    except ValueError as exc:
        raise ProtocolError("unknown LINE_TRACK action 0x%02X" % payload[0]) from exc


def _pack_point(point: PuzzlePoint) -> bytes:
    value = point.x | (point.y << 10)
    return value.to_bytes(3, "little")


def _unpack_point(data: bytes, offset: int) -> PuzzlePoint:
    value = data[offset] | (data[offset + 1] << 8) | (data[offset + 2] << 16)
    try:
        return PuzzlePoint(x=value & 0x3FF, y=(value >> 10) & 0x1FF)
    except ValueError as exc:
        raise ProtocolError("invalid puzzle point") from exc


def encode_puzzle_detail(detail: PuzzleDetail) -> bytes:
    """Encode the PUZZLE_DETAIL body: version, count, box, start, end, path."""

    body = bytearray((PUZZLE_FORMAT_VERSION, len(detail.path)))
    for point in detail.box:
        body.extend(_pack_point(point))
    body.extend(_pack_point(detail.start))
    body.extend(_pack_point(detail.end))
    for point in detail.path:
        body.extend(_pack_point(point))
    if len(body) > MAX_CUSTOM_MESSAGE_LEN:
        raise ValueError("puzzle detail is too long")
    return bytes(body)


def decode_ack(data: bytes) -> Ack:
    _require_len(data, 3, "ACK")
    command, seq, flags = struct.unpack("<BBB", data)
    return Ack(command=command, seq=seq, flags=flags)


def decode_ack_motion(data: bytes) -> AckMotion:
    _require_len(data, 3, "ACK_MOTION")
    seq, motion_state, flags = struct.unpack("<BBB", data)
    return AckMotion(seq=seq, motion_state=motion_state, flags=flags)


def decode_nack_busy(data: bytes) -> NackBusy:
    _require_len(data, 3, "NACK_BUSY")
    command, seq, owner = struct.unpack("<BBB", data)
    return NackBusy(command=command, seq=seq, owner=owner)


def decode_nack_seq_lost(data: bytes) -> NackSeqLost:
    _require_len(data, 2, "NACK_SEQ_LOST")
    command, expected_seq = struct.unpack("<BB", data)
    return NackSeqLost(command=command, expected_seq=expected_seq)


def decode_error(data: bytes) -> ErrorEvent:
    _require_len(data, 2, "ERROR")
    code, detail = struct.unpack("<BB", data)
    return ErrorEvent(code=code, detail=detail)


def decode_gimbal_status(data: bytes) -> GimbalStatus:
    _require_len(data, 9, "GIMBAL_STATUS")
    gimbal_state, owner, pan, tilt, error_count, flags = struct.unpack(
        "<BBhhHB", data
    )
    return GimbalStatus(
        gimbal_state=gimbal_state,
        owner=owner,
        pan=pan,
        tilt=tilt,
        error_count=error_count,
        flags=flags,
    )


def decode_chassis_status(data: bytes) -> ChassisStatus:
    _require_len(data, 11, "CHASSIS_STATUS")
    motion_state, owner, velocity_x, velocity_y, omega, error_count, flags = struct.unpack(
        "<BBhhhHB", data
    )
    return ChassisStatus(
        motion_state=motion_state,
        owner=owner,
        velocity_x=velocity_x,
        velocity_y=velocity_y,
        omega=omega,
        error_count=error_count,
        flags=flags,
    )


def decode_arm_status(data: bytes) -> ArmStatus:
    _require_len(data, 1 + 1 + 2 * ARM_JOINT_COUNT + 2 + 1, "ARM_STATUS")
    (
        arm_state,
        owner,
        yaw,
        joint1,
        joint2,
        joint3,
        gripper,
        error_count,
        flags,
    ) = struct.unpack("<BBhhhhhHB", data)
    return ArmStatus(
        arm_state=arm_state,
        owner=owner,
        yaw=yaw,
        joint1=joint1,
        joint2=joint2,
        joint3=joint3,
        gripper=gripper,
        error_count=error_count,
        flags=flags,
    )


def decode_ready(data: bytes) -> Ready:
    _require_len(data, 3, "READY")
    major, minor, flags = struct.unpack("<BBB", data)
    return Ready(version_major=major, version_minor=minor, flags=flags)


def decode_motor_status(data: bytes) -> MotorStatus:
    _require_len(data, 1 + 2 * MOTOR_COUNT, "MOTOR_STATUS")
    present_mask, rpm_a, rpm_b, rpm_c, rpm_d = struct.unpack("<Bhhhh", data)
    return MotorStatus(
        present_mask=present_mask,
        rpm=(rpm_a, rpm_b, rpm_c, rpm_d),
    )


def decode_custom_message(data: bytes) -> CustomMessage:
    """Decode CUSTOM_MESSAGE DATA ([flag][body])."""

    payload = bytes(data)
    if not payload:
        raise ProtocolError("CUSTOM_MESSAGE payload is empty")
    if len(payload) > MAX_DATA_LEN:
        raise ProtocolError(
            "CUSTOM_MESSAGE payload must be at most %d bytes, got %d"
            % (MAX_DATA_LEN, len(payload))
        )
    body = payload[1:]
    if len(body) > MAX_CUSTOM_MESSAGE_LEN:
        raise ProtocolError(
            "CUSTOM_MESSAGE body must be at most %d bytes, got %d"
            % (MAX_CUSTOM_MESSAGE_LEN, len(body))
        )
    return CustomMessage(flag=payload[0], data=body)


def decode_puzzle_detail(data: bytes) -> PuzzleDetail:
    """Decode a PUZZLE_DETAIL body into its points."""

    payload = bytes(data)
    if len(payload) < 20:
        raise ProtocolError("PUZZLE_DETAIL payload is too short")
    version = payload[0]
    count = payload[1]
    if version != PUZZLE_FORMAT_VERSION:
        raise ProtocolError("unsupported PUZZLE_DETAIL version %d" % version)
    if count > PUZZLE_POINTS_MAX:
        raise ProtocolError("PUZZLE_DETAIL path is too long")
    expected = 20 + 3 * count
    if len(payload) != expected:
        raise ProtocolError(
            "PUZZLE_DETAIL payload must be %d bytes, got %d"
            % (expected, len(payload))
        )

    offset = 2
    box = []
    for _ in range(4):
        box.append(_unpack_point(payload, offset))
        offset += 3
    start = _unpack_point(payload, offset)
    offset += 3
    end = _unpack_point(payload, offset)
    offset += 3
    path = []
    for _ in range(count):
        path.append(_unpack_point(payload, offset))
        offset += 3
    return PuzzleDetail(box=tuple(box), start=start, end=end, path=tuple(path))


def parse_inbound(frame: Frame) -> Inbound:
    """Decode a known inbound frame; return the frame for unknown commands."""

    command = frame.cmd
    if command == int(Command.ACK):
        return decode_ack(frame.data)
    if command == int(Command.ACK_MOTION):
        return decode_ack_motion(frame.data)
    if command == int(Command.NACK_BUSY):
        return decode_nack_busy(frame.data)
    if command == int(Command.NACK_SEQ_LOST):
        return decode_nack_seq_lost(frame.data)
    if command == int(Command.ERROR):
        return decode_error(frame.data)
    if command == int(Command.GIMBAL_STATUS):
        return decode_gimbal_status(frame.data)
    if command == int(Command.CHASSIS_STATUS):
        return decode_chassis_status(frame.data)
    if command == int(Command.ARM_STATUS):
        return decode_arm_status(frame.data)
    if command == int(Command.READY):
        return decode_ready(frame.data)
    if command == int(Command.MOTOR_STATUS):
        return decode_motor_status(frame.data)
    if command == int(Command.CUSTOM_MESSAGE):
        return decode_custom_message(frame.data)
    return frame
