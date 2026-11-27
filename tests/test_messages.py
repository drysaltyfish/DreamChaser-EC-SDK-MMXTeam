import struct

import pytest

from fusai_sdk.constants import (
    ARM_JOINT_COUNT,
    PROTOCOL_VERSION,
    PROTOCOL_VERSION_STRING,
    AckFlags,
    AckMotionFlags,
    ArmState,
    Command,
    CoordType,
    CustomMessageFlag,
    LineTrackAction,
    MAX_CUSTOM_MESSAGE_LEN,
    Mode,
    PUZZLE_HEIGHT,
    PUZZLE_POINTS_MAX,
    PUZZLE_WIDTH,
    Owner,
    ReadyFlags,
    StatusFlags,
)
from fusai_sdk.exceptions import ProtocolError
from fusai_sdk.framing import Frame
from fusai_sdk.messages import (
    Ack,
    AckMotion,
    ArmStatus,
    ChassisStatus,
    CustomMessage,
    ErrorEvent,
    GimbalStatus,
    MotorStatus,
    NackBusy,
    NackSeqLost,
    PuzzleDetail,
    PuzzlePoint,
    Ready,
    decode_ack,
    decode_ack_motion,
    decode_arm_status,
    decode_chassis_status,
    decode_custom_message,
    decode_error,
    decode_gimbal_status,
    decode_line_track,
    decode_motor_status,
    decode_nack_busy,
    decode_nack_seq_lost,
    decode_puzzle_detail,
    decode_ready,
    encode_custom_message,
    encode_get_arm_positions,
    encode_heartbeat,
    encode_line_track,
    encode_puzzle_detail,
    encode_set_arm_angles,
    encode_set_delta,
    encode_set_mode,
    encode_set_target,
    encode_set_target_stream,
    encode_set_velocity,
    parse_inbound,
)


def test_set_target_payload() -> None:
    data = encode_set_target(2, 16, 32)
    assert data == bytes.fromhex("02 02 10 00 20 00")
    assert struct.unpack("<BBhh", data) == (2, CoordType.GIMBAL_ANGLE, 16, 32)


def test_set_delta_payload() -> None:
    assert encode_set_delta(1, 16, 32) == bytes.fromhex("01 10 00 20 00")


def test_set_velocity_payload() -> None:
    data = encode_set_velocity(9, -1000, 0, 1000)
    assert struct.unpack("<Bhhh", data) == (9, -1000, 0, 1000)


def test_set_mode_accepts_only_documented_values() -> None:
    assert encode_set_mode(Mode.RELEASE) == b"\x00"
    assert encode_set_mode(Mode.TRACK_GIMBAL) == b"\x01"
    assert encode_set_mode(Mode.EMERGENCY_STOP) == b"\x03"
    assert encode_set_mode(Mode.ARM) == b"\x04"
    with pytest.raises(ValueError):
        encode_set_mode(2)


def test_protocol_version_is_2_2() -> None:
    assert PROTOCOL_VERSION == (2, 2)
    assert PROTOCOL_VERSION_STRING == "2.2"


def test_set_arm_angles_payload_shape() -> None:
    data = encode_set_arm_angles(5, -1, 2, -3, 4, 5)
    assert len(data) == 11
    assert data == bytes.fromhex("05 FF FF 02 00 FD FF 04 00 05 00")
    assert struct.unpack("<Bhhhhh", data) == (5, -1, 2, -3, 4, 5)


def test_set_arm_angles_rejects_non_int16_values() -> None:
    with pytest.raises(ValueError):
        encode_set_arm_angles(0, 0, 0, 0, 0, 0x8000)
    with pytest.raises(ValueError):
        encode_set_arm_angles(0, -0x8001, 0, 0, 0, 0)
    with pytest.raises(ValueError):
        encode_set_arm_angles(256, 0, 0, 0, 0, 0)


def test_get_arm_positions_has_empty_payload() -> None:
    assert encode_get_arm_positions() == b""


def test_stream_payload_shape_and_limit() -> None:
    points = [(10, 20), (-10, -20)]
    data = encode_set_target_stream(1, points)
    assert data == bytes.fromhex("01 02 02 0A 00 14 00 F6 FF EC FF")


def test_stream_rejects_bad_point_count() -> None:
    with pytest.raises(ValueError):
        encode_set_target_stream(1, [])
    with pytest.raises(ValueError):
        encode_set_target_stream(1, [(0, 0)] * 11)


def test_heartbeat_is_empty() -> None:
    assert encode_heartbeat() == b""


def test_custom_message_round_trip() -> None:
    payload = encode_custom_message(CustomMessageFlag.LOG, "hello \u4f60\u597d")
    assert payload == bytes((int(CustomMessageFlag.LOG),)) + "hello \u4f60\u597d".encode("utf-8")

    message = decode_custom_message(payload)
    assert message == CustomMessage(
        flag=int(CustomMessageFlag.LOG),
        data="hello \u4f60\u597d".encode("utf-8"),
    )
    assert message.text == "hello \u4f60\u597d"
    assert str(message) == "hello \u4f60\u597d"


def test_custom_message_limits_and_types() -> None:
    assert encode_custom_message(CustomMessageFlag.LOG, "") == b"\x01"
    maximum = "A" * MAX_CUSTOM_MESSAGE_LEN
    payload = encode_custom_message(CustomMessageFlag.LOG, maximum)
    assert len(payload) == MAX_CUSTOM_MESSAGE_LEN + 1

    with pytest.raises(ValueError):
        encode_custom_message(CustomMessageFlag.LOG, "A" * (MAX_CUSTOM_MESSAGE_LEN + 1))
    with pytest.raises(ValueError):
        encode_custom_message(256, b"")
    with pytest.raises(TypeError):
        encode_custom_message(CustomMessageFlag.LOG, 123)  # type: ignore[arg-type]
    with pytest.raises(ProtocolError):
        decode_custom_message(b"")
    with pytest.raises(ProtocolError):
        decode_custom_message(b"\x01" + b"A" * (MAX_CUSTOM_MESSAGE_LEN + 1))


def test_custom_message_invalid_utf8_is_replaced() -> None:
    message = decode_custom_message(b"\x01\xffhello")
    assert message.flag == int(CustomMessageFlag.LOG)
    assert message.data == b"\xffhello"
    assert message.text == "\ufffdhello"


def test_line_track_round_trip() -> None:
    assert int(CustomMessageFlag.LINE_TRACK) == 0x03
    for action in (LineTrackAction.START, LineTrackAction.EMERGENCY_STOP):
        body = encode_line_track(action)
        assert body == bytes((int(action),))
        assert decode_line_track(body) is action
    assert encode_line_track(1) == b"\x01"
    assert encode_line_track(2) == b"\x02"


def test_line_track_rejects_unknown_actions_and_bad_payloads() -> None:
    with pytest.raises(ValueError):
        encode_line_track(0)
    with pytest.raises(ValueError):
        encode_line_track(3)
    with pytest.raises(ValueError):
        encode_line_track("start")  # type: ignore[arg-type]
    with pytest.raises(ValueError):
        encode_line_track(None)  # type: ignore[arg-type]
    with pytest.raises(ProtocolError):
        decode_line_track(b"")
    with pytest.raises(ProtocolError):
        decode_line_track(b"\x01\x02")
    with pytest.raises(ProtocolError):
        decode_line_track(b"\x7f")


def _sample_puzzle(count: int) -> PuzzleDetail:
    box = (
        PuzzlePoint(0, 0),
        PuzzlePoint(PUZZLE_WIDTH - 1, 0),
        PuzzlePoint(PUZZLE_WIDTH - 1, PUZZLE_HEIGHT - 1),
        PuzzlePoint(0, PUZZLE_HEIGHT - 1),
    )
    start = PuzzlePoint(10, 20)
    end = PuzzlePoint(PUZZLE_WIDTH - 10, PUZZLE_HEIGHT - 10)
    path = tuple(PuzzlePoint(index * 10, index * 5) for index in range(count))
    return PuzzleDetail(box=box, start=start, end=end, path=path)


def test_puzzle_detail_round_trip_at_maximum() -> None:
    detail = _sample_puzzle(PUZZLE_POINTS_MAX)
    body = encode_puzzle_detail(detail)
    assert len(body) == 20 + 3 * PUZZLE_POINTS_MAX
    assert decode_puzzle_detail(body) == detail


def test_puzzle_detail_validation_and_bad_payloads() -> None:
    with pytest.raises(ValueError):
        PuzzlePoint(PUZZLE_WIDTH, 0)
    with pytest.raises(ValueError):
        PuzzlePoint(0, PUZZLE_HEIGHT)
    with pytest.raises(ValueError):
        PuzzleDetail(
            box=(PuzzlePoint(0, 0),) * 3,
            start=PuzzlePoint(1, 1),
            end=PuzzlePoint(2, 2),
        )
    with pytest.raises(ValueError):
        _sample_puzzle(PUZZLE_POINTS_MAX + 1)
    with pytest.raises(ProtocolError):
        decode_puzzle_detail(b"")

    body = bytearray(encode_puzzle_detail(_sample_puzzle(1)))
    body[0] = 2
    with pytest.raises(ProtocolError):
        decode_puzzle_detail(bytes(body))

    with pytest.raises(ProtocolError):
        decode_puzzle_detail(encode_puzzle_detail(_sample_puzzle(2))[:-1])


def test_decode_ack_and_flags() -> None:
    ack = decode_ack(bytes.fromhex("01 02 06"))
    assert ack == Ack(command=1, seq=2, flags=6)
    assert ack.accepted
    assert ack.clamped
    assert not ack.at_target
    assert not ack.rejected


def test_decode_ack_motion() -> None:
    ack = decode_ack_motion(bytes.fromhex("03 01 03"))
    assert ack == AckMotion(seq=3, motion_state=1, flags=3)
    assert ack.accepted
    assert ack.clamped
    assert not ack.busy_rejected

    busy = AckMotion(seq=4, motion_state=5, flags=0)
    assert busy.busy_rejected


def test_decode_nacks() -> None:
    assert decode_nack_busy(bytes.fromhex("03 04 02")) == NackBusy(3, 4, Owner.CHASSIS)
    assert decode_nack_seq_lost(bytes.fromhex("03 08")) == NackSeqLost(3, 8)


def test_decode_error() -> None:
    assert decode_error(bytes.fromhex("04 00")) == ErrorEvent(4, 0)


def test_gimbal_status_round_trip() -> None:
    payload = struct.pack(
        "<BBhhHB",
        1,
        2,
        -123,
        456,
        7,
        StatusFlags.PI_HEARTBEAT_OK | StatusFlags.CHASSIS_STOPPED,
    )
    status = decode_gimbal_status(payload)
    assert status == GimbalStatus(
        gimbal_state=1,
        owner=2,
        pan=-123,
        tilt=456,
        error_count=7,
        flags=0x0C,
    )
    assert status.heartbeat_ok
    assert status.pi_heartbeat_ok
    assert not status.bt_heartbeat_ok
    assert status.chassis_stopped
    assert not status.emergency
    assert status.gimbal_state_name == "TRACKING"
    assert status.owner_name == "CHASSIS"


def test_chassis_status_round_trip() -> None:
    payload = struct.pack(
        "<BBhhhHB",
        1,
        2,
        -1000,
        0,
        1000,
        7,
        StatusFlags.EMERGENCY | StatusFlags.BT_HEARTBEAT_OK,
    )
    status = decode_chassis_status(payload)
    assert status == ChassisStatus(
        motion_state=1,
        owner=2,
        velocity_x=-1000,
        velocity_y=0,
        omega=1000,
        error_count=7,
        flags=0x12,
    )
    assert status.heartbeat_ok
    assert status.bt_heartbeat_ok
    assert not status.pi_heartbeat_ok
    assert status.emergency
    assert status.moving
    assert status.motion_state_name == "MOVING"
    assert status.owner_name == "CHASSIS"


def test_arm_status_round_trip() -> None:
    payload = struct.pack(
        "<BBhhhhhHB",
        int(ArmState.ACTIVE),
        int(Owner.ARM),
        -90,
        1000,
        -2000,
        45,
        300,
        9,
        StatusFlags.BT_HEARTBEAT_OK | StatusFlags.ARM_NOT_COMMANDED,
    )
    assert len(payload) == 15
    status = decode_arm_status(payload)
    assert status == ArmStatus(
        arm_state=int(ArmState.ACTIVE),
        owner=int(Owner.ARM),
        yaw=-90,
        joint1=1000,
        joint2=-2000,
        joint3=45,
        gripper=300,
        error_count=9,
        flags=0x90,
    )
    assert status.arm_state_name == "ACTIVE"
    assert status.owner_name == "ARM"
    assert status.heartbeat_ok
    assert status.bt_heartbeat_ok
    assert not status.pi_heartbeat_ok
    assert not status.link_lost
    assert status.not_commanded
    assert not status.emergency
    assert ARM_JOINT_COUNT == 5

    with pytest.raises(ProtocolError):
        decode_arm_status(payload[:-1])
    with pytest.raises(ProtocolError):
        decode_arm_status(payload + b"\x00")


def test_arm_status_labels_unknown_values() -> None:
    status = ArmStatus(9, 9, 0, 0, 0, 0, 0, 0, 0)
    assert status.arm_state_name == "9"
    assert status.owner_name == "9"
    assert not status.not_commanded


def test_status_enum_labels_and_unknown_values() -> None:
    gimbal = GimbalStatus(9, 9, 0, 0, 0, 0)
    assert gimbal.owner_name == "9"
    assert gimbal.gimbal_state_name == "9"

    chassis = ChassisStatus(9, 9, 0, 0, 0, 0, 0)
    assert chassis.owner_name == "9"
    assert chassis.motion_state_name == "9"


def test_ready_and_flags() -> None:
    ready = decode_ready(bytes.fromhex("02 02 0F"))
    assert ready == Ready(
        2,
        2,
        ReadyFlags.HAS_GIMBAL
        | ReadyFlags.HAS_CHASSIS
        | ReadyFlags.HAS_MOTOR_TELEMETRY
        | ReadyFlags.HAS_ARM,
    )
    assert ready.version == (2, 2)
    assert ready.has_gimbal
    assert ready.has_chassis
    assert ready.has_motor_telemetry
    assert ready.has_arm


def test_motor_status_round_trip() -> None:
    payload = struct.pack("<Bhhhh", 0x01, 120, -45, 0, 0)
    status = decode_motor_status(payload)
    assert status == MotorStatus(present_mask=0x01, rpm=(120, -45, 0, 0))
    assert status.present(0)
    assert not status.present(1)
    with pytest.raises(IndexError):
        status.present(4)


def test_bad_lengths_raise_protocol_error() -> None:
    decoders = [
        decode_ack,
        decode_ack_motion,
        decode_nack_busy,
        decode_nack_seq_lost,
        decode_error,
        decode_gimbal_status,
        decode_chassis_status,
        decode_arm_status,
        decode_ready,
        decode_motor_status,
        decode_custom_message,
        decode_puzzle_detail,
    ]
    for decoder in decoders:
        with pytest.raises(ProtocolError):
            decoder(b"")


def test_parse_inbound_known_and_unknown() -> None:
    assert isinstance(parse_inbound(Frame(Command.ACK, bytes.fromhex("01 02 04"))), Ack)
    assert isinstance(parse_inbound(Frame(Command.ACK_MOTION, bytes.fromhex("02 01 01"))), AckMotion)
    assert isinstance(parse_inbound(Frame(Command.NACK_BUSY, bytes.fromhex("01 02 02"))), NackBusy)
    assert isinstance(parse_inbound(Frame(Command.NACK_SEQ_LOST, bytes.fromhex("01 02"))), NackSeqLost)
    assert isinstance(parse_inbound(Frame(Command.ERROR, bytes.fromhex("04 00"))), ErrorEvent)
    assert isinstance(parse_inbound(Frame(Command.GIMBAL_STATUS, b"\x00" * 9)), GimbalStatus)
    assert isinstance(parse_inbound(Frame(Command.CHASSIS_STATUS, b"\x00" * 11)), ChassisStatus)
    assert isinstance(parse_inbound(Frame(Command.ARM_STATUS, b"\x00" * 15)), ArmStatus)
    assert isinstance(parse_inbound(Frame(Command.READY, bytes.fromhex("02 02 05"))), Ready)
    assert isinstance(parse_inbound(Frame(Command.MOTOR_STATUS, b"\x01" + b"\x00" * 8)), MotorStatus)
    custom = parse_inbound(Frame(Command.CUSTOM_MESSAGE, b"\x01hi"))
    assert isinstance(custom, CustomMessage)
    assert custom.flag == int(CustomMessageFlag.LOG)
    assert custom.text == "hi"
    frame = Frame(0x11, b"")
    assert parse_inbound(frame) is frame
