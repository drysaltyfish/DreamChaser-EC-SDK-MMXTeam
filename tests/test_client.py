import queue
import struct
import threading
import time
from typing import Callable, List, Optional

import pytest

from fusai_sdk.client import FusaiClient
from fusai_sdk.constants import (
    AckFlags,
    AckMotionFlags,
    ArmState,
    Command,
    CustomMessageFlag,
    LineTrackAction,
    Link,
    Mode,
    Owner,
    StatusFlags,
)
from fusai_sdk.exceptions import (
    BusyError,
    CommandTimeout,
    EmergencyStop,
    MotionRejected,
    SequenceLostError,
    SequenceUnknownError,
    WrongLinkError,
)
from fusai_sdk.framing import Frame, FrameDecoder, encode_frame
from fusai_sdk.messages import (
    ArmStatus,
    CustomMessage,
    PuzzleDetail,
    PuzzlePoint,
    decode_puzzle_detail,
    decode_ready,
    encode_heartbeat,
    encode_puzzle_detail,
)


class FakeTransport:
    """In-memory byte transport with a write callback for a fake server."""

    def __init__(self) -> None:
        self._inbound: "queue.Queue[bytes]" = queue.Queue()
        self._lock = threading.Lock()
        self._closed = False
        self.opened = False
        self.writes: List[bytes] = []
        self.on_write: Optional[Callable[[bytes], None]] = None

    def open(self) -> None:
        self.opened = True
        self._closed = False

    def close(self) -> None:
        self._closed = True
        self._inbound.put(b"")

    def feed(self, data: bytes) -> None:
        self._inbound.put(bytes(data))

    def read(self, size: int) -> bytes:
        if self._closed:
            return b""
        try:
            return self._inbound.get(timeout=0.05)
        except queue.Empty:
            return b""

    def write(self, data: bytes) -> None:
        with self._lock:
            self.writes.append(bytes(data))
        if self.on_write is not None:
            self.on_write(bytes(data))

    def frames(self) -> List[Frame]:
        decoder = FrameDecoder()
        with self._lock:
            writes = list(self.writes)
        frames: List[Frame] = []
        for data in writes:
            frames.extend(decoder.feed_bytes(data))
        return frames


def make_ack(command: int, seq: int, flags: int = int(AckFlags.ACCEPTED)) -> bytes:
    return encode_frame(Command.ACK, struct.pack("<BBB", int(command), seq, flags))


def make_ack_motion(
    seq: int,
    motion_state: int,
    flags: int = int(AckMotionFlags.ACCEPTED),
) -> bytes:
    return encode_frame(
        Command.ACK_MOTION,
        struct.pack("<BBB", seq, motion_state, flags),
    )


def make_busy(command: int, seq: int, owner: int = int(Owner.CHASSIS)) -> bytes:
    return encode_frame(Command.NACK_BUSY, struct.pack("<BBB", int(command), seq, owner))


def make_seq_lost(command: int, expected: int) -> bytes:
    return encode_frame(Command.NACK_SEQ_LOST, struct.pack("<BB", int(command), expected))


def make_motor_status(mask: int, rpm: tuple[int, int, int, int]) -> bytes:
    return encode_frame(Command.MOTOR_STATUS, struct.pack("<Bhhhh", mask, *rpm))


def make_arm_status(
    angles: tuple[int, int, int, int, int] = (0, 0, 0, 0, 0),
    *,
    arm_state: int = int(ArmState.ACTIVE),
    owner: int = int(Owner.ARM),
    error_count: int = 0,
    flags: int = int(StatusFlags.BT_HEARTBEAT_OK),
) -> bytes:
    return encode_frame(
        Command.ARM_STATUS,
        struct.pack(
            "<BBhhhhhHB",
            arm_state,
            owner,
            *angles,
            error_count,
            flags,
        ),
    )


def make_log_message(text: str) -> bytes:
    return encode_frame(
        Command.CUSTOM_MESSAGE,
        bytes((int(CustomMessageFlag.LOG),)) + text.encode("utf-8"),
    )


def make_line_track(action: LineTrackAction) -> bytes:
    return encode_frame(
        Command.CUSTOM_MESSAGE,
        bytes((int(CustomMessageFlag.LINE_TRACK), int(action))),
    )


def make_puzzle_request() -> bytes:
    return encode_frame(
        Command.CUSTOM_MESSAGE, bytes((int(CustomMessageFlag.PUZZLE_DETAIL),))
    )


def make_puzzle_response(detail: PuzzleDetail) -> bytes:
    return encode_frame(
        Command.CUSTOM_MESSAGE,
        bytes((int(CustomMessageFlag.PUZZLE_DETAIL),)) + encode_puzzle_detail(detail),
    )


def make_puzzle_detail(count: int = 40) -> PuzzleDetail:
    box = (
        PuzzlePoint(0, 0),
        PuzzlePoint(639, 0),
        PuzzlePoint(639, 379),
        PuzzlePoint(0, 379),
    )
    return PuzzleDetail(
        box=box,
        start=PuzzlePoint(10, 20),
        end=PuzzlePoint(630, 360),
        path=tuple(PuzzlePoint(index * 10, index * 5) for index in range(count)),
    )


def open_client(transport: FakeTransport, **kwargs: object) -> FusaiClient:
    client = FusaiClient(transport=transport, auto_heartbeat=False, **kwargs)
    client.open()
    transport.writes.clear()
    return client


def close_client(client: FusaiClient) -> None:
    client.close()


def test_initial_heartbeat_and_frame_encoding() -> None:
    transport = FakeTransport()
    client = FusaiClient(transport=transport, auto_heartbeat=False)
    client.open()
    frames = transport.frames()
    assert frames
    assert frames[0].cmd == Command.HEARTBEAT
    assert transport.frames()[0].data == b""
    close_client(client)


def test_set_target_advances_gimbal_sequence_only_after_ack() -> None:
    transport = FakeTransport()
    client = open_client(transport)
    seen = []

    def server(data: bytes) -> None:
        for frame in FrameDecoder().feed_bytes(data):
            if frame.cmd == Command.SET_TARGET:
                seq, coord, pan, tilt = struct.unpack("<BBhh", frame.data)
                seen.append((seq, coord, pan, tilt))
                transport.feed(make_ack(Command.SET_TARGET, seq))

    transport.on_write = server
    first = client.set_target(100, -50)
    second = client.set_target(200, 300)

    assert first.accepted and second.accepted
    assert [item[0] for item in seen] == [0, 1]
    assert seen[0][1] == 2
    assert seen[0][2:] == (100, -50)
    close_client(client)


def test_busy_reply_keeps_candidate_sequence() -> None:
    transport = FakeTransport()
    client = open_client(transport)
    sequences = []

    def server(data: bytes) -> None:
        for frame in FrameDecoder().feed_bytes(data):
            if frame.cmd != Command.SET_TARGET:
                continue
            seq = struct.unpack("<BBhh", frame.data)[0]
            sequences.append(seq)
            if len(sequences) == 1:
                transport.feed(make_busy(Command.SET_TARGET, seq))
            else:
                transport.feed(make_ack(Command.SET_TARGET, seq))

    transport.on_write = server
    with pytest.raises(BusyError):
        client.set_target(1, 2)
    assert client.set_target(3, 4).accepted
    assert sequences == [0, 0]
    close_client(client)


def test_seq_lost_resynchronizes_to_expected_sequence() -> None:
    transport = FakeTransport()
    client = open_client(transport)
    sequences = []

    def server(data: bytes) -> None:
        for frame in FrameDecoder().feed_bytes(data):
            if frame.cmd != Command.SET_TARGET:
                continue
            seq = struct.unpack("<BBhh", frame.data)[0]
            sequences.append(seq)
            if seq == 0:
                transport.feed(make_seq_lost(Command.SET_TARGET, 7))
            else:
                transport.feed(make_ack(Command.SET_TARGET, seq))

    transport.on_write = server
    assert client.set_target(1, 2).accepted
    assert sequences == [0, 7]
    close_client(client)


def test_seq_lost_without_resync_raises() -> None:
    transport = FakeTransport()
    client = open_client(transport, resync_on_seq_lost=False)

    def server(data: bytes) -> None:
        for frame in FrameDecoder().feed_bytes(data):
            if frame.cmd == Command.SET_TARGET:
                seq = struct.unpack("<BBhh", frame.data)[0]
                transport.feed(make_seq_lost(Command.SET_TARGET, 9))

    transport.on_write = server
    with pytest.raises(SequenceLostError):
        client.set_target(1, 2)
    close_client(client)


def test_command_timeout_blocks_gimbal_until_track_mode() -> None:
    transport = FakeTransport()
    client = open_client(transport, command_timeout=0.05, retries=0)

    with pytest.raises(CommandTimeout):
        client.set_target(1, 2)
    with pytest.raises(SequenceUnknownError):
        client.set_target(3, 4)

    def server(data: bytes) -> None:
        for frame in FrameDecoder().feed_bytes(data):
            if frame.cmd == Command.SET_MODE:
                transport.feed(make_ack(Command.SET_MODE, 0))
            elif frame.cmd == Command.SET_TARGET:
                seq = struct.unpack("<BBhh", frame.data)[0]
                transport.feed(make_ack(Command.SET_TARGET, seq))

    transport.on_write = server
    client.track_gimbal()
    assert client.set_target(5, 6).accepted
    close_client(client)


def test_velocity_timeout_uses_new_sequence_for_safe_stop() -> None:
    transport = FakeTransport()
    client = open_client(
        transport, link=Link.BT, command_timeout=0.05, retries=0
    )
    sequences = []
    respond = [False]

    def server(data: bytes) -> None:
        for frame in FrameDecoder().feed_bytes(data):
            if frame.cmd != Command.SET_VELOCITY:
                continue
            seq, vx, vy, omega = struct.unpack("<Bhhh", frame.data)
            sequences.append((seq, vx, vy, omega))
            if respond[0]:
                transport.feed(make_ack_motion(seq, 0, int(AckMotionFlags.ACCEPTED | AckMotionFlags.STOPPED)))

    transport.on_write = server
    with pytest.raises(CommandTimeout):
        client.set_velocity(100, 0, 0)
    with pytest.raises(SequenceUnknownError):
        client.set_velocity(200, 0, 0)

    respond[0] = True
    stop = client.stop_chassis()
    assert stop.accepted
    assert stop.stopped
    assert sequences[0][0] == 0
    assert sequences[1][0] == 1
    assert sequences[1][1:] == (0, 0, 0)
    close_client(client)


def test_busy_velocity_reply_raises_motion_rejected() -> None:
    transport = FakeTransport()
    client = open_client(transport, link=Link.BT)

    def server(data: bytes) -> None:
        for frame in FrameDecoder().feed_bytes(data):
            if frame.cmd == Command.SET_VELOCITY:
                seq = struct.unpack("<Bhhh", frame.data)[0]
                transport.feed(make_ack_motion(seq, 5, 0))

    transport.on_write = server
    with pytest.raises(MotionRejected):
        client.set_velocity(100, 0, 0)
    close_client(client)


def test_emergency_stop_is_fire_and_forget_without_ack() -> None:
    transport = FakeTransport()
    client = open_client(transport)

    client.emergency_stop()
    frames = transport.frames()
    assert frames[-1].cmd == Command.SET_MODE
    assert frames[-1].data == bytes([int(Mode.EMERGENCY_STOP)])
    close_client(client)


def test_emergency_stop_cancels_pending_command_and_blocks_motion() -> None:
    transport = FakeTransport()
    client = open_client(transport, command_timeout=2.0, retries=0)
    command_seen = threading.Event()

    def server(data: bytes) -> None:
        for frame in FrameDecoder().feed_bytes(data):
            if frame.cmd == Command.SET_TARGET:
                command_seen.set()

    transport.on_write = server
    errors: List[BaseException] = []

    def move() -> None:
        try:
            client.set_target(1, 2)
        except BaseException as exc:  # noqa: BLE001 - captured for the assertion
            errors.append(exc)

    worker = threading.Thread(target=move)
    worker.start()
    assert command_seen.wait(1.0), "SET_TARGET was not written"

    client.emergency_stop()
    worker.join(timeout=1.0)

    assert not worker.is_alive()
    assert len(errors) == 1
    assert isinstance(errors[0], EmergencyStop)
    with pytest.raises(SequenceUnknownError):
        client.set_target(3, 4)
    assert transport.frames()[-1].data == bytes([int(Mode.EMERGENCY_STOP)])
    close_client(client)


def test_reopen_resets_sequence_and_cached_state() -> None:
    transport = FakeTransport()
    client = open_client(transport)
    sequences = []

    def server(data: bytes) -> None:
        for frame in FrameDecoder().feed_bytes(data):
            if frame.cmd == Command.SET_TARGET:
                seq = struct.unpack("<BBhh", frame.data)[0]
                sequences.append(seq)
                transport.feed(make_ack(Command.SET_TARGET, seq))

    transport.on_write = server
    client.set_target(1, 2)
    client.close()
    client.open()
    transport.writes.clear()
    client.set_target(3, 4)
    assert sequences == [0, 0]
    close_client(client)


def test_status_and_ready_are_delivered_to_waiters_and_callbacks() -> None:
    transport = FakeTransport()
    statuses = []
    readies = []
    client = FusaiClient(
        transport=transport,
        auto_heartbeat=False,
        on_status=statuses.append,
        on_ready=readies.append,
    )
    client.open()
    transport.writes.clear()

    status_payload = struct.pack(
        "<BBhhHB", 1, 1, 123, -45, 3, int(StatusFlags.PI_HEARTBEAT_OK)
    )
    ready_payload = struct.pack("<BBB", 2, 1, 0x07)
    transport.feed(encode_frame(Command.READY, ready_payload))
    transport.feed(encode_frame(Command.GIMBAL_STATUS, status_payload))

    ready = client.wait_ready(timeout=1.0)
    status = client.wait_status(lambda value: value.pan == 123, timeout=1.0)
    assert ready.version == (2, 1)
    assert ready.has_motor_telemetry
    assert status.tilt == -45
    assert status.pi_heartbeat_ok
    assert client.status is status
    assert statuses and statuses[-1].pan == 123
    assert readies and readies[-1].version == (2, 1)
    close_client(client)


def test_motor_status_is_delivered_to_waiter_and_callback() -> None:
    transport = FakeTransport()
    motor_statuses = []
    client = FusaiClient(
        transport=transport,
        auto_heartbeat=False,
        on_motor_status=motor_statuses.append,
    )
    client.open()
    transport.writes.clear()

    transport.feed(make_motor_status(0x01, (120, -45, 0, 0)))

    status = client.wait_motor_status(timeout=1.0)
    assert status.rpm == (120, -45, 0, 0)
    assert status.present(0)
    assert not status.present(3)
    assert motor_statuses and motor_statuses[-1].rpm == (120, -45, 0, 0)
    assert client.motor_status == status
    close_client(client)


def test_send_custom_message_writes_pi_frame() -> None:
    transport = FakeTransport()
    client = open_client(transport, link=Link.PI)

    client.send_log("hello \u4f60\u597d")
    frames = transport.frames()
    assert len(frames) == 1
    assert frames[0].cmd == Command.CUSTOM_MESSAGE
    assert frames[0].data == bytes((int(CustomMessageFlag.LOG),)) + "hello \u4f60\u597d".encode(
        "utf-8"
    )
    close_client(client)


def test_send_custom_message_writes_bt_frame() -> None:
    transport = FakeTransport()
    client = open_client(transport, link=Link.BT)

    client.send_log("from phone")
    frames = transport.frames()
    assert len(frames) == 1
    assert frames[0].cmd == Command.CUSTOM_MESSAGE
    assert frames[0].data == bytes((int(CustomMessageFlag.LOG),)) + b"from phone"
    close_client(client)


@pytest.mark.parametrize("link", [Link.PI, Link.BT])
def test_custom_message_is_delivered_to_callback_and_waiter(link: Link) -> None:
    transport = FakeTransport()
    messages = []
    client = FusaiClient(
        transport=transport,
        link=link,
        auto_heartbeat=False,
        on_custom_message=messages.append,
    )
    client.open()
    transport.writes.clear()

    transport.feed(make_log_message("hi"))
    message = client.wait_custom_message(timeout=1.0)
    assert isinstance(message, CustomMessage)
    assert message.flag == int(CustomMessageFlag.LOG)
    assert message.data == b"hi"
    assert message.text == "hi"
    assert client.custom_message is message

    deadline = time.monotonic() + 1.0
    while not messages and time.monotonic() < deadline:
        time.sleep(0.01)
    assert messages and messages[-1] is message
    close_client(client)


def test_custom_message_too_long_is_rejected_before_write() -> None:
    transport = FakeTransport()
    client = open_client(transport, link=Link.PI)

    with pytest.raises(ValueError):
        client.send_log("A" * 241)
    assert transport.frames() == []
    close_client(client)


def test_request_puzzle_detail_writes_bt_frame() -> None:
    transport = FakeTransport()
    client = open_client(transport, link=Link.BT)

    client.request_puzzle_detail()
    frames = transport.frames()
    assert len(frames) == 1
    assert frames[0].cmd == Command.CUSTOM_MESSAGE
    assert frames[0].data == bytes((int(CustomMessageFlag.PUZZLE_DETAIL),))
    close_client(client)


def test_line_track_writes_bt_frames() -> None:
    transport = FakeTransport()
    client = open_client(transport, link=Link.BT)

    client.start_line_tracking()
    frames = transport.frames()
    assert len(frames) == 1
    assert frames[0].cmd == Command.CUSTOM_MESSAGE
    assert frames[0].data == bytes(
        (int(CustomMessageFlag.LINE_TRACK), int(LineTrackAction.START))
    )

    client.emergency_stop_line_tracking()
    frames = transport.frames()
    assert len(frames) == 2
    assert frames[1].cmd == Command.CUSTOM_MESSAGE
    assert frames[1].data == bytes(
        (int(CustomMessageFlag.LINE_TRACK), int(LineTrackAction.EMERGENCY_STOP))
    )
    close_client(client)


def test_line_track_is_rejected_on_pi_link() -> None:
    transport = FakeTransport()
    client = open_client(transport, link=Link.PI)

    with pytest.raises(WrongLinkError):
        client.start_line_tracking()
    with pytest.raises(WrongLinkError):
        client.emergency_stop_line_tracking()
    assert transport.frames() == []
    close_client(client)


def test_line_track_rejects_unknown_action_before_write() -> None:
    transport = FakeTransport()
    client = open_client(transport, link=Link.BT)

    with pytest.raises(ValueError):
        client.send_line_track(0)
    assert transport.frames() == []
    close_client(client)


def test_pi_receives_line_track_action() -> None:
    transport = FakeTransport()
    actions: List[LineTrackAction] = []
    client = open_client(
        transport,
        link=Link.PI,
        on_line_track=actions.append,
    )

    transport.feed(make_line_track(LineTrackAction.START))
    deadline = time.monotonic() + 1.0
    while not actions and time.monotonic() < deadline:
        time.sleep(0.01)
    assert actions == [LineTrackAction.START]

    transport.feed(make_line_track(LineTrackAction.EMERGENCY_STOP))
    deadline = time.monotonic() + 1.0
    while len(actions) < 2 and time.monotonic() < deadline:
        time.sleep(0.01)
    assert actions == [LineTrackAction.START, LineTrackAction.EMERGENCY_STOP]
    # LINE_TRACK has its own typed path and must not leak into the generic
    # LOG/opaque CUSTOM_MESSAGE channel.
    assert client.custom_message is None
    close_client(client)


def test_request_puzzle_detail_is_rejected_on_pi_link() -> None:
    transport = FakeTransport()
    client = open_client(transport, link=Link.PI)

    with pytest.raises(WrongLinkError):
        client.request_puzzle_detail()
    assert transport.frames() == []
    close_client(client)


def test_pi_answers_puzzle_request_from_callback() -> None:
    transport = FakeTransport()
    detail = make_puzzle_detail(40)
    client = open_client(
        transport,
        link=Link.PI,
        on_puzzle_request=lambda: detail,
    )

    transport.feed(make_puzzle_request())

    deadline = time.monotonic() + 2.0
    frame = None
    while time.monotonic() < deadline:
        frames = transport.frames()
        if frames:
            frame = frames[-1]
            break
        time.sleep(0.01)

    assert frame is not None
    assert frame.cmd == Command.CUSTOM_MESSAGE
    assert frame.data[0] == int(CustomMessageFlag.PUZZLE_DETAIL)
    assert decode_puzzle_detail(frame.data[1:]) == detail
    close_client(client)


def test_bt_receives_puzzle_detail_response() -> None:
    transport = FakeTransport()
    details = []
    detail = make_puzzle_detail(40)
    client = open_client(
        transport,
        link=Link.BT,
        on_puzzle_detail=details.append,
    )

    transport.feed(make_puzzle_response(detail))
    message = client.wait_puzzle_detail(timeout=1.0)
    assert message == detail
    assert client.puzzle_detail is message

    deadline = time.monotonic() + 1.0
    while not details and time.monotonic() < deadline:
        time.sleep(0.01)
    assert details and details[-1] is message
    close_client(client)


def test_set_mode_rejects_reserved_value() -> None:
    transport = FakeTransport()
    client = open_client(transport)
    with pytest.raises(ValueError):
        client.set_mode(2)
    close_client(client)


def test_chassis_status_is_delivered_on_bt_client() -> None:
    transport = FakeTransport()
    statuses = []
    chassis_statuses = []
    client = FusaiClient(
        transport=transport,
        link=Link.BT,
        auto_heartbeat=False,
        on_status=statuses.append,
        on_chassis_status=chassis_statuses.append,
    )
    client.open()
    transport.writes.clear()

    payload = struct.pack(
        "<BBhhhHB",
        0,
        0,
        0,
        0,
        0,
        0,
        int(StatusFlags.BT_HEARTBEAT_OK | StatusFlags.CHASSIS_STOPPED),
    )
    transport.feed(encode_frame(Command.CHASSIS_STATUS, payload))

    status = client.wait_chassis_status(timeout=1.0)
    assert status.motion_state_name == "STOPPED"
    assert status.bt_heartbeat_ok
    assert status.chassis_stopped
    assert client.status is status
    assert client.gimbal_status is None
    assert statuses and statuses[-1] is status
    assert chassis_statuses and chassis_statuses[-1] is status
    close_client(client)


def test_gimbal_commands_are_rejected_on_the_bt_link() -> None:
    transport = FakeTransport()
    client = open_client(transport, link=Link.BT)

    with pytest.raises(WrongLinkError):
        client.set_target(10, 20)
    with pytest.raises(WrongLinkError):
        client.set_delta(1, 2)
    with pytest.raises(WrongLinkError):
        client.set_target_stream([(0, 0)])
    with pytest.raises(WrongLinkError):
        client.track_gimbal()
    assert transport.frames() == []
    close_client(client)


def test_chassis_commands_are_rejected_on_the_pi_link() -> None:
    transport = FakeTransport()
    client = open_client(transport, link=Link.PI)

    with pytest.raises(WrongLinkError):
        client.set_velocity(100, 0, 0)
    with pytest.raises(WrongLinkError):
        client.stop_chassis()
    assert transport.frames() == []
    close_client(client)


def test_mode_one_is_rejected_on_the_bt_link() -> None:
    transport = FakeTransport()
    client = open_client(transport, link=Link.BT)

    with pytest.raises(WrongLinkError):
        client.set_mode(Mode.TRACK_GIMBAL)
    assert transport.frames() == []
    close_client(client)


def test_release_is_allowed_on_both_links() -> None:
    for link in (Link.PI, Link.BT):
        transport = FakeTransport()
        client = open_client(transport, link=link)

        def server(data: bytes) -> None:
            for frame in FrameDecoder().feed_bytes(data):
                if frame.cmd == Command.SET_MODE:
                    transport.feed(make_ack(Command.SET_MODE, 0))

        transport.on_write = server
        assert client.release().accepted
        assert transport.frames()[-1].data == bytes([int(Mode.RELEASE)])
        close_client(client)


def test_enter_arm_mode_resets_sequence_only_on_first_entry() -> None:
    transport = FakeTransport()
    client = open_client(transport, link=Link.BT)
    mode_payloads = []
    arm_sequences = []

    def server(data: bytes) -> None:
        for frame in FrameDecoder().feed_bytes(data):
            if frame.cmd == Command.SET_MODE:
                mode_payloads.append(frame.data)
                transport.feed(make_ack(Command.SET_MODE, 0))
            elif frame.cmd == Command.SET_ARM_ANGLES:
                seq = struct.unpack("<B", frame.data[:1])[0]
                arm_sequences.append(seq)
                transport.feed(make_ack(Command.SET_ARM_ANGLES, seq))

    transport.on_write = server
    assert client.enter_arm_mode().accepted
    assert client.set_arm_angles(1, 2, 3, 4, 5).accepted
    assert client.enter_arm_mode().accepted
    assert client.set_arm_angles(6, 7, 8, 9, 10).accepted
    assert client.exit_arm_mode().accepted
    assert client.set_arm_angles(11, 12, 13, 14, 15).accepted

    assert mode_payloads == [
        bytes([int(Mode.ARM)]),
        bytes([int(Mode.ARM)]),
        bytes([int(Mode.RELEASE)]),
    ]
    assert arm_sequences == [0, 1, 0]
    close_client(client)


def test_arm_commands_are_rejected_on_the_pi_link() -> None:
    transport = FakeTransport()
    client = open_client(transport, link=Link.PI)

    with pytest.raises(WrongLinkError):
        client.set_arm_angles(1, 2, 3, 4, 5)
    with pytest.raises(WrongLinkError):
        client.get_arm_positions()
    with pytest.raises(WrongLinkError):
        client.enter_arm_mode()
    assert transport.frames() == []
    close_client(client)


def test_set_arm_angles_uses_last_target_and_reports_clamped() -> None:
    transport = FakeTransport()
    client = open_client(transport, link=Link.BT)
    payloads = []

    def server(data: bytes) -> None:
        for frame in FrameDecoder().feed_bytes(data):
            if frame.cmd != Command.SET_ARM_ANGLES:
                continue
            payloads.append(frame.data)
            seq = struct.unpack("<B", frame.data[:1])[0]
            flags = int(AckFlags.ACCEPTED)
            if len(payloads) == 2:
                flags |= int(AckFlags.CLAMPED)
            transport.feed(make_ack(Command.SET_ARM_ANGLES, seq, flags))

    transport.on_write = server
    assert not client.set_arm_angles(10, 20, 30, 40, 50).clamped
    assert client.set_arm_angles(gripper=60).clamped
    assert client.set_arm_angles().accepted

    assert struct.unpack("<Bhhhhh", payloads[0]) == (0, 10, 20, 30, 40, 50)
    assert struct.unpack("<Bhhhhh", payloads[1]) == (1, 10, 20, 30, 40, 60)
    assert struct.unpack("<Bhhhhh", payloads[2]) == (2, 10, 20, 30, 40, 60)
    close_client(client)


def test_set_arm_angles_requires_all_five_without_history() -> None:
    transport = FakeTransport()
    client = open_client(transport, link=Link.BT)

    with pytest.raises(ValueError, match="all five arm angles"):
        client.set_arm_angles(gripper=10)
    with pytest.raises(ValueError, match="all five arm angles"):
        client.set_arm_angles()
    assert transport.frames() == []
    close_client(client)


def test_set_arm_angles_rejects_non_int16_before_write() -> None:
    transport = FakeTransport()
    client = open_client(transport, link=Link.BT)

    with pytest.raises(ValueError):
        client.set_arm_angles(0, 0, 0, 0, 0x8000)
    assert transport.frames() == []
    close_client(client)


def test_get_arm_positions_returns_the_next_status_frame() -> None:
    transport = FakeTransport()
    client = open_client(transport, link=Link.BT)

    transport.feed(make_arm_status((1, 2, 3, 4, 5)))
    stale = client.wait_arm_status(timeout=1.0)
    assert stale.yaw == 1

    def server(data: bytes) -> None:
        for frame in FrameDecoder().feed_bytes(data):
            if frame.cmd == Command.GET_ARM_POSITIONS:
                transport.feed(make_arm_status((9, 8, 7, 6, 5)))

    transport.on_write = server
    status = client.get_arm_positions(timeout=1.0)
    assert status.yaw == 9
    assert status.joint1 == 8
    assert status.joint2 == 7
    assert status.joint3 == 6
    assert status.gripper == 5
    assert client.arm_status is status

    frames = transport.frames()
    assert frames[-1].cmd == Command.GET_ARM_POSITIONS
    assert frames[-1].data == b""
    close_client(client)


def test_get_arm_positions_timeout_reports_command_and_sequence() -> None:
    transport = FakeTransport()
    client = open_client(
        transport, link=Link.BT, command_timeout=0.05, retries=0
    )

    with pytest.raises(CommandTimeout) as info:
        client.get_arm_positions()
    assert info.value.command == int(Command.GET_ARM_POSITIONS)
    assert info.value.seq == 0
    assert info.value.attempts == 1
    close_client(client)


def test_arm_status_notifies_waiter_callback_and_remembered_target() -> None:
    transport = FakeTransport()
    statuses = []
    client = FusaiClient(
        transport=transport,
        link=Link.BT,
        auto_heartbeat=False,
        on_arm_status=statuses.append,
    )
    client.open()
    transport.writes.clear()

    transport.feed(make_arm_status((11, 22, 33, 44, 55)))
    status = client.wait_arm_status(timeout=1.0)
    assert isinstance(status, ArmStatus)
    assert status.arm_state_name == "ACTIVE"
    assert status.owner_name == "ARM"
    assert status.heartbeat_ok
    assert not status.not_commanded
    assert client.arm_status is status

    deadline = time.monotonic() + 1.0
    while not statuses and time.monotonic() < deadline:
        time.sleep(0.01)
    assert statuses and statuses[-1] is status

    payloads = []

    def server(data: bytes) -> None:
        for frame in FrameDecoder().feed_bytes(data):
            if frame.cmd == Command.SET_ARM_ANGLES:
                payloads.append(frame.data)
                seq = struct.unpack("<B", frame.data[:1])[0]
                transport.feed(make_ack(Command.SET_ARM_ANGLES, seq))

    transport.on_write = server
    client.set_arm_angles(gripper=66)
    assert struct.unpack("<Bhhhhh", payloads[0]) == (0, 11, 22, 33, 44, 66)
    close_client(client)


def test_not_commanded_arm_status_is_not_remembered_as_target() -> None:
    transport = FakeTransport()
    client = open_client(transport, link=Link.BT)

    transport.feed(
        make_arm_status(
            (0, 0, 0, 0, 0),
            flags=int(StatusFlags.BT_HEARTBEAT_OK | StatusFlags.ARM_NOT_COMMANDED),
        )
    )
    status = client.wait_arm_status(timeout=1.0)
    assert status.not_commanded

    # The firmware's reset zeros say nothing about where the arm is, so a
    # partial command must not reuse them as the other four targets.
    transport.writes.clear()
    with pytest.raises(ValueError):
        client.set_arm_angles(gripper=10)
    assert transport.writes == []

    payloads = []

    def server(data: bytes) -> None:
        for frame in FrameDecoder().feed_bytes(data):
            if frame.cmd == Command.SET_ARM_ANGLES:
                payloads.append(frame.data)
                seq = struct.unpack("<B", frame.data[:1])[0]
                transport.feed(make_ack(Command.SET_ARM_ANGLES, seq))

    transport.on_write = server
    client.set_arm_angles(1, 2, 3, 4, 5)
    assert struct.unpack("<Bhhhhh", payloads[0]) == (0, 1, 2, 3, 4, 5)
    close_client(client)


def test_arm_busy_keeps_candidate_sequence() -> None:
    transport = FakeTransport()
    client = open_client(transport, link=Link.BT)
    sequences = []

    def server(data: bytes) -> None:
        for frame in FrameDecoder().feed_bytes(data):
            if frame.cmd != Command.SET_ARM_ANGLES:
                continue
            seq = struct.unpack("<B", frame.data[:1])[0]
            sequences.append(seq)
            if len(sequences) == 1:
                transport.feed(make_busy(Command.SET_ARM_ANGLES, seq, int(Owner.ARM)))
            else:
                transport.feed(make_ack(Command.SET_ARM_ANGLES, seq))

    transport.on_write = server
    with pytest.raises(BusyError) as info:
        client.set_arm_angles(1, 2, 3, 4, 5)
    assert info.value.owner == int(Owner.ARM)
    assert client.set_arm_angles(1, 2, 3, 4, 5).accepted
    assert sequences == [0, 0]
    close_client(client)


def test_arm_timeout_blocks_until_exit_arm_mode() -> None:
    transport = FakeTransport()
    client = open_client(
        transport, link=Link.BT, command_timeout=0.05, retries=0
    )
    arm_sequences = []
    respond_arm = [False]

    def server(data: bytes) -> None:
        for frame in FrameDecoder().feed_bytes(data):
            if frame.cmd == Command.SET_MODE:
                transport.feed(make_ack(Command.SET_MODE, 0))
            elif frame.cmd == Command.SET_ARM_ANGLES:
                seq = struct.unpack("<B", frame.data[:1])[0]
                arm_sequences.append(seq)
                if respond_arm[0]:
                    transport.feed(make_ack(Command.SET_ARM_ANGLES, seq))

    transport.on_write = server
    with pytest.raises(CommandTimeout) as info:
        client.set_arm_angles(1, 2, 3, 4, 5)
    assert info.value.command == int(Command.SET_ARM_ANGLES)
    with pytest.raises(SequenceUnknownError):
        client.set_arm_angles(1, 2, 3, 4, 5)

    respond_arm[0] = True
    client.exit_arm_mode()
    assert client.set_arm_angles(6, 7, 8, 9, 10).accepted
    assert arm_sequences == [0, 0]
    close_client(client)


def test_release_on_bt_resets_chassis_and_arm_sequences() -> None:
    transport = FakeTransport()
    client = open_client(transport, link=Link.BT)
    velocity_sequences = []
    arm_sequences = []

    def server(data: bytes) -> None:
        for frame in FrameDecoder().feed_bytes(data):
            if frame.cmd == Command.SET_MODE:
                transport.feed(make_ack(Command.SET_MODE, 0))
            elif frame.cmd == Command.SET_VELOCITY:
                seq = struct.unpack("<B", frame.data[:1])[0]
                velocity_sequences.append(seq)
                transport.feed(
                    make_ack_motion(
                        seq,
                        0,
                        int(AckMotionFlags.ACCEPTED | AckMotionFlags.STOPPED),
                    )
                )
            elif frame.cmd == Command.SET_ARM_ANGLES:
                seq = struct.unpack("<B", frame.data[:1])[0]
                arm_sequences.append(seq)
                transport.feed(make_ack(Command.SET_ARM_ANGLES, seq))

    transport.on_write = server
    client.enter_arm_mode()
    client.set_arm_angles(1, 1, 1, 1, 1)
    client.set_velocity(100, 0, 0)
    client.release()
    client.set_velocity(0, 0, 0)
    client.set_arm_angles(2, 2, 2, 2, 2)

    assert velocity_sequences == [0, 0]
    assert arm_sequences == [0, 0]
    close_client(client)


def test_emergency_stop_blocks_arm_until_release() -> None:
    transport = FakeTransport()
    client = open_client(transport, link=Link.BT)

    client.emergency_stop()
    with pytest.raises(SequenceUnknownError):
        client.set_arm_angles(1, 2, 3, 4, 5)
    assert transport.frames()[-1].cmd == Command.SET_MODE
    assert transport.frames()[-1].data == bytes([int(Mode.EMERGENCY_STOP)])
    close_client(client)
