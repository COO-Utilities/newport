# coding=utf-8
"""Tests for the SMC100PP stage controller driver, run against a fake socket."""

import errno
import socket

import pytest

import smc100pp
from smc100pp import StageController


class FakeSocket:
    """Stand-in for a TCP socket to a daisy chain of SMC100PP controllers.

    Each sent command is recorded in ``sent`` (decoded, without the line
    terminator).  Query commands queue a reply formatted like the real
    controller's, which ``recv`` then hands back.
    """

    def __init__(self, num_stages=2):
        stages = range(1, num_stages + 1)
        # TS state code per stage; a list is consumed one code per TS query,
        # and its last code is repeated once the list runs out
        self.states = {s: "33" for s in stages}
        self.positions = {s: 0.0 for s in stages}
        self.errors = {s: "@" for s in stages}
        self.limits = {s: (-3600, 3600) for s in stages}
        self.sent = []
        self.buffer = bytearray()
        self.blocking = True
        self.timeout = None
        self.closed = False
        self.connect_error = None
        self.send_error = None
        self.shutdown_error = None
        self.connected_to = None
        # replies for commands that are not otherwise simulated
        self.extra_replies = {}

    # socket API -------------------------------------------------------
    def connect(self, address):
        """Record the address, or raise the configured error."""
        if self.connect_error is not None:
            raise self.connect_error
        self.connected_to = address

    def setblocking(self, flag):
        """Track blocking mode."""
        self.blocking = flag

    def settimeout(self, value):
        """Track the timeout."""
        self.timeout = value

    def shutdown(self, how):
        """Raise the configured error, if any."""
        if self.shutdown_error is not None:
            raise self.shutdown_error

    def close(self):
        """Mark the socket closed."""
        self.closed = True

    def send(self, data):
        """Record the command and queue the controller's reply."""
        if self.send_error is not None:
            raise self.send_error
        text = data.decode("utf-8")
        assert text.endswith("\r\n"), f"command not CRLF terminated: {text!r}"
        command = text[:-2]
        self.sent.append(command)
        self._respond(command)
        return len(data)

    def recv(self, size):
        """Pop up to ``size`` queued bytes; raise if non-blocking and empty."""
        if not self.buffer and not self.blocking:
            raise BlockingIOError
        chunk = bytes(self.buffer[:size])
        del self.buffer[:size]
        return chunk

    # helpers ----------------------------------------------------------
    def queue(self, text):
        """Queue raw reply text."""
        self.buffer += text.encode("utf-8")

    def _state(self, stage):
        state = self.states[stage]
        if isinstance(state, list):
            return state.pop(0) if len(state) > 1 else state[0]
        return state

    def _respond(self, command):
        stage = int(command[0])
        code = command[1:3]
        args = command[3:]
        if command in self.extra_replies:
            self.queue(self.extra_replies[command])
        elif code == "TS":
            self.queue(f"{stage}TS0000{self._state(stage)}\r\n")
        elif code == "TP":
            self.queue(f"{stage}TP{self.positions[stage]}\r\n")
        elif code == "TE":
            self.queue(f"{stage}TE{self.errors[stage]}\r\n")
        elif code in ("SL", "SR") and args == "?":
            index = 0 if code == "SL" else 1
            self.queue(f"{stage}{code}{self.limits[stage][index]}\r\n")
        elif code == "ZT":
            self.queue(f"{stage}AC80\r\n{stage}BA0\r\n{stage}VA8\r\n{stage}PW0\r\n")


@pytest.fixture(name="clock")
def fixture_clock(monkeypatch):
    """Replace time.sleep/time.time with a fake clock that sleep advances."""

    class Clock:
        """Fake monotonic clock."""

        def __init__(self):
            self.now = 1000.0
            self.sleeps = []

        def time(self):
            """Current fake time."""
            return self.now

        def sleep(self, seconds):
            """Advance the fake time instead of sleeping."""
            self.sleeps.append(seconds)
            self.now += seconds

    clock = Clock()
    monkeypatch.setattr(smc100pp.time, "sleep", clock.sleep)
    monkeypatch.setattr(smc100pp.time, "time", clock.time)
    return clock


@pytest.fixture(name="fake")
def fixture_fake():
    """A fake socket for a two-stage chain."""
    return FakeSocket()


@pytest.fixture(name="ctrl")
def fixture_ctrl(fake, clock):  # pylint: disable=unused-argument
    """A connected controller with stage limits of +/-3600 deg."""
    controller = StageController(log=False)
    controller.socket = fake
    controller._set_connected(True)  # pylint: disable=protected-access
    controller.current_limits = [(0.0, 0.0), (-3600, 3600), (-3600, 3600)]
    return controller


# construction ---------------------------------------------------------

def test_defaults():
    """A new controller is disconnected with zeroed per-stage state."""
    controller = StageController(log=False)
    assert not controller.is_connected()
    assert not controller.is_initialized()
    assert controller.socket is None
    assert controller.num_stages == 2
    assert controller.move_rate == 5.0
    # index 0 is unused; stages are numbered from 1
    assert controller.current_position == [0.0, 0.0, 0.0]
    assert controller.current_limits == [(0.0, 0.0)] * 3


def test_custom_stage_count():
    """Per-stage lists are sized to num_stages + 1."""
    controller = StageController(num_stages=4, move_rate=2.5, log=False)
    assert controller.num_stages == 4
    assert controller.move_rate == 2.5
    assert len(controller.current_position) == 5
    assert len(controller.current_limits) == 5


def test_stubs():
    """Loop methods are stubs for a stepper controller."""
    controller = StageController(log=False)
    assert controller.close_loop()
    assert controller.is_loop_closed()


# connect / disconnect -------------------------------------------------

def test_connect(monkeypatch, fake):
    """A good connection is recorded and the input buffer drained."""
    fake.queue("stale bytes")
    monkeypatch.setattr(smc100pp.socket, "socket", lambda *args: fake)
    controller = StageController(log=False)
    controller.connect("192.168.1.10", 4001)
    assert controller.is_connected()
    assert fake.connected_to == ("192.168.1.10", 4001)
    assert not fake.buffer
    assert fake.blocking


def test_connect_already_connected(monkeypatch, fake):
    """EISCONN counts as a successful connection."""
    fake.connect_error = OSError(errno.EISCONN, "already connected")
    monkeypatch.setattr(smc100pp.socket, "socket", lambda *args: fake)
    controller = StageController(log=False)
    controller.connect("192.168.1.10", 4001)
    assert controller.is_connected()


def test_connect_refused(monkeypatch, fake):
    """Any other OSError leaves the controller disconnected without raising."""
    fake.connect_error = ConnectionRefusedError(errno.ECONNREFUSED, "refused")
    monkeypatch.setattr(smc100pp.socket, "socket", lambda *args: fake)
    controller = StageController(log=False)
    controller.connect("192.168.1.10", 4001)
    assert not controller.is_connected()
    assert controller.status == -1
    assert "Connection error" in controller.status_string


def test_connect_refused_real_socket():
    """A refused connection over a real socket is reported, not raised."""
    # find a free local port, then close it so nothing is listening there
    with socket.socket(socket.AF_INET, socket.SOCK_STREAM) as probe:
        probe.bind(("127.0.0.1", 0))
        port = probe.getsockname()[1]
    controller = StageController(log=False)
    controller.connect("127.0.0.1", port)
    assert not controller.is_connected()
    assert "Connection error" in controller.status_string


@pytest.mark.parametrize("host, port", [
    ("192.168.1.10", "4001"),
    (None, 4001),
    (12345, 4001),
])
def test_connect_invalid_params(monkeypatch, host, port):
    """Bad host/port types are rejected before a socket is created."""
    def no_socket(*args):
        raise AssertionError("socket should not be created")
    monkeypatch.setattr(smc100pp.socket, "socket", no_socket)
    controller = StageController(log=False)
    controller.connect(host, port)
    assert not controller.is_connected()
    assert controller.socket is None


def test_disconnect(ctrl, fake):
    """Disconnecting closes and drops the socket."""
    ctrl.disconnect()
    assert not ctrl.is_connected()
    assert fake.closed
    assert ctrl.socket is None


def test_disconnect_when_not_connected():
    """Disconnecting twice only warns."""
    controller = StageController(log=False)
    controller.disconnect()
    assert not controller.is_connected()
    assert "Already disconnected" in controller.status_string


def test_disconnect_error(ctrl, fake):
    """A socket error during shutdown still leaves the controller disconnected."""
    fake.shutdown_error = OSError(errno.ENOTCONN, "not connected")
    ctrl.disconnect()
    assert not ctrl.is_connected()
    assert ctrl.socket is None


# low-level I/O ----------------------------------------------------------

def test_clear_socket(ctrl, fake):
    """_clear_socket drains everything and restores blocking mode."""
    fake.queue("x" * 5000)
    ctrl._clear_socket()  # pylint: disable=protected-access
    assert not fake.buffer
    assert fake.blocking


def test_clear_socket_without_socket():
    """_clear_socket is a no-op with no socket."""
    controller = StageController(log=False)
    controller._clear_socket()  # pylint: disable=protected-access


def test_read_from_controller(ctrl, fake):
    """read_from_controller returns pending data, or '' when there is none."""
    fake.queue("1TS000033\r\n")
    assert ctrl.read_from_controller() == "1TS000033\r\n"
    assert ctrl.read_from_controller() == ""
    assert fake.blocking


def test_read_params_waits_for_pw0(ctrl, fake):
    """_read_params keeps reading until the PW0 terminator arrives."""
    fake.queue("1AC80\r\n1BA0\r\n1PW0\r\n")
    params = ctrl._read_params()  # pylint: disable=protected-access
    assert params.endswith("1PW0\r\n")
    assert "1AC80" in params


def test_read_params_gives_up(ctrl, fake):
    """_read_params returns what it has if PW0 never arrives."""
    fake.queue("1AC80\r\n")
    params = ctrl._read_params()  # pylint: disable=protected-access
    assert params == "1AC80\r\n"
    assert "ZT command timed out" in ctrl.status_string


# command validation -----------------------------------------------------

@pytest.mark.parametrize("stage_id, valid", [
    (0, False), (1, True), (2, True), (3, False), (-1, False),
])
def test_verify_stage_id(ctrl, stage_id, valid):
    """Stage ids run from 1 to num_stages."""
    assert ctrl._verify_stage_id(stage_id) is valid  # pylint: disable=protected-access


@pytest.mark.parametrize("command", StageController.controller_commands)
def test_verify_known_commands(ctrl, command):
    """Every listed controller command is accepted."""
    assert ctrl._verify_send_command(command, 1)  # pylint: disable=protected-access


def test_verify_command_case_and_whitespace(ctrl):
    """Commands are matched case-insensitively, ignoring trailing whitespace."""
    assert ctrl._verify_send_command("tp ", 1)  # pylint: disable=protected-access


def test_verify_unknown_command(ctrl):
    """Unknown commands are rejected unless flagged custom."""
    # pylint: disable=protected-access
    assert not ctrl._verify_send_command("VA", 1)
    assert ctrl._verify_send_command("VA", 1, custom_command=True)


def test_verify_bad_stage(ctrl):
    """A bad stage id is rejected even for a known command."""
    assert not ctrl._verify_send_command("TP", 3)  # pylint: disable=protected-access


def test_verify_not_connected():
    """Nothing can be sent while disconnected."""
    controller = StageController(log=False)
    assert not controller._verify_send_command("TP", 1)  # pylint: disable=protected-access


# sending ----------------------------------------------------------------

def test_send_command_format(ctrl, fake):
    """Commands are prefixed with the stage id and CRLF terminated."""
    assert ctrl._send_command("OR", stage_id=2)  # pylint: disable=protected-access
    assert fake.sent == ["2OR"]
    assert fake.timeout == 30


def test_send_command_with_parameters(ctrl, fake):
    """Parameter commands get their parameters appended."""
    assert ctrl._send_command("PA", parameters=[12.5], stage_id=1)  # pylint: disable=protected-access
    assert fake.sent == ["1PA12.5"]


def test_send_command_ignores_parameters_for_plain_commands(ctrl, fake):
    """Parameters are dropped for commands that do not take them."""
    assert ctrl._send_command("OR", parameters=[5], stage_id=1)  # pylint: disable=protected-access
    assert fake.sent == ["1OR"]


def test_send_command_rejected(ctrl, fake):
    """An invalid command is not sent."""
    assert not ctrl._send_command("XX", stage_id=1)  # pylint: disable=protected-access
    assert not fake.sent


def test_send_command_socket_error(ctrl, fake):
    """A socket error while sending is reported as failure."""
    fake.send_error = socket.error("broken pipe")
    assert not ctrl._send_command("TP", stage_id=1)  # pylint: disable=protected-access
    assert "Socket error" in ctrl.status_string


def test_send_serial_command_not_connected():
    """_send_serial_command refuses to send while disconnected."""
    controller = StageController(log=False)
    assert not controller._send_serial_command(1, "TP")  # pylint: disable=protected-access


# state and errors -------------------------------------------------------

@pytest.mark.parametrize("code", sorted(StageController.msg))
def test_get_state(ctrl, fake, code):
    """Every known state code is translated."""
    fake.states[1] = code
    assert ctrl.get_state(1) == StageController.msg[code]
    assert fake.sent == ["1TS"]


def test_get_state_unknown(ctrl, fake):
    """Unknown state codes are reported as such."""
    fake.states[1] = "99"
    assert ctrl.get_state(1) == "Unknown state"


def test_get_state_not_connected():
    """get_state returns 'ERROR' when the command cannot be sent."""
    controller = StageController(log=False)
    assert controller.get_state(1) == "ERROR"


@pytest.mark.parametrize("code", sorted(StageController.error))
def test_get_last_error(ctrl, fake, code):
    """Every known error code is translated."""
    fake.errors[2] = code
    assert ctrl.get_last_error(2) == StageController.error[code]
    assert fake.sent == ["2TE"]


def test_get_last_error_unknown(ctrl, fake):
    """Unknown error codes are reported as such."""
    fake.errors[1] = "Z"
    assert ctrl.get_last_error(1) == "Unknown error"


def test_get_last_error_not_connected():
    """get_last_error returns 'ERROR' when the command cannot be sent."""
    controller = StageController(log=False)
    assert controller.get_last_error(1) == "ERROR"


@pytest.mark.parametrize("code, homed", [
    ("0A", False), ("0B", False), ("1E", True), ("28", True),
    ("32", True), ("33", True), ("3C", True),
])
def test_is_homed(ctrl, fake, code, homed):
    """Only NOT REFERENCED states count as un-homed."""
    fake.states[1] = code
    assert ctrl.is_homed(1) is homed


def test_is_homed_not_connected():
    """is_homed is False when the state cannot be read."""
    controller = StageController(log=False)
    assert not controller.is_homed(1)


# position and limits ----------------------------------------------------

def test_get_pos(ctrl, fake):
    """get_pos parses the reply and caches it per stage."""
    fake.positions[2] = -45.25
    assert ctrl.get_pos(2) == -45.25
    assert ctrl.current_position[2] == -45.25
    assert ctrl.current_position[1] == 0.0
    assert fake.sent == ["2TP"]


def test_get_pos_not_connected():
    """get_pos returns None when the command cannot be sent."""
    controller = StageController(log=False)
    assert controller.get_pos(1) is None


def test_get_limits(ctrl, fake):
    """get_limits queries SL? and SR? for every stage and caches the result."""
    fake.limits[1] = (-10, 20)
    fake.limits[2] = (-30, 40)
    assert ctrl.get_limits() == {"1": (-10, 20), "2": (-30, 40)}
    assert ctrl.current_limits[1] == (-10, 20)
    assert ctrl.current_limits[2] == (-30, 40)
    assert fake.sent == ["1SL?", "1SR?", "2SL?", "2SR?"]


def test_get_limits_not_connected():
    """get_limits returns an empty dict when nothing can be sent."""
    controller = StageController(log=False)
    assert not controller.get_limits()


def test_initialize(ctrl, fake):
    """initialize reads limits and positions for every stage."""
    fake.positions = {1: 10.0, 2: 20.0}
    assert ctrl.initialize()
    assert ctrl.is_initialized()
    assert ctrl.current_position[1:] == [10.0, 20.0]
    assert ctrl.current_limits[1:] == [(-3600, 3600), (-3600, 3600)]


# move verification ------------------------------------------------------

def test_verify_move_state_ok(ctrl):
    """A READY stage moving within limits is allowed."""
    assert ctrl._verify_move_state(1, 100.0)  # pylint: disable=protected-access


def test_verify_move_state_not_ready(ctrl, fake):
    """A stage that is not READY cannot move."""
    fake.states[1] = "28"
    assert not ctrl._verify_move_state(1, 100.0)  # pylint: disable=protected-access


@pytest.mark.parametrize("position, allowed", [
    (-3600, True), (3600, True), (-3600.1, False), (3600.1, False),
])
def test_verify_move_state_absolute_limits(ctrl, position, allowed):
    """Absolute targets are checked against the cached limits, inclusive."""
    assert ctrl._verify_move_state(1, position) is allowed  # pylint: disable=protected-access


def test_verify_move_state_relative_limits(ctrl):
    """Relative moves are checked from the current position."""
    # pylint: disable=protected-access
    ctrl.current_position[1] = 3500.0
    assert ctrl._verify_move_state(1, 100.0, move_type="relative")
    assert not ctrl._verify_move_state(1, 100.1, move_type="relative")
    # the same offset as an absolute target is fine
    assert ctrl._verify_move_state(1, 100.1)


def test_verify_move_state_missing_args(ctrl, fake):
    """Missing position or stage id is rejected without talking to the stage."""
    # pylint: disable=protected-access
    assert not ctrl._verify_move_state(None, 1.0)
    assert not ctrl._verify_move_state(1, None)
    assert not fake.sent


# absolute moves ---------------------------------------------------------

def test_move_abs(ctrl, fake):
    """A non-blocking absolute move sends PA and updates the cached position."""
    assert ctrl.move_abs(position=90.0, stage_id=2)
    assert fake.sent == ["2TS", "2PA90.0"]
    assert ctrl.current_position[2] == 90.0


def test_move_abs_requires_arguments(ctrl, fake):
    """move_abs needs both position and stage id."""
    assert not ctrl.move_abs(position=90.0)
    assert not ctrl.move_abs(stage_id=1)
    assert not fake.sent


def test_move_abs_out_of_limits(ctrl, fake):
    """An out-of-range target is never sent."""
    assert not ctrl.move_abs(position=4000.0, stage_id=1)
    assert "1PA4000.0" not in fake.sent
    assert ctrl.current_position[1] == 0.0


def test_move_abs_not_ready(ctrl, fake):
    """A stage that is not READY is not moved."""
    fake.states[1] = "0A"
    assert not ctrl.move_abs(position=10.0, stage_id=1)
    assert fake.sent == ["1TS"]


def test_move_abs_send_fails(ctrl, fake):
    """If the PA command fails to send, the cached position is unchanged."""
    original_send = fake.send

    def fail_on_move(data):
        if b"PA" in data:
            raise socket.error("broken pipe")
        return original_send(data)

    fake.send = fail_on_move
    assert not ctrl.move_abs(position=10.0, stage_id=1)
    assert ctrl.current_position[1] == 0.0


def test_move_abs_blocking(ctrl, fake):
    """A blocking move polls TS until a READY code comes back."""
    fake.states[1] = ["33", "28", "28", "33"]
    assert ctrl.move_abs(position=10.0, stage_id=1, blocking=True)
    assert fake.sent == ["1TS", "1PA10.0", "1TS", "1TS", "1TS"]
    assert ctrl.current_position[1] == 10.0


def test_move_abs_blocking_timeout(ctrl, fake, clock):
    """A blocking move that never finishes fails and leaves the position alone."""
    fake.states[1] = ["33", "28"]
    start = clock.now
    assert not ctrl.move_abs(position=10.0, stage_id=1, blocking=True)
    assert ctrl.current_position[1] == 0.0
    # 10 deg at 5 deg/s is 2 s, so the 5 s minimum timeout applies
    assert clock.now - start == pytest.approx(5.0, abs=0.2)


def test_move_abs_blocking_timeout_scales_with_distance(ctrl, fake, clock):
    """The blocking timeout is distance / move_rate when that exceeds 5 s."""
    fake.states[1] = ["33", "28"]
    start = clock.now
    assert not ctrl.move_abs(position=100.0, stage_id=1, blocking=True)
    assert clock.now - start == pytest.approx(20.0, abs=0.2)


def test_set_pos_is_absolute_move(ctrl, fake):
    """set_pos is an alias for a non-blocking absolute move."""
    assert ctrl.set_pos(45.0, stage=1)
    assert "1PA45.0" in fake.sent
    assert ctrl.current_position[1] == 45.0


# relative moves ---------------------------------------------------------

def test_move_rel(ctrl, fake):
    """A relative move sends PR and accumulates the cached position."""
    ctrl.current_position[1] = 10.0
    assert ctrl.move_rel(position=5.0, stage_id=1)
    assert ctrl.move_rel(position=-2.5, stage_id=1)
    assert fake.sent == ["1TS", "1PR5.0", "1TS", "1PR-2.5"]
    assert ctrl.current_position[1] == 12.5


def test_move_rel_requires_arguments(ctrl, fake):
    """move_rel needs both position and stage id."""
    assert not ctrl.move_rel(position=5.0)
    assert not ctrl.move_rel(stage_id=1)
    assert not fake.sent


def test_move_rel_out_of_limits(ctrl, fake):
    """A relative move past a limit is never sent."""
    ctrl.current_position[1] = -3590.0
    assert not ctrl.move_rel(position=-20.0, stage_id=1)
    assert not any("PR" in cmd for cmd in fake.sent)
    assert ctrl.current_position[1] == -3590.0


def test_move_rel_blocking(ctrl, fake):
    """A blocking relative move waits for READY."""
    fake.states[2] = ["33", "28", "33"]
    assert ctrl.move_rel(position=15.0, stage_id=2, blocking=True)
    assert ctrl.current_position[2] == 15.0


def test_move_rel_blocking_timeout(ctrl, fake):
    """A blocking relative move that never finishes fails."""
    fake.states[1] = ["33", "28"]
    assert not ctrl.move_rel(position=15.0, stage_id=1, blocking=True)
    assert ctrl.current_position[1] == 0.0


# blocking read ----------------------------------------------------------

@pytest.mark.parametrize("code", StageController.end_code_list
                         + StageController.not_ref_list)
def test_read_blocking_done_codes(ctrl, fake, code):
    """READY and NOT REFERENCED codes end the wait successfully."""
    fake.states[1] = code
    assert ctrl._read_blocking(stage_id=1, timeout=5)  # pylint: disable=protected-access


def test_read_blocking_bad_reply(ctrl, fake):
    """A malformed TS reply aborts the wait."""
    fake.extra_replies["1TS"] = "garbage\r\n"
    assert not ctrl._read_blocking(stage_id=1, timeout=5)  # pylint: disable=protected-access
    assert "Bad 1TS return" in ctrl.status_string


def test_read_blocking_timeout(ctrl, fake):
    """Staying in MOVING past the timeout fails and reports the final state."""
    fake.states[1] = "28"
    assert not ctrl._read_blocking(stage_id=1, timeout=2)  # pylint: disable=protected-access
    assert "MOVING" in ctrl.status_string


# homing -----------------------------------------------------------------

def test_home(ctrl, fake):
    """Homing sends OR and polls until READY from HOMING."""
    fake.states[1] = ["0A", "1E", "1E", "32"]
    assert ctrl.home(stage_id=1)
    assert fake.sent == ["1TS", "1OR", "1TS", "1TS", "1TS"]


def test_home_when_already_homed(ctrl, fake):
    """Homing an already homed stage still homes it."""
    fake.states[1] = ["33", "1E", "32"]
    assert ctrl.home(stage_id=1)
    assert "1OR" in fake.sent


def test_home_timeout(ctrl, fake):
    """Homing gives up after ``timeout`` polls."""
    fake.states[1] = ["0A", "1E"]
    assert not ctrl.home(stage_id=1, timeout=3)
    assert fake.sent.count("1TS") == 4
    assert "timed out" in ctrl.status_string


def test_home_bad_stage(ctrl, fake):
    """Homing a stage that is not in the chain fails without sending OR."""
    assert not ctrl.home(stage_id=3)
    assert not fake.sent


def test_home_lost_connection(ctrl, fake):
    """If the state cannot be read mid-home, homing fails."""
    original_send = fake.send

    def disconnect_after_or(data):
        result = original_send(data)
        if b"OR" in data:
            ctrl._set_connected(False)  # pylint: disable=protected-access
        return result

    fake.send = disconnect_after_or
    assert not ctrl.home(stage_id=1)


# stop / reset / params --------------------------------------------------

def test_stop_without_reply(ctrl, fake):
    """stop does not wait for a reply to ST; it polls the state instead."""
    assert ctrl.stop(stage_id=2) == "READY from MOVING."
    assert fake.sent == ["2ST", "2TS", "2TS"]


def test_stop_waits_for_deceleration(ctrl, fake):
    """stop keeps polling while the stage is still MOVING."""
    fake.states[1] = ["28", "28", "28", "33"]
    assert ctrl.stop(stage_id=1) == "READY from MOVING."
    assert fake.sent == ["1ST"] + ["1TS"] * 5


def test_stop_during_homing(ctrl, fake):
    """Stopping a home search ends in NOT REFERENCED, which counts as stopped."""
    fake.states[1] = ["1E", "0B"]
    assert ctrl.stop(stage_id=1) == "NOT REFERENCED from HOMING."


def test_stop_timeout(ctrl, fake, clock):
    """If the stage never stops, stop gives up and returns the last state."""
    fake.states[1] = "28"
    start = clock.now
    assert ctrl.stop(stage_id=1, timeout=2) == "MOVING."
    assert clock.now - start == pytest.approx(2.0, abs=0.2)
    assert "did not stop" in ctrl.status_string


def test_stop_discards_unexpected_reply(ctrl, fake):
    """Stray output after ST is dropped rather than misread as the state."""
    fake.extra_replies["1ST"] = "1TS00000A\r\n"
    assert ctrl.stop(stage_id=1) == "READY from MOVING."
    assert fake.sent == ["1ST", "1TS", "1TS"]
    assert not fake.buffer


def test_stop_bad_stage(ctrl, fake):
    """Stopping a stage that is not in the chain sends nothing."""
    assert ctrl.stop(stage_id=3) == "ERROR"
    assert not fake.sent


def test_stop_not_connected():
    """stop returns 'ERROR' when the command cannot be sent."""
    controller = StageController(log=False)
    assert controller.stop(1) == "ERROR"


def test_reset(ctrl, fake, clock):
    """reset sends RS, waits, and drains whatever the controller printed."""
    fake.extra_replies["1RS"] = "boot banner\r\n"
    assert ctrl.reset(1)
    assert fake.sent == ["1RS"]
    assert 2.0 in clock.sleeps
    assert not fake.buffer


def test_reset_not_connected():
    """reset fails when the command cannot be sent."""
    controller = StageController(log=False)
    assert not controller.reset(1)


def test_get_params(ctrl, fake, capsys):
    """get_params prints each parameter except the PW framing."""
    assert ctrl.get_params(1)
    assert fake.sent == ["1ZT"]
    assert capsys.readouterr().out.split() == ["1AC80", "1BA0", "1VA8"]


def test_get_params_quiet(ctrl, capsys):
    """quiet=True suppresses the printout."""
    assert ctrl.get_params(1, quiet=True)
    assert capsys.readouterr().out == ""


def test_get_params_not_connected():
    """get_params fails when the command cannot be sent."""
    controller = StageController(log=False)
    assert not controller.get_params(1)


# move rate --------------------------------------------------------------

def test_move_rate():
    """Move rate must be positive."""
    controller = StageController(log=False)
    assert controller.get_move_rate()["data"] == 5.0
    assert controller.set_move_rate(10.0)
    assert controller.get_move_rate()["data"] == 10.0
    assert not controller.set_move_rate(0)
    assert not controller.set_move_rate(-1.0)
    assert controller.move_rate == 10.0


# manual mode ------------------------------------------------------------

def test_run_manually(ctrl, fake, monkeypatch, capsys):
    """run_manually sends each typed command until an empty line."""
    commands = iter(["TP", "VA?", ""])
    monkeypatch.setattr("builtins.input", lambda prompt="": next(commands))
    fake.positions[1] = 7.5
    fake.extra_replies["1VA?"] = "1VA8\r\n"
    ctrl.run_manually(stage_id=1)
    assert fake.sent == ["1TP", "1VA?"]
    out = capsys.readouterr().out
    assert "1TP7.5" in out
    assert "1VA8" in out
