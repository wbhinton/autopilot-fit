"""The ArduPilot link against a scripted connection (SYS-LNK-001, SYS-LNK-002)."""

from collections.abc import Callable
from types import SimpleNamespace
from typing import Any

import pytest

from adapters.ardupilot.link import Link
from adapters.link import SILENT_S, mavlink
from core.autopilot import LinkSilentError, RigError


def message(kind: str, **fields: Any) -> SimpleNamespace:
    return SimpleNamespace(get_type=lambda: kind, **fields)


class FakeAutopilot:
    """Sends its clock, plus whatever ``reply`` answers. One read takes 0.1 s of host time."""

    target_system = target_component = 1

    def __init__(self, reply: Callable[[int], list[Any]] = lambda _: []) -> None:
        self.mav = self
        self.host_s = 0.0
        self.sim_ms = 0
        self.talking = True
        self.sends = 0
        self.reply = reply
        self.queue: list[Any] = []

    def heartbeat_send(self, *_: int) -> None: ...

    def close(self) -> None: ...

    def _send(self, *_: Any) -> None:
        self.sends += 1
        self.queue += self.reply(self.sends)

    param_set_send = command_long_send = _send

    def recv_match(self, *, blocking: bool, timeout: float) -> Any:
        self.host_s += 0.1
        if not self.talking:
            return None
        if self.queue:
            return self.queue.pop(0)
        self.sim_ms += 100
        return message("ATTITUDE", time_boot_ms=self.sim_ms)


def link_to(fake: FakeAutopilot) -> Link:
    return Link(fake, host_clock=lambda: fake.host_s)


def test_waits_on_simulation_time() -> None:
    link = link_to(FakeAutopilot())
    link.wait_until(5.0)
    assert link.now_s == pytest.approx(5.0)


def test_silent_link_ends_the_wait() -> None:
    fake = FakeAutopilot()
    link = link_to(fake)
    link.wait_until(1.0)
    fake.talking = False
    start = fake.host_s
    with pytest.raises(LinkSilentError):
        link.wait_until(100.0)
    assert fake.host_s - start == pytest.approx(SILENT_S, abs=0.15)


def test_stopped_simulator_is_a_rig_error() -> None:
    fake = FakeAutopilot()
    with pytest.raises(RigError, match="stopped"):
        Link(fake, running=lambda: False).wait_until(1.0)


def test_parameter_is_sent_again_until_it_is_echoed() -> None:
    echo = message("PARAM_VALUE", param_id="P", param_value=2.0)
    fake = FakeAutopilot(lambda n: [echo] if n == 3 else [])
    link_to(fake).set_parameter("P", 2.0)
    assert fake.sends == 3


def test_an_old_parameter_value_is_not_an_answer() -> None:
    old = message("PARAM_VALUE", param_id="P", param_value=1.0)
    with pytest.raises(RigError, match="P = 0"):
        link_to(FakeAutopilot(lambda _: [old])).set_parameter("P", 0.0, timeout_s=3)


def test_refused_command_is_a_rig_error() -> None:
    no = message("COMMAND_ACK", command=400, result=mavlink.MAV_RESULT_FAILED)
    with pytest.raises(RigError, match="command 400"):
        link_to(FakeAutopilot(lambda _: [no])).command(400, 1, timeout_s=3)


def test_accepted_mode_that_is_not_entered_is_a_rig_error() -> None:
    yes = message("COMMAND_ACK", command=176, result=mavlink.MAV_RESULT_ACCEPTED)
    manual = message(
        "HEARTBEAT", autopilot=mavlink.MAV_AUTOPILOT_ARDUPILOTMEGA, custom_mode=0, base_mode=0
    )
    with pytest.raises(RigError, match="mode 13"):
        link_to(FakeAutopilot(lambda _: [yes, manual])).set_mode(13)
