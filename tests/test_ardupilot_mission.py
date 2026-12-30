"""Mission upload and read back against a scripted autopilot (SYS-LNK-001)."""

from types import SimpleNamespace
from typing import Any

import pytest

from adapters.ardupilot.link import mavlink
from adapters.ardupilot.mission import Item, to_items, to_waypoint
from core.autopilot import RigError, Waypoint
from tests.test_ardupilot_link import FakeAutopilot, link_to, message

PLAN = [Waypoint(900, 0, 100), Waypoint(-300, 500.5, 120)]


class MissionKeeper(FakeAutopilot):
    """Keeps a mission as ArduPilot does. Loses the first ``deaf`` messages sent to it."""

    def __init__(self, deaf: int = 0, result: int = mavlink.MAV_MISSION_ACCEPTED) -> None:
        super().__init__()
        self.deaf = deaf
        self.result = result
        self.count = 0
        self.items: dict[int, SimpleNamespace] = {}

    def hears(self) -> bool:
        self.sends += 1
        return self.sends > self.deaf

    def mission_count_send(self, _system: int, _component: int, count: int) -> None:
        if self.hears():
            self.count = count
            self.queue.append(message("MISSION_REQUEST", seq=0))

    def mission_item_int_send(self, _s: int, _c: int, seq: int, *fields: Any) -> None:
        if not self.hears():
            return
        frame, command, *_, x, y, z = fields
        self.items[seq] = message(
            "MISSION_ITEM_INT", seq=seq, frame=frame, command=command, x=x, y=y, z=z
        )
        done = seq + 1 == self.count
        self.queue.append(
            message("MISSION_ACK", type=self.result)
            if done
            else message("MISSION_REQUEST", seq=seq + 1)
        )

    def mission_request_list_send(self, _system: int, _component: int) -> None:
        if self.hears():
            self.queue.append(message("MISSION_COUNT", count=len(self.items)))

    def mission_request_int_send(self, _system: int, _component: int, seq: int) -> None:
        if self.hears():
            self.queue.append(self.items[seq])


@pytest.mark.parametrize("deaf", [0, 2])
def test_mission_goes_out_and_comes_back(deaf: int) -> None:
    keeper = MissionKeeper(deaf)
    link = link_to(keeper)
    link.upload_mission(to_items(PLAN))
    back = [to_waypoint(m) for m in link.download_mission()[1:]]
    assert len(back) == len(PLAN)
    for sent, read in zip(PLAN, back, strict=True):
        assert read.north_m == pytest.approx(sent.north_m, abs=0.02)
        assert read.east_m == pytest.approx(sent.east_m, abs=0.02)
        assert read.height_m == sent.height_m


def test_refused_mission_is_a_rig_error() -> None:
    with pytest.raises(RigError, match="refused"):
        link_to(MissionKeeper(result=mavlink.MAV_MISSION_ERROR)).upload_mission(to_items(PLAN))


def test_silent_treatment_ends() -> None:
    with pytest.raises(RigError, match="not uploaded"):
        link_to(MissionKeeper(deaf=1000)).upload_mission([Item(0, 0, 0)], timeout_s=3)


def test_another_kind_of_item_is_refused() -> None:
    odd = message("MISSION_ITEM_INT", seq=1, frame=0, command=16, x=0, y=0, z=0)
    with pytest.raises(RigError, match="item 1"):
        to_waypoint(odd)
