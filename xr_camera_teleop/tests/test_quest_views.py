"""Camera layout and live mode changes, without a Quest, sockets, or live services."""
import asyncio
import time
from types import SimpleNamespace

import pytest

pytest.importorskip("vuer")

from xr_camera_teleop.operator.quest.convert import CORNER_HEIGHT_M, CORNER_POSITION, view_plane
from xr_camera_teleop.operator.quest.flow import InFlight
from xr_camera_teleop.operator.quest.server import QuestServer, VIEW_KEYS
from xr_camera_teleop.operator.quest import server as quest_server, ui


def server(mode):
    srv = object.__new__(QuestServer)
    srv.view = mode
    srv.a = SimpleNamespace(view_vfov_deg=70, camera_baseline=0.12, ego_height=0.45, camera_timeout=0.5)
    return srv


@pytest.mark.parametrize("args,expected", [([], "ego"), (["--view", "immersive"], "immersive")])
def test_server_defaults_to_old_centered_window_and_keeps_immersive_opt_in(monkeypatch, args, expected):
    class Parsed(Exception):
        pass

    def capture(options):
        assert options.view == expected
        assert options.ego_height == 0.45
        raise Parsed  # stop before opening any sockets, apps, or background threads

    monkeypatch.setattr("sys.argv", ["quest-server", *args])
    monkeypatch.setattr(quest_server, "QuestServer", capture)
    with pytest.raises(Parsed):
        quest_server.main()
    assert ui.Panel().view == "ego"


@pytest.mark.parametrize("mode", ["immersive", "corner", "ego"])
@pytest.mark.parametrize("stereo", [True, False])
def test_view_layout_preserves_stereo_and_selects_head_locked_camera_geometry(mode, stereo):
    f = dict(size=(960, 540), left=b"left", right=b"right" if stereo else None, seq=5,
             vfov_deg=63.2, baseline_m=0.0503)
    eyes = [e._serialize() for e in server(mode).view_elements(f)]
    assert [e["key"] for e in eyes] == list(VIEW_KEYS)
    assert [e["layers"] for e in eyes] == [1, 2]
    assert eyes[0]["src"] == b"left" and eyes[1]["src"] == (b"right" if stereo else b"left")
    for e in eyes:
        assert e["seq"] == 5 and e["distanceToCamera"] == 1
        assert e["fit"] == ("cover" if mode == "immersive" else "contain")
        assert e["position"] == (list(CORNER_POSITION) if mode == "corner" else [0, 0, 0])
        assert e["aspect"] == pytest.approx(e["crop"][1] * 960 / 540)
    if stereo:
        assert eyes[0]["crop"][0] > 0 and eyes[1]["crop"][0] == 0
        assert eyes[0]["crop"][1] == eyes[1]["crop"][1]
    else:
        assert eyes[0]["crop"] == eyes[1]["crop"] == [0, 1]
    assert view_plane("corner", 16 / 9) == (1, CORNER_HEIGHT_M)
    assert eyes[0]["height"] == view_plane(mode, 16 / 9, 63.2, 0.45)[1]


def test_live_camera_loop_switches_same_frame_then_hides_off_and_stale_views():
    """A view change must reach the client before the next frame; a stopped stream must disappear."""
    srv = server("ego")
    frame = dict(size=(960, 540), left=b"left", right=b"right", seq=7, t_rx=time.monotonic(),
                 stamp_ns=1, sim_time=1.0, t_rx_wall=time.time())
    srv.camera = SimpleNamespace(latest=lambda: frame)
    srv._active = lambda session: True
    srv.view_flow, srv.view_log = InFlight(), []
    srv.view_rate = SimpleNamespace(tick=lambda now: None)
    calls = []

    class Session:
        def upsert(self, elements, to):
            calls.append((srv.view, [e._serialize() for e in elements]))
            srv.view_flow.reset()  # client acknowledgement
            if srv.view == "ego":
                srv.view = "corner"  # no new camera frame
            elif len(calls) == 2:
                srv.view = "none"

        def __matmul__(self, keys):
            calls.append(("removed", keys))
            if len(calls) == 3:
                srv.view = "corner"
            else:
                raise asyncio.CancelledError

        @property
        def remove(self):
            return self

    session = Session()
    original = session.upsert

    def upsert(elements, to):
        original(elements, to)
        if len(calls) == 4:
            frame["t_rx"] = time.monotonic() - 1  # stale: must be removed even in corner mode

    session.upsert = upsert

    async def run():
        with pytest.raises(asyncio.CancelledError):
            await asyncio.wait_for(srv.camera_loop(session), timeout=2)

    asyncio.run(run())
    assert [mode for mode, _ in calls] == ["ego", "corner", "removed", "corner", "removed"]
    assert calls[0][1][0]["height"] == 0.45 and calls[1][1][0]["position"] == list(CORNER_POSITION)
    assert calls[2][1] == calls[4][1] == list(VIEW_KEYS)
