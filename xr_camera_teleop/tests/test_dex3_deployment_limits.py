"""The actual SONIC clamp is separate from the simulator's hardware-zero geometry."""
import re

import numpy as np
import pytest

from xr_camera_teleop.sim.dex3 import DEPLOY_MIN, DEPLOY_MAX, deployment_target


@pytest.mark.parametrize("side", ("left", "right"))
def test_limits_match_pinned_deployment_source(side):
    from xr_camera_teleop.sonic import assets

    header = (assets.load().source_root / "gear_sonic_deploy/src/g1/g1_deploy_onnx_ref/include/dex3_hands.hpp")
    if not header.is_file():
        pytest.skip("SONIC checkout not present")
    source = header.read_text()
    for name, values in (("MIN", DEPLOY_MIN), ("MAX", DEPLOY_MAX)):
        match = re.search(rf"{name}_LIMITS_{side.upper()}\s*=\s*\{{([^}}]+)\}}", source)
        assert match is not None
        np.testing.assert_array_equal([float(v) for v in match[1].split(",")], values[side])


def test_directional_clamp_close_ratio_and_state_relative_delta_order():
    q = [-1.4917, 1.2, 2.0, -1.8, -2.0, -1.8, -2.0]
    np.testing.assert_array_equal(deployment_target("left", q), [-1.05, 1.05, 1.75, -1.57, -1.75, -1.57, -1.75])
    np.testing.assert_allclose(deployment_target("left", q, .5),
                               [-.525, .525, .875, -.785, -.875, -.785, -.875])
    # The current state can itself be outside the steady clamp: clamp first, then delta-limit.
    current = [-1.6, 0, 0, 0, 0, 0, 0]
    result = deployment_target("left", q, current=current)
    assert result[0] == pytest.approx(-1.35)
    assert np.max(np.abs(result - current)) <= .25
    # Faithful C++ behavior: a zero positive limit does not clip positive finger requests.
    assert deployment_target("left", [0, 0, 0, .2, 0, 0, 0])[3] == .2
    np.testing.assert_array_equal(deployment_target("left", q, .01), deployment_target("left", q, .2))


@pytest.mark.parametrize("q", ([0] * 6, [float("nan")] * 7))
def test_deployment_clamp_rejects_invalid_measurement_inputs(q):
    with pytest.raises(ValueError):
        deployment_target("left", q)
