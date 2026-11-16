"""Separate coordinate consistency and model reachability from physical-limit authorization."""
import numpy as np
import pytest

from xr_camera_teleop.tools.dex3_limit_audit import audit, source_limits


@pytest.fixture(scope="module")
def report():
    pytest.importorskip("mujoco")
    from xr_camera_teleop.sonic import assets
    if not assets.load().source_root.is_dir():
        pytest.skip("pinned SONIC source not installed")
    return audit()


def test_model_reachability_does_not_authorize_physical_limit_change(report):
    assert not report["physical_limit_correction_supported"]
    assert not report["current_stored_targets"]["passed"]
    for hand in report["hands"].values():
        target = hand["former_index_thumb0"]
        assert target["inside_urdf_after_inferred_conversion"]
        assert not target["inside_sdk_direct_dds_range"]
        assert target["urdf_q_if_local_offset_correct"] == pytest.approx(-.3917)
        assert target["sdk_lower_limit_violation_rad"] == pytest.approx(.4417)
        raw = hand["hypothetical_unclamped_local_model"]
        assert raw["all_joints_in_model_range"]
        assert raw["index_tip_gap_mm"] == pytest.approx(4, abs=3e-5)
        assert raw["nonadjacent_hand_clearance_mm"] > .6
        assert not raw["deployable_with_current_binary"]
        assert hand["current_binary_former_target"]["tip_gaps_mm"]["index"] > 32
        assert hand["current_index_gap_lower_bound_mm"] > 16


def test_changing_model_and_command_zero_together_preserves_fingertip_geometry(report):
    """Independent coordinate interpretations give identical FK; neither determines hardware calibration."""
    for hand in report["hands"].values():
        canonical = hand["vendor_zero_interpretation"]
        assert canonical["target_survives_sdk_and_sonic_clamp"]
        for finger, info in canonical["both_pinches"].items():
            assert info["tip_gaps_mm"][finger] == pytest.approx(4, abs=3e-5)
            assert info["nonadjacent_hand_clearance_mm"] > .59
            np.testing.assert_allclose(info["clamp_delta_rad"], 0, atol=1e-12)
        raw = hand["hypothetical_unclamped_local_model"]
        for finger, tip in raw["tips_m"].items():
            np.testing.assert_allclose(canonical["both_pinches"]["index"]["tips_m"][finger], tip, atol=1e-12)


@pytest.mark.parametrize("text", ("", "MIN = {0, 1};", "MIN = {nan, 0, 0, 0, 0, 0, 0};"))
def test_unrecognized_or_invalid_source_limits_fail_audit(text):
    with pytest.raises(ValueError):
        source_limits(text, "MIN")
