"""Audit the Dex3 zero/limit conflict with private FK only; never initialize DDS.

    data/sonic-sim-venv/bin/python -m xr_camera_teleop.tools.dex3_limit_audit \
        --output data/sim/dex3-limit-audit.json

Exit 1 means the physical-limit correction remains unsupported. Even a 4 mm
unclamped model gap cannot establish a hardware zero or physical travel limit.
"""
from __future__ import annotations

import argparse
import copy
import json
import re
import xml.etree.ElementTree as ET
from pathlib import Path

import numpy as np

from xr_camera_teleop.paths import ASSETS
from xr_camera_teleop.sim.dex3 import DEPLOY_MIN, DEPLOY_MAX, SIDES, THUMB0_ZERO_OFFSET, deployment_target
from xr_camera_teleop.sonic import assets

DEPLOY = Path("gear_sonic_deploy/src/g1/g1_deploy_onnx_ref/include/dex3_hands.hpp")
SDK = Path("gear_sonic_deploy/thirdparty/unitree_sdk2/example/g1/dex3/g1_dex3_example.cpp")
MODEL = Path("gear_sonic/data/robot_model/model_data/g1/g1_29dof_with_hand.xml")
FORMER_INDEX = np.array([-1.491700, .648875, .777253, 0, 0, -.431054, -1.569015])


def source_limits(text, name):
    match = re.search(rf"\b{re.escape(name)}\s*(?:\[7\])?\s*=\s*\{{([^}}]+)\}}", text)
    if match is None:
        raise ValueError(f"missing limit array {name}")
    values = np.array([float(v.strip()) for v in match[1].split(",")])
    if values.shape != (7,) or not np.isfinite(values).all():
        raise ValueError(f"invalid limit array {name}")
    return values


def within(q, limits):
    return bool(limits[0] <= q <= limits[1])


def audit():
    import mujoco
    from xr_camera_teleop.tools.dex3_grasps import (
        build_model, fingertips, hand_self_clearance, index_gap_lower_bound_mm,
        joint_ids, load_params, measure, set_hand, validate_pinches,
    )

    manifest = assets.load()
    if manifest.dds_domain != 42:
        raise ValueError("this audit is scoped to the DDS42 simulation manifest")
    root = manifest.source_root
    header, sdk = (root / DEPLOY).read_text(), (root / SDK).read_text()
    paths = [root / p for p in (DEPLOY, SDK, MODEL)]
    paths += [ASSETS / "unitree_hand" / f"unitree_dex3_{s}.urdf" for s in SIDES]
    binary = manifest.assets["deploy_binary"]
    head, dirty = assets.git_state(root)
    binary_hash = assets.sha256_file(binary.path)
    if head != manifest.source_commit or dirty or binary_hash != binary.sha256:
        raise ValueError("audit requires the pinned clean SONIC source and current pinned binary")
    model, params = build_model(), load_params()
    data = mujoco.MjData(model)
    report = {
        "evidence": "private FK and source inspection; no DDS, dynamics, hardware or contact trial",
        "source_commit": head,
        "deploy_binary_sha256": binary_hash,
        "dds_domain_in_manifest": manifest.dds_domain,
        "source_sha256": {str(p.relative_to(root) if p.is_relative_to(root)
                               else p.relative_to(ASSETS.parent)): assets.sha256_file(p) for p in paths},
        "offset_rad": THUMB0_ZERO_OFFSET,
        "offset_status": "inferred from local taught poses; not manufacturer-specified or independently calibrated",
        "physical_limit_correction_supported": False,
        "remaining_dependency": (
            "Per-hand mapping q_urdf = sign*q_dds + offset, tied to measured thumb-base geometry and hand/firmware "
            "identity, plus manufacturer-supported safe DDS travel bounds for that calibration. "
            "The local taught poses alone do not supply those bounds."
        ),
        "hands": {},
    }
    for side in SIDES:
        lo = source_limits(header, f"MIN_LIMITS_{side.upper()}")
        hi = source_limits(header, f"MAX_LIMITS_{side.upper()}")
        np.testing.assert_array_equal(lo, DEPLOY_MIN[side])
        np.testing.assert_array_equal(hi, DEPLOY_MAX[side])
        np.testing.assert_array_equal(lo, source_limits(sdk, f"minLimits_{side}"))
        np.testing.assert_array_equal(hi, source_limits(sdk, f"maxLimits_{side}"))
        tree = ET.parse(ASSETS / "unitree_hand" / f"unitree_dex3_{side}.urdf")
        joint = tree.find(f"joint[@name='{side}_hand_thumb_0_joint']")
        limit = joint.find("limit")
        urdf = np.array([float(limit.attrib[k]) for k in ("lower", "upper")])
        inferred = urdf - THUMB0_ZERO_OFFSET
        shifted = model.jnt_range[joint_ids(model, side)[0]].copy()
        # SONIC's MJCF rounds the URDF range to four decimal places.
        np.testing.assert_allclose(shifted, inferred, atol=3e-6, rtol=0)
        q = FORMER_INDEX.copy()
        if side == "right":
            q[1:] *= -1
        set_hand(model, data, side, q)
        tips = fingertips(model, data, side)
        raw = {
            "requested_q": q.tolist(),
            "index_tip_gap_mm": float(np.linalg.norm(tips["thumb"] - tips["index"]) * 1000),
            "tips_m": {f: p.tolist() for f, p in tips.items()},
            "nonadjacent_hand_clearance_mm": float(hand_self_clearance(model, data, side) * 1000),
            "all_joints_in_model_range": bool(np.all(q >= model.jnt_range[joint_ids(model, side), 0])
                                               and np.all(q <= model.jnt_range[joint_ids(model, side), 1])),
            "deployable_with_current_binary": False,
        }
        current = measure(model, data, side, q)
        # Reverse ONLY the private model's ref/range to test the vendor-zero interpretation.
        # q_urdf = q_local + offset gives identical geometry, without expanding vendor limits.
        canonical = copy.deepcopy(model)
        jid = joint_ids(canonical, side)[0]
        canonical.qpos0[canonical.jnt_qposadr[jid]] += THUMB0_ZERO_OFFSET
        canonical.jnt_range[jid] += THUMB0_ZERO_OFFSET
        canonical_q = q.copy()
        canonical_q[0] += THUMB0_ZERO_OFFSET
        canonical_data = mujoco.MjData(canonical)
        set_hand(canonical, canonical_data, side, deployment_target(side, canonical_q))
        canonical_tips = fingertips(canonical, canonical_data, side)
        canonical_pinches = {}
        for finger, local_q in (("index", q), ("middle", params.pinch_of(side, "middle"))):
            command = local_q.copy()
            command[0] += THUMB0_ZERO_OFFSET
            canonical_pinches[finger] = measure(canonical, canonical_data, side, command)
        report["hands"][side] = {
            "manufacturer_urdf_thumb0_rad": urdf.tolist(),
            "sdk_direct_dds_thumb0_rad": [float(lo[0]), float(hi[0])],
            "local_inferred_dds_thumb0_rad": inferred.tolist(),
            "sim_shifted_thumb0_rad": shifted.tolist(),
            "former_index_thumb0": {
                "local_q": float(q[0]),
                "urdf_q_if_local_offset_correct": float(canonical_q[0]),
                "inside_urdf_after_inferred_conversion": within(canonical_q[0], urdf),
                "inside_sdk_direct_dds_range": within(q[0], (lo[0], hi[0])),
                "urdf_lower_margin_after_conversion_rad": float(canonical_q[0] - urdf[0]),
                "sdk_lower_limit_violation_rad": float(lo[0] - q[0]),
            },
            "hypothetical_unclamped_local_model": raw,
            "current_binary_former_target": current,
            "vendor_zero_interpretation": {
                "command_q": canonical_q.tolist(),
                "index_tip_gap_mm": float(np.linalg.norm(canonical_tips["thumb"] - canonical_tips["index"]) * 1000),
                "target_survives_sdk_and_sonic_clamp": bool(np.array_equal(
                    canonical_q, deployment_target(side, canonical_q))),
                "valid_for_local_hardware": "unknown until its zero is independently calibrated",
                "both_pinches": canonical_pinches,
            },
            "current_index_gap_lower_bound_mm": index_gap_lower_bound_mm(model, side),
        }
    report["current_stored_targets"] = validate_pinches(model, params)
    return report


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("--output", type=Path)
    args = parser.parse_args(argv)
    report = audit()
    content = json.dumps(report, indent=2) + "\n"
    if args.output:
        args.output.parent.mkdir(parents=True, exist_ok=True)
        args.output.write_text(content)
    print(content, end="")
    return 0 if report["physical_limit_correction_supported"] else 1


if __name__ == "__main__":
    raise SystemExit(main())
