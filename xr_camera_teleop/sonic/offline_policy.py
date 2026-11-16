"""Pinned SONIC v1.1 G1-reference encoder/decoder in-process for isolated simulation.

Mirrors policy_parameters.hpp and GatherHis*/GatherMotion* at a0732b6. No planner,
DDS or ZMQ. This tests the learned tracker, not the deploy binary's transport.
Requires optional onnxruntime. Only the pinned 1751/994 observation layout is supported.
"""
from __future__ import annotations

from collections import deque
import numpy as np
from scipy.spatial.transform import Rotation

# IsaacLab joint order expressed in MuJoCo body-motor indices, excluding fingers.
ISAAC_FROM_MUJOCO = np.array([0, 6, 12, 1, 7, 13, 2, 8, 14, 3, 9, 15, 22, 4, 10,
                             16, 23, 5, 11, 17, 24, 18, 25, 19, 26, 20, 27, 21, 28])
DEFAULT = np.array([-.312, 0, 0, .669, -.363, 0] * 2 + [0, 0, 0]
                   + [.2, .2, 0, .6, 0, 0, 0] + [.2, -.2, 0, .6, 0, 0, 0])
ARMATURE = np.array([.025101925, .025101925, .010177520, .025101925, .003609725, .003609725] * 2
                     + [.010177520, .003609725, .003609725]
                     + ([.003609725] * 5 + [.00425] * 2) * 2)
EFFORT = np.array([139, 139, 88, 139, 25, 25] * 2 + [88, 25, 25] + ([25] * 5 + [5] * 2) * 2)


class OfflinePolicy:
    def __init__(self, model, manifest):
        import onnxruntime as ort
        import yaml
        cfg = yaml.safe_load(manifest.path("observation_config").read_text())
        expected = ["token_state", "his_base_angular_velocity_10frame_step1",
                    "his_body_joint_positions_10frame_step1", "his_body_joint_velocities_10frame_step1",
                    "his_last_actions_10frame_step1", "his_gravity_dir_10frame_step1"]
        if [x["name"] for x in cfg["observations"] if x["enabled"]] != expected:
            raise ValueError("unsupported SONIC observation layout")
        opts = ort.SessionOptions()
        opts.intra_op_num_threads = opts.inter_op_num_threads = 1
        self.encoder, self.decoder = [ort.InferenceSession(str(manifest.path(name)), opts,
                                                          providers=["CPUExecutionProvider"])
                                     for name in ("encoder", "decoder")]
        for session, width in ((self.encoder, 1751), (self.decoder, 994)):
            if session.get_inputs()[0].shape != [1, width]:
                raise ValueError(f"unexpected SONIC input shape: {session.get_inputs()[0].shape}")
        self.model = model
        joints = [j for j in range(1, model.njnt) if "hand_" not in model.joint(j).name]
        if len(joints) != 29:
            raise ValueError("SONIC needs exactly 29 body joints")
        self.qa, self.va = model.jnt_qposadr[joints], model.jnt_dofadr[joints]
        self.aids = [np.flatnonzero(model.actuator_trnid[:, 0] == j)[0] for j in joints]
        self.history = deque(maxlen=10)
        self.action = np.zeros(29)
        self.kp = ARMATURE * (20 * np.pi) ** 2
        self.kd = 4 * ARMATURE * 20 * np.pi
        self.scale = .25 * EFFORT / self.kp
        self.kp[[4, 5, 10, 11, 13, 14]] *= 2
        self.kd[[4, 5, 10, 11, 13, 14]] *= 2
        self.target = DEFAULT.copy()

    def infer(self, data, reference, time):
        order = ISAAC_FROM_MUJOCO
        R = data.body("pelvis").xmat.reshape(3, 3)
        self.history.append((data.qvel[3:6].copy(), (data.qpos[self.qa] - DEFAULT)[order],
                             data.qvel[self.va][order].copy(), self.action.copy(), R.T @ [0., 0., -1.]))
        history = [self.history[0]] * (10 - len(self.history)) + list(self.history)
        encoder = np.zeros(1751, dtype=np.float32)
        heading = Rotation.from_euler("z", -np.arctan2(R[1, 0], R[0, 0])).as_matrix()
        for i in range(10):
            q, qnext = reference(time + i * .1), reference(time + i * .1 + .001)
            encoder[4 + 29 * i:4 + 29 * (i + 1)] = q[self.qa][order]
            encoder[294 + 29 * i:294 + 29 * (i + 1)] = (qnext[self.qa] - q[self.qa])[order] / .001
            rotation = heading @ Rotation.from_quat(q[[4, 5, 6, 3]]).as_matrix()
            encoder[584 + 6 * i:584 + 6 * (i + 1)] = rotation[:, :2].reshape(-1)
        token = self.encoder.run(None, {self.encoder.get_inputs()[0].name: encoder[None]})[0].reshape(-1)
        observation = np.concatenate([token] + [np.concatenate([h[j] for h in history]) for j in range(5)])
        self.action = self.decoder.run(None, {self.decoder.get_inputs()[0].name:
                                              observation[None].astype(np.float32)})[0].reshape(-1)
        self.target = DEFAULT + self.scale * self.action[np.argsort(order)]
        return self.target

    def torque(self, data):
        data.ctrl[self.aids] = self.kp * (self.target - data.qpos[self.qa]) - self.kd * data.qvel[self.va]
        # Same open Dex3 pose as the reference, independent of body policy output.
        for j in range(1, self.model.njnt):
            if "hand_" in self.model.joint(j).name:
                q, v = self.model.jnt_qposadr[j], self.model.jnt_dofadr[j]
                a = np.flatnonzero(self.model.actuator_trnid[:, 0] == j)[0]
                data.ctrl[a] = 2 * (self.model.qpos0[q] - data.qpos[q]) - .1 * data.qvel[v]
