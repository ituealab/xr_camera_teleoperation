"""Independent, simulation-only floor-reaching reference and constrained torque controller.

No DDS, sockets, viewer, gantry, root forces or state teleportation. The reference
uses upstream G1 limits and collision geometry. The controller tracks it through
joint motor torques and the model's ordinary foot contacts; it is NOT SONIC.
"""
from __future__ import annotations

import numpy as np
import mujoco
from scipy import sparse
from scipy.optimize import least_squares
from scipy.spatial.transform import Rotation

SIDES = ("left", "right")


class Geometry:
    def __init__(self, model):
        self.m = model
        self.floor = next(g for g in range(model.ngeom)
                          if model.geom_type[g] == mujoco.mjtGeom.mjGEOM_PLANE)
        self.hands = {s: [g for g in range(model.ngeom)
                         if (model.geom_contype[g] or model.geom_conaffinity[g])
                         and model.body(model.geom_bodyid[g]).name.startswith(s + "_hand_")]
                      for s in SIDES}
        self.feet = [model.body(s + "_ankle_roll_link").id for s in SIDES]

    def clearance(self, data, side=None):
        geoms = self.hands[side] if side else self.hands["left"] + self.hands["right"]
        return min(mujoco.mj_geomDistance(self.m, data, self.floor, g, 2., None) for g in geoms)

    def unwanted_penetration(self, data):
        """Exclude foot/floor contacts; include self collisions and hand/floor contacts."""
        return max([0.] + [-c.dist for c in data.contact
                           if not (self.floor in (c.geom1, c.geom2)
                                   and any(self.m.geom_bodyid[g] in self.feet for g in (c.geom1, c.geom2)))])

    def support_margin(self, data):
        # Actual sole corners, convex hull of both projected feet. COM projection
        # is a quasi-static diagnostic, not a proof of dynamic stability.
        from scipy.spatial import ConvexHull
        points = []
        for b in self.feet:
            R = data.xmat[b].reshape(3, 3)
            points.extend([(data.xpos[b] + R @ [x, y, -.035])[:2]
                           for x in (-.05, .12) for y in (-.03, .03)])
        hull = ConvexHull(points)
        e = hull.equations
        return float(np.min(-(e[:, :2] @ data.subtree_com[1, :2] + e[:, 2])))


def reference_table(model, count=41):
    """Solve a continuous, symmetric bend with flat feet, COM support and collision penalties.

    qpos rows are references only. Passing this function is never dynamic evidence.
    The hands' exact MuJoCo convex collision distance to the plane is constrained,
    rather than a wrist/fingertip proxy. Non-foot contacts are penalized separately.
    """
    d = mujoco.MjData(model)
    geo = Geometry(model)
    # x, z, pelvis pitch, hip pitch, knee, ankle pitch, waist pitch,
    # shoulder pitch, elbow, wrist pitch, hip roll, shoulder roll
    x = np.array([0., .75, 0., -.31, .67, -.36, 0., .2, .6, 0., 0., .35])
    named = ("hip_pitch", "knee", "ankle_pitch", "shoulder_pitch", "elbow", "wrist_pitch")
    bounds = ([-.5, .25, -.1, -2.50, .05, -.85, -.50, -3., -.1, -1.5, -.05, .1],
              [.5, .85, 1.7, .5, 2.7, .50, .50, 1., 1.5, 1.5, .24, 1.])
    # Intersect solver bounds with actual model joint limits (never widen them).
    for var, name in zip((3, 4, 5, 6, 7, 8, 9, 10, 11),
                         ("left_hip_pitch_joint", "left_knee_joint", "left_ankle_pitch_joint",
                          "waist_pitch_joint", "left_shoulder_pitch_joint", "left_elbow_joint",
                          "left_wrist_pitch_joint", "left_hip_roll_joint", "left_shoulder_roll_joint")):
        lo, hi = model.joint(name).range
        bounds[0][var] = max(bounds[0][var], lo + .001)
        bounds[1][var] = min(bounds[1][var], hi - .001)

    def joint(name, value):
        d.qpos[model.joint(name).qposadr[0]] = value

    def apply(v):
        d.qpos[:] = model.qpos0
        d.qpos[:3] = [v[0], 0., v[1]]
        d.qpos[3:7] = [np.cos(v[2] / 2), 0., np.sin(v[2] / 2), 0.]
        for side, sign in zip(SIDES, (1, -1)):
            for name, value in zip(named, v[[3, 4, 5, 7, 8, 9]]):
                joint(f"{side}_{name}_joint", value)
            joint(f"{side}_hip_roll_joint", sign * v[10])
            joint(f"{side}_ankle_roll_joint", -sign * v[10])
            joint(f"{side}_shoulder_roll_joint", sign * v[11])
        joint("waist_pitch_joint", v[6])
        mujoco.mj_forward(model, d)

    rows = []
    for amount in np.linspace(0., 1., count):
        def residual(v):
            apply(v)
            out = []
            for b, sign in zip(geo.feet, (1, -1)):
                R = d.xmat[b].reshape(3, 3)
                out.extend(40 * (d.xpos[b] - [0., sign * .15, .035]))
                out.extend(10 * (R[:, 2] - [0., 0., 1.]))
            out.extend(30 * d.subtree_com[1, :2])
            out.append(2 * (v[2] + v[6] - amount * 1.3))
            w = d.body("left_wrist_yaw_link")
            hand_point = w.xpos + w.xmat.reshape(3, 3) @ [.1, 0., 0.]
            out.append(15 * (hand_point[0] - (.05 * (1 - amount) + .32 * amount)))
            out.append(50 * (geo.clearance(d) - (.58 * (1 - amount) + .005 * amount)))
            out.extend([.1 * (v[4] - (.67 + .6 * amount)), .1 * (v[6] - .45 * amount),
                        .1 * (v[8] - .2), .1 * v[9], .1 * (v[11] - .4)])
            # Fixed body-pair slots keep residual dimensions constant as contacts change.
            collision = np.zeros((model.nbody, model.nbody))
            for c in d.contact:
                b1, b2 = sorted(model.geom_bodyid[[c.geom1, c.geom2]])
                if b1 == 0 and b2 in geo.feet:
                    continue
                collision[b1, b2] = max(collision[b1, b2], .001 - c.dist)
            out.extend(60 * collision[np.triu_indices(model.nbody)])
            return out
        result = least_squares(residual, x, bounds=bounds, max_nfev=160,
                               ftol=1e-8, xtol=1e-8, gtol=1e-8)
        x = result.x
        apply(x)  # scipy may leave data at its final finite-difference perturbation
        rows.append(d.qpos.copy())
    return np.array(rows)


def interpolate(table, amount):
    """Interpolate this sagittal reference (root quaternion has only a pitch component)."""
    u = np.clip(amount, 0., 1.) * (len(table) - 1)
    i = min(int(u), len(table) - 2)
    q = (1 - (u - i)) * table[i] + (u - i) * table[i + 1]
    q[3:7] /= np.linalg.norm(q[3:7])
    return q


class TorqueController:
    """Floating-base inverse dynamics QP with sole constraints and joint torque limits.

    Decision: generalized acceleration and two foot wrenches. The floating base
    receives zero commanded force. Only motor torques reach MuJoCo. The friction
    pyramid and conservative sole wrench bounds are enforced by the QP, while
    MuJoCo independently computes the actual contacts.
    """
    def __init__(self, model, data):
        self.m, self.d = model, data
        self.geo = Geometry(model)
        self.anchors = [data.xpos[b].copy() for b in self.geo.feet]
        joints = np.arange(1, model.njnt)
        self.va = model.jnt_dofadr[joints]
        self.aids = np.array([np.flatnonzero(model.actuator_trnid[:, 0] == j)[0] for j in joints])
        self.limits = np.abs(model.jnt_actfrcrange[joints, 1])
        self.last_residual = 0.
        self.max_torque_fraction = 0.

    def step(self, qref, vref=None, aref=None, touch=False):
        import osqp
        m, d, n = self.m, self.d, self.m.nv
        vref = np.zeros(n) if vref is None else vref
        aref = np.zeros(n) if aref is None else aref
        err = np.zeros(n)
        mujoco.mj_differentiatePos(m, err, 1., d.qpos, qref)
        desired = aref + 100 * err + 20 * (vref - d.qvel)
        mass = np.zeros((n, n))
        mujoco.mj_fullM(m, d, mass)
        jac, jacdot, foot_desired = [], [], []
        for b, anchor in zip(self.geo.feet, self.anchors):
            jp, jr, dp, dr = [np.zeros((3, n)) for _ in range(4)]
            mujoco.mj_jacBody(m, d, jp, jr, b)
            mujoco.mj_jacDot(m, d, dp, dr, d.xpos[b], b)
            jac.extend((jp, jr))
            jacdot.extend((dp, dr))
            rotation = Rotation.from_matrix(d.xmat[b].reshape(3, 3)).as_rotvec()
            foot_desired.extend((200 * (anchor - d.xpos[b]) - 30 * jp @ d.qvel,
                                 -200 * rotation - 30 * jr @ d.qvel))
        J, Jd = np.vstack(jac), np.vstack(jacdot)
        torque_map = np.column_stack((mass, -J.T))[self.va]
        bias = d.qfrc_bias[self.va]
        eq = np.vstack((np.column_stack((mass[:6], -J.T[:6])),
                        np.column_stack((J, np.zeros((12, 12))))))
        rhs = np.r_[-d.qfrc_bias[:6], np.concatenate(foot_desired) - Jd @ d.qvel]
        friction = []
        for off in (n, n + 6):
            for axis, coefficient in ((0, .7), (1, .7), (3, .025), (4, .045), (5, .015)):
                for sign in (-1, 1):
                    row = np.zeros(n + 12)
                    row[off + axis], row[off + 2] = sign, -coefficient
                    friction.append(row)
            row = np.zeros(n + 12)
            row[off + 2] = -1
            friction.append(row)
        weight = np.r_[np.full(6, 20.), np.ones(n - 6)]
        A = sparse.csc_matrix(np.vstack((eq, torque_map, friction)))
        lower = np.r_[rhs, -self.limits - bias, np.full(len(friction), -np.inf)]
        upper = np.r_[rhs, self.limits - bias, np.zeros(len(friction))]
        cost = np.diag(np.r_[weight, np.full(12, 1e-5)])
        linear = np.r_[-weight * desired, np.zeros(12)]
        if touch:
            # Track the lowest physical point of each hand, not a wrist proxy.
            # This is a light touch task; feet remain the support contacts.
            for side in SIDES:
                closest = np.zeros(6)
                candidates = []
                for g in self.geo.hands[side]:
                    distance = mujoco.mj_geomDistance(m, d, self.geo.floor, g, 2., closest)
                    candidates.append((distance, g, closest[3:].copy()))
                distance, geom, point = min(candidates, key=lambda x: x[0])
                jp, dp = np.zeros((3, n)), np.zeros((3, n))
                body = int(m.geom_bodyid[geom])
                mujoco.mj_jac(m, d, jp, None, point, body)
                mujoco.mj_jacDot(m, d, dp, None, point, body)
                row = np.r_[jp[2], np.zeros(12)]
                accel = 150 * (0. - distance) - 25 * jp[2] @ d.qvel - dp[2] @ d.qvel
                cost += 150 * np.outer(row, row)
                linear -= 150 * accel * row
        solver = osqp.OSQP()
        solver.setup(P=sparse.csc_matrix(cost),
                     q=linear, A=A, l=lower, u=upper,
                     verbose=False, eps_abs=1e-4, eps_rel=1e-4, max_iter=3000, polishing=True)
        result = solver.solve(raise_error=False)
        if result.info.status_val not in (1, 2):
            raise RuntimeError(f"floor-reach inverse dynamics failed: {result.info.status}")
        if result.info.prim_res > .005 or not np.all(np.isfinite(result.x)):
            raise RuntimeError("floor-reach inverse dynamics exceeded its constraint tolerance")
        torque = torque_map @ result.x + bias
        self.last_residual = float(result.info.prim_res)
        self.max_torque_fraction = max(self.max_torque_fraction, float(np.max(abs(torque) / self.limits)))
        d.ctrl[self.aids] = np.clip(torque, -self.limits, self.limits)
        return torque
