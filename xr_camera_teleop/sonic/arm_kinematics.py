"""Small numpy-only arm FK/Jacobian for SONIC joint references (never motor control)."""
from __future__ import annotations
import xml.etree.ElementTree as ET
import numpy as np
from xr_camera_teleop.paths import G1_URDF
from xr_camera_teleop.fullbody.frames import rpy_pose, rotation_log
from xr_camera_teleop.sonic.telemetry import G1_BODY_JOINTS


def quat_to_R(quat):
    w,x,y,z=np.asarray(quat)/np.linalg.norm(quat)
    return np.array([[1-2*(y*y+z*z),2*(x*y-z*w),2*(x*z+y*w)],
                     [2*(x*y+z*w),1-2*(x*x+z*z),2*(y*z-x*w)],
                     [2*(x*z-y*w),2*(y*z+x*w),1-2*(x*x+y*y)]])


class ArmKinematics:
    def __init__(self):
        root = ET.parse(G1_URDF).getroot()
        self.parents = {}
        self._rotations = {}
        self._axis_matrices = {}
        self.limits = np.tile([-np.pi, np.pi], (len(G1_BODY_JOINTS), 1))
        for j in root.findall('joint'):
            origin = j.find('origin')
            xyz = np.fromstring(origin.get('xyz', '0 0 0'), sep=' ') if origin is not None else np.zeros(3)
            rpy = np.fromstring(origin.get('rpy', '0 0 0'), sep=' ') if origin is not None else np.zeros(3)
            name = j.get('name')
            index = G1_BODY_JOINTS.index(name) if name in G1_BODY_JOINTS else None
            axis = j.find('axis')
            axis = np.fromstring(axis.get('xyz'), sep=' ') if axis is not None else np.array([1.,0.,0.])
            if index is not None:
                x,y,z=axis
                K=np.array([[0.,-z,y],[z,0.,-x],[-y,x,0.]])
                self._axis_matrices[index]=(K,K@K)
                lim = j.find('limit')
                if lim is not None and lim.get('lower') is not None and lim.get('upper') is not None:
                    self.limits[index] = [float(lim.get('lower')), float(lim.get('upper'))]
            self.parents[j.find('child').get('link')] = (j.find('parent').get('link'), rpy_pose(xyz,rpy), index, axis)
        self.chains = {}
        for link in ('torso_link', 'left_wrist_yaw_link', 'right_wrist_yaw_link',
                     'left_ankle_roll_link', 'right_ankle_roll_link', 'left_elbow_link', 'right_elbow_link'):
            chain=[]; child=link
            while child != 'pelvis':
                parent, fixed, index, axis = self.parents[child]
                chain.append((fixed,index,axis)); child=parent
            self.chains[link] = chain[::-1]

    def fk(self, q, link, jacobian=False):
        T=np.eye(4); axes=[]; origins=[]; indices=[]
        for fixed,index,axis in self.chains[link]:
            T=T@fixed
            if index is not None:
                if jacobian and index >= 15:
                    axes.append(T[:3,:3]@axis); origins.append(T[:3,3].copy()); indices.append(index)
                angle=float(q[index])
                cached=self._rotations.get(index)
                if cached is None or cached[0] != angle:
                    K,K2=self._axis_matrices[index]
                    rotation=np.eye(4)
                    rotation[:3,:3]+=np.sin(angle)*K+(1.-np.cos(angle))*K2
                    self._rotations[index]=(angle,rotation)
                T=T@self._rotations[index][1]
        if not jacobian:
            return T
        axes=np.asarray(axes); origins=np.asarray(origins)
        J=np.vstack((np.cross(axes,T[:3,3]-origins).T, axes.T))
        return T,J,np.array(indices)

    def _floor_z(self, reference, root_R):
        return min((root_R @ self.fk(reference, s+'_ankle_roll_link')[:3,3])[2] for s in ('left','right'))-.035

    def safe_arm(self, q, reference, root_R, side):
        """Conservative floor and torso capsule guard for one arm."""
        floor_z = self._floor_z(reference, root_R)
        torso = self.fk(q, 'torso_link')
        T = self.fk(q, side+'_wrist_yaw_link')
        for point in (T[:3,3], T[:3,3]+.18*T[:3,0]):
            if (root_R@point)[2]-floor_z < .04:
                return False
        for link,radius in ((side+'_wrist_yaw_link',.13),(side+'_elbow_link',.11)):
            point=T[:3,3] if link.endswith("wrist_yaw_link") else self.fk(q,link)[:3,3]
            local=torso[:3,:3].T@(point-torso[:3,3])
            nearest=np.array([0.,0.,np.clip(local[2],-.10,.25)])
            if np.linalg.norm(local-nearest)<radius:
                return False
        return True

    def safe(self, q, reference, root_R):
        """Conservative floor/torso/hand separation guard on the resulting FK, not just targets."""
        for side in ('left', 'right'):
            if not self.safe_arm(q, reference, root_R, side):
                return False
        wrists = [self.fk(q, side+'_wrist_yaw_link')[:3,3] for side in ('left','right')]
        return np.linalg.norm(wrists[0]-wrists[1]) >= .14

    def solve(self, reference, seed, goals, root_R):
        q=seed.copy()
        floor_z = self._floor_z(reference, root_R)
        rot_weight = .35
        damping = .03**2 * np.eye(6)
        eye7 = np.eye(7)
        for side, goal in zip(('left','right'), goals):
            goal=goal.copy()
            # Keep the wrist and a conservative fingertip proxy clear of the floor.
            for point in (goal[:3,3],goal[:3,3]+.18*goal[:3,0]):
                shortfall=.06-((root_R@point)[2]-floor_z)
                if shortfall>0:
                    goal[:3,3]+=shortfall*root_R[2,:]
            lo = self.limits[15:22, 0] + .02 if side == 'left' else self.limits[22:29, 0] + .02
            hi = self.limits[15:22, 1] - .02 if side == 'left' else self.limits[22:29, 1] - .02
            for _ in range(12):
                T,J,ids=self.fk(q,side+'_wrist_yaw_link',True)
                pos_err = goal[:3,3]-T[:3,3]
                rot_err = rotation_log(goal[:3,:3]@T[:3,:3].T)
                if np.linalg.norm(pos_err) < 1e-3 and np.linalg.norm(rot_err) < 5e-3:
                    break
                err=np.r_[pos_err, rot_weight*rot_err]
                Jw=J.copy(); Jw[3:]*=rot_weight
                A = Jw@Jw.T + damping
                J_pinv = Jw.T @ np.linalg.inv(A)
                dq_task = J_pinv @ err
                dq_null = .12 * ((eye7 - J_pinv @ Jw) @ (reference[ids] - q[ids]))
                dq = dq_task + dq_null
                q[ids] = np.clip(q[ids] + np.clip(dq, -.25, .25), lo, hi)
        return q
