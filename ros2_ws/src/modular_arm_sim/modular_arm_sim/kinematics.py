"""Numerical FK and position/down-axis IK for the five SO-101 arm joints."""
from pathlib import Path
import xml.etree.ElementTree as ET

import numpy as np
from scipy.optimize import least_squares
from scipy.spatial.transform import Rotation

JOINTS = ('shoulder_pan', 'shoulder_lift', 'elbow_flex', 'wrist_flex', 'wrist_roll')


def vector(element, attribute, default):
    return np.fromstring(element.get(attribute, default), sep=' ') if element is not None else np.fromstring(default, sep=' ')


def transform(xyz, rpy):
    result = np.eye(4)
    result[:3, :3] = Rotation.from_euler('xyz', rpy).as_matrix()
    result[:3, 3] = xyz
    return result


class ArmKinematics:
    def __init__(self, urdf):
        root = ET.parse(Path(urdf)).getroot()
        self.base = vector(root.find("joint[@name='world_fixed']/origin"), 'xyz', '0 0 0')
        by_child = {j.find('child').get('link'): j for j in root.findall('joint')}
        chain = []
        link = 'gripper_frame_link'
        while link != 'base_link':
            joint = by_child[link]
            chain.append(joint)
            link = joint.find('parent').get('link')
        self.chain = []
        limits = {}
        for joint in reversed(chain):
            origin = joint.find('origin')
            base = transform(vector(origin, 'xyz', '0 0 0'), vector(origin, 'rpy', '0 0 0'))
            name = joint.get('name')
            axis = vector(joint.find('axis'), 'xyz', '0 0 1')
            self.chain.append((name, base, axis))
            if name in JOINTS:
                lim = joint.find('limit')
                limits[name] = (float(lim.get('lower')), float(lim.get('upper')))
        self.lower, self.upper = np.array([limits[n] for n in JOINTS]).T

    def fk(self, q):
        values = dict(zip(JOINTS, q))
        pose = transform(self.base, [0, 0, 0])
        for name, origin, axis in self.chain:
            pose = pose @ origin
            if name in values:
                rot = np.eye(4)
                rot[:3, :3] = Rotation.from_rotvec(axis * values[name]).as_matrix()
                pose = pose @ rot
        return pose

    def solve(self, xyz, seed, tolerance=0.003):
        target = np.asarray(xyz, dtype=float)
        seed = np.clip(np.asarray(seed), self.lower + 1e-6, self.upper - 1e-6)

        def residual(q):
            pose = self.fk(q)
            return np.r_[pose[:3, 3] - target, 0.10 * (pose[:3, 2] - [0, 0, -1])]

        candidates = [seed, np.array([0, -0.7, 1.1, -1.1, 0]),
                      np.array([0.5, -1.0, 1.4, -1.0, 0])]
        best = None
        for initial in candidates:
            result = least_squares(residual, np.clip(initial, self.lower + 1e-6, self.upper - 1e-6),
                                   bounds=(self.lower, self.upper), max_nfev=120)
            score = np.linalg.norm(residual(result.x))
            if best is None or score < best[0]:
                best = (score, result.x)
            if score < tolerance:
                return result.x
        raise ValueError(f'Unreachable downward pose {target.tolist()}, residual {best[0]:.4f} m')

    def solve_transit(self, xyz, seed):
        """Position-first transit IK. Collision checking is a separate requirement."""
        target = np.asarray(xyz, dtype=float)
        seed = np.clip(np.asarray(seed), self.lower + 1e-6, self.upper - 1e-6)

        def residual(q):
            pose = self.fk(q)
            return np.r_[pose[:3, 3] - target, 0.004 * (pose[:3, 2] - [0, 0, -1]),
                         0.001 * (q - seed)]

        result = least_squares(residual, seed, bounds=(self.lower, self.upper), max_nfev=150)
        error = np.linalg.norm(self.fk(result.x)[:3, 3] - target)
        if error > 0.006:
            raise ValueError(f'Transit pose unreachable, position error {error:.4f} m')
        return result.x

    def align_flat(self, q, previous):
        # Roll about the coupler axis, choosing the closer symmetric jaw pose.
        q = q.copy()
        q[4] = 0.
        rot = self.fk(q)[:3,:3] @ Rotation.from_euler('y',-np.pi).as_matrix()
        angle = np.arctan2(rot[1,1],rot[1,0])
        choices = angle + np.arange(-2,3)*np.pi
        q[4] = min((a for a in choices if self.lower[4]<=a<=self.upper[4]),
                   key=lambda a: abs(a-previous))
        return q
