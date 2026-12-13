"""SO-101 forward / inverse kinematics straight from the URDF (numpy only).

FK: chain of URDF joint origins (xyz + rpy) and revolute axes, base_link -> gripper_frame_link.
IK: damped least squares on position plus a "tool z-axis points down" term, joints clamped to URDF limits.
"""
import xml.etree.ElementTree as ET

import numpy as np

ARM_JOINTS = ["shoulder_pan", "shoulder_lift", "elbow_flex", "wrist_flex", "wrist_roll"]


def _rpy(r, p, y):
    cr, sr, cp, sp, cy, sy = np.cos(r), np.sin(r), np.cos(p), np.sin(p), np.cos(y), np.sin(y)
    return np.array([[cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr],
                     [sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr],
                     [-sp, cp * sr, cp * cr]])


def _axis_angle(axis, q):
    x, y, z = axis
    c, s, C = np.cos(q), np.sin(q), 1 - np.cos(q)
    return np.array([[c + x * x * C, x * y * C - z * s, x * z * C + y * s],
                     [y * x * C + z * s, c + y * y * C, y * z * C - x * s],
                     [z * x * C - y * s, z * y * C + x * s, c + z * z * C]])


class SO101Kinematics:
    def __init__(self, urdf_path, tip="gripper_frame_link"):
        root = ET.parse(urdf_path).getroot()
        by_child = {j.find("child").get("link"): j for j in root.findall("joint")}
        chain, link = [], tip
        while link in by_child:  # walk tip -> base, then reverse
            j = by_child[link]
            o = j.find("origin")
            xyz = np.array([float(v) for v in o.get("xyz", "0 0 0").split()])
            rpy = [float(v) for v in o.get("rpy", "0 0 0").split()]
            T = np.eye(4)
            T[:3, :3], T[:3, 3] = _rpy(*rpy), xyz
            axis = j.find("axis")
            lim = j.find("limit")
            chain.append(dict(name=j.get("name"), type=j.get("type"), T=T,
                              axis=np.array([float(v) for v in axis.get("xyz").split()]) if axis is not None else None,
                              lo=float(lim.get("lower")) if lim is not None else None,
                              hi=float(lim.get("upper")) if lim is not None else None))
            link = j.find("parent").get("link")
        self.chain = chain[::-1]
        self.limits = {c["name"]: (c["lo"], c["hi"]) for c in self.chain if c["type"] == "revolute"}

    def fk(self, q):
        """q: dict joint -> rad. Returns 4x4 pose of the tip in base_link."""
        T = np.eye(4)
        for c in self.chain:
            T = T @ c["T"]
            if c["type"] == "revolute":
                R = np.eye(4)
                R[:3, :3] = _axis_angle(c["axis"], q.get(c["name"], 0.0))
                T = T @ R
        return T

    def ik(self, target_xyz, q0, down_weight=0.05, roll=0.0, iters=300):
        """Position IK for the 4 positioning joints (wrist_roll fixed to `roll`), keeping the tool z-axis pointing down."""
        names = ARM_JOINTS[:4]
        q = dict(q0)
        q["wrist_roll"] = roll
        target = np.asarray(target_xyz, float)
        for _ in range(iters):
            T = self.fk(q)
            err_p = target - T[:3, 3]
            err_d = np.array([0, 0, -1.0]) - T[:3, 2]  # tool z axis -> world down
            err = np.concatenate([err_p, down_weight * err_d])
            if np.linalg.norm(err_p) < 1e-4 and np.linalg.norm(err_d) < 1e-2:
                break
            J = np.zeros((6, 4))
            for i, n in enumerate(names):  # numeric Jacobian
                dq = dict(q)
                dq[n] += 1e-5
                Td = self.fk(dq)
                J[:3, i] = (Td[:3, 3] - T[:3, 3]) / 1e-5
                J[3:, i] = down_weight * (Td[:3, 2] - T[:3, 2]) / 1e-5
            lam = 1e-3
            step = J.T @ np.linalg.solve(J @ J.T + lam * np.eye(6), err)
            for i, n in enumerate(names):
                lo, hi = self.limits[n]
                q[n] = float(np.clip(q[n] + step[i], lo, hi))
        T = self.fk(q)
        return q, float(np.linalg.norm(target - T[:3, 3])), T
