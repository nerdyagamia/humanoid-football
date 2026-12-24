"""Small physics check of a joint trajectory, without Gazebo or ROS.

The joints follow the trajectory (optionally with a servo lag); the free body
(6 DOF), foot-ground contact with friction, and the ball are simulated. Masses,
inertias and geometry come from the URDF. It is a quick filter before Gazebo,
not a replacement for it.
"""
import math
import xml.etree.ElementTree as ET

import numpy as np

G = 9.81
SOLE = np.array([[x, y, -0.028] for x in (-0.044, 0.066) for y in (-0.03, 0.03)])
BUMPER_C = np.array([0.058, 0.0, -0.002])
BUMPER_H = np.array([0.008, 0.030, 0.020])
BALL_R, BALL_M = 0.020, 0.0027                 # ping-pong ball: 40 mm, 2.7 g, hollow
BALL_I = 2 / 3 * BALL_M * BALL_R ** 2
BALL_K = 300.0                                  # contact stiffness [N/m]


def _vec(text):
    return np.array([float(v) for v in text.split()])


def _axis_rot(axis, q):
    """Rotation matrices (N,3,3) about a fixed axis for angles q (N,)."""
    k = np.array([[0, -axis[2], axis[1]], [axis[2], 0, -axis[0]], [-axis[1], axis[0], 0]])
    return (np.eye(3) + np.sin(q)[:, None, None] * k
            + (1 - np.cos(q))[:, None, None] * (k @ k))


class Robot:
    def __init__(self, urdf_path):
        root = ET.parse(urdf_path).getroot()
        self.links = {}
        for link in root.findall('link'):
            i = link.find('inertial')
            if i is None:
                continue
            t = {k: float(v) for k, v in i.find('inertia').attrib.items()}
            self.links[link.get('name')] = (
                float(i.find('mass').get('value')), _vec(i.find('origin').get('xyz')),
                np.array([[t['ixx'], t['ixy'], t['ixz']], [t['ixy'], t['iyy'], t['iyz']],
                          [t['ixz'], t['iyz'], t['izz']]]))
        self.joints = [(j.get('name'), j.find('parent').get('link'), j.find('child').get('link'),
                        _vec(j.find('origin').get('xyz')), _vec(j.find('axis').get('xyz')))
                       for j in root.findall('joint') if j.get('type') == 'revolute']
        self.mass = sum(m for m, _, _ in self.links.values())

    def kinematics(self, q):
        """q: {joint: (N,)} -> link rotations and positions in base_link."""
        n = len(next(iter(q.values())))
        rot = {'base_link': np.broadcast_to(np.eye(3), (n, 3, 3))}
        pos = {'base_link': np.zeros((n, 3))}
        for name, parent, child, origin, axis in self.joints:   # parents come first
            pos[child] = pos[parent] + rot[parent] @ origin
            rot[child] = rot[parent] @ _axis_rot(axis, q[name])
        return rot, pos

    def com(self, q):
        rot, pos = self.kinematics(q)
        return sum(m * (pos[k] + rot[k] @ c) for k, (m, c, _) in self.links.items()) / self.mass


def _skew_to_vec(s):
    return np.stack([s[:, 2, 1] - s[:, 1, 2], s[:, 0, 2] - s[:, 2, 0],
                     s[:, 1, 0] - s[:, 0, 1]], axis=1) / 2


def simulate(robot, times, points, joint_names, lag=0.0, rate=6.54, mu=0.9, ball=None,
             settle=0.8, dt=5e-4, tilt0=(0.0, 0.0), damping=40.0):
    """Run a trajectory. ball = (x, y) in base_footprint or None.

    Returns fell, max_tilt [deg], roll/pitch/yaw [deg], travel (x, y) [m],
    ball_speed [m/s], ball_direction [deg], and history rows
    (t, roll, pitch, yaw, x, y, z, left foot height, right foot height).
    """
    t = np.arange(0.0, times[-1] + settle, dt)
    n = len(t)
    pts = np.asarray(points)
    cmd = np.stack([np.interp(t, times, pts[:, i]) for i in range(pts.shape[1])], axis=1)
    q = cmd.copy()
    if lag > 0:
        for i in range(1, n):
            v = np.clip((cmd[i] - q[i - 1]) / lag, -rate, rate)
            q[i] = q[i - 1] + v * dt
    qd = {name: q[:, i] for i, name in enumerate(joint_names)}
    rot, pos = robot.kinematics(qd)

    com = np.zeros((n, 3))
    lp = {}
    for k, (m, c, _) in robot.links.items():
        lp[k] = pos[k] + rot[k] @ c
        com += m * lp[k]
    com /= robot.mass
    inertia = np.zeros((n, 3, 3))
    h_int = np.zeros((n, 3))
    for k, (m, _, ii) in robot.links.items():
        r = lp[k] - com
        ib = rot[k] @ ii @ np.swapaxes(rot[k], 1, 2)
        inertia += ib + m * ((r * r).sum(1)[:, None, None] * np.eye(3) - r[:, :, None] * r[:, None, :])
        w = _skew_to_vec(np.gradient(rot[k], dt, axis=0) @ np.swapaxes(rot[k], 1, 2))
        h_int += m * np.cross(r, np.gradient(r, dt, axis=0)) + (ib @ w[:, :, None])[:, :, 0]
    feet = ('left_foot_link', 'right_foot_link')
    cp = np.concatenate([pos[f][:, None] + np.einsum('nij,kj->nki', rot[f], SOLE)
                         for f in feet], axis=1) - com[:, None]
    cv = np.gradient(cp, dt, axis=0)

    kn, dn, kt, dtg = 6000.0, damping, 4000.0, 12.0
    rmat = _rpy(tilt0[0], tilt0[1], 0.0)
    x = rmat @ com[0] + np.array([0, 0, -(rmat @ (cp[0] + com[0]).T)[2].min()])
    v = np.zeros(3)
    ang = rmat @ h_int[0]
    anchor = [None] * 8
    b = np.array([ball[0], ball[1], BALL_R]) if ball is not None else None
    bv, bw = np.zeros(3), np.zeros(3)
    base0 = x - rmat @ com[0]
    max_tilt, fell, contact_hist, hist = 0.0, False, [], []
    fg = np.array([0, 0, -robot.mass * G])
    for i in range(n):
        iw = rmat @ inertia[i] @ rmat.T
        w = np.linalg.solve(iw, ang - rmat @ h_int[i])
        r = cp[i] @ rmat.T
        pz = x[2] + r[:, 2]
        force, torque = fg.copy(), np.zeros(3)
        for j in range(8):
            if pz[j] >= 0:
                anchor[j] = None
                continue
            pw = x + r[j]
            u = v + _cross(w, r[j]) + rmat @ cv[i, j]
            fz = max(0.0, -kn * pz[j] - dn * u[2])
            if anchor[j] is None:
                anchor[j] = pw[:2].copy()
            ft = -kt * (pw[:2] - anchor[j]) - dtg * u[:2]
            f_abs = math.hypot(ft[0], ft[1])
            if f_abs > mu * fz:
                ft = ft * (mu * fz / f_abs)
                anchor[j] = pw[:2] + (ft + dtg * u[:2]) / kt
            f = np.array([ft[0], ft[1], fz])
            force += f
            torque += _cross(r[j], f)
        if b is not None:
            bf, bt = np.array([0, 0, -BALL_M * G]), np.zeros(3)
            for f_name in feet:
                rf = rmat @ rot[f_name][i]
                pf = x + rmat @ (pos[f_name][i] - com[i])
                loc = rf.T @ (b - pf) - BUMPER_C
                near = np.clip(loc, -BUMPER_H, BUMPER_H)
                gap = loc - near
                dist = math.sqrt(gap @ gap)
                if 1e-9 < dist < BALL_R:
                    nrm = rf @ (gap / dist)
                    hit = pf + rf @ (near + BUMPER_C)
                    ip = min(i, n - 2)
                    vf = v + _cross(w, hit - x) + rmat @ (
                        (pos[f_name][ip + 1] + rot[f_name][ip + 1] @ (near + BUMPER_C)
                         - com[ip + 1] - pos[f_name][ip] - rot[f_name][ip] @ (near + BUMPER_C)
                         + com[ip]) / dt)
                    fn = max(0.0, BALL_K * (BALL_R - dist) - 0.3 * ((bv - vf) @ nrm))
                    bf += fn * nrm
                    force -= fn * nrm
                    torque -= _cross(hit - x, fn * nrm)
            if b[2] < BALL_R:
                fz = max(0.0, BALL_K * (BALL_R - b[2]) - 0.5 * bv[2])
                slip = bv + _cross(bw, np.array([0, 0, -BALL_R]))
                s = math.hypot(slip[0], slip[1])
                ft = -0.6 * fz * slip / max(s, 0.02)
                ft[2] = 0
                bf += ft + np.array([0, 0, fz])
                bt += _cross(np.array([0, 0, -BALL_R]), ft)
            bv = bv + bf / BALL_M * dt
            bw = bw + bt / BALL_I * dt
            b = b + bv * dt
        v = v + force / robot.mass * dt
        x = x + v * dt
        ang = ang + torque * dt
        th = math.sqrt(w @ w) * dt
        if th > 0:
            rmat = _axis_rot(w * dt / th, np.array([th]))[0] @ rmat
        tilt = math.degrees(math.acos(max(-1, min(1, rmat[2, 2]))))
        max_tilt = max(max_tilt, tilt)
        if i % 40 == 0:
            roll = math.degrees(math.atan2(rmat[2, 1], rmat[2, 2]))
            pitch = math.degrees(-math.asin(max(-1, min(1, rmat[2, 0]))))
            yaw = math.degrees(math.atan2(rmat[1, 0], rmat[0, 0]))
            hist.append((t[i], roll, pitch, yaw, *(x - rmat @ com[i] - base0),
                         pz[:4].min(), pz[4:].min()))
            u, _, vt = np.linalg.svd(rmat)
            rmat = u @ vt
        if tilt > 50:
            fell = True
            break
    trav = x - rmat @ com[min(i, n - 1)] - base0
    out = {'fell': fell, 'max_tilt': max_tilt, 'roll': hist[-1][1], 'pitch': hist[-1][2],
           'yaw': hist[-1][3], 'travel': (float(trav[0]), float(trav[1])),
           'history': np.array(hist), 'end_time': float(t[min(i, n - 1)])}
    if b is not None:
        out['ball_speed'] = float(math.hypot(bv[0], bv[1]))
        out['ball_direction'] = math.degrees(math.atan2(bv[1], bv[0])) if out['ball_speed'] > 0.02 else 0.0
        out['ball_position'] = (float(b[0]), float(b[1]))
    return out


def _cross(a, b):
    return np.array([a[1] * b[2] - a[2] * b[1], a[2] * b[0] - a[0] * b[2],
                     a[0] * b[1] - a[1] * b[0]])


def _rpy(r, p, y):
    e = np.eye(3)
    return (_axis_rot(e[2], np.array([y]))[0] @ _axis_rot(e[1], np.array([p]))[0]
            @ _axis_rot(e[0], np.array([r]))[0])
