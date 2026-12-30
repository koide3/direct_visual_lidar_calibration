"""Set a start pose in calib.json and measure the distance between two LiDAR-camera calibrations.

evaluate.py setinit  DIR SRC [--seed N --max-t M --max-r DEG]  write the start pose into DIR/calib.json
evaluate.py compare  POSE_A POSE_B                              distance in m and deg
A POSE is "ref", "refinit" (values of docs/example.md) or a calib.json, optionally with :key.
"""
import argparse
import json
import os

import numpy as np
from scipy.spatial.transform import Rotation

DOCS = {
    "ref": [0.023215513184544914, -0.049304803782681345, -0.0010268378243773314, 0.002756788930227678,
            0.7121675520572427, 0.0038417302647440915, 0.7019936032615696],
    "refinit": [0.01329274206061581, -0.055999414521382934, 0.0033183505131586903, 0.002471267432195032,
                0.7121558216581672, 0.0030750358632291534, 0.7020103437059168],
}


def pose(spec):
    if spec in DOCS:
        v = DOCS[spec]
    else:
        path, _, key = spec.partition(":")
        with open(path) as f:
            v = json.load(f)["results"][key or "T_lidar_camera"]
    T = np.eye(4)
    T[:3, :3] = Rotation.from_quat(v[3:]).as_matrix()
    T[:3, 3] = v[:3]
    return T


def to_values(T):
    return T[:3, 3].tolist() + Rotation.from_matrix(T[:3, :3]).as_quat().tolist()


def distance(A, B):
    rot = Rotation.from_matrix(A[:3, :3].T @ B[:3, :3]).magnitude()
    return float(np.linalg.norm(A[:3, 3] - B[:3, 3])), float(np.degrees(rot))


def unit(rng):
    v = rng.normal(size=3)
    return v / np.linalg.norm(v)


def perturb(T, t, deg, rng):
    P = T.copy()
    P[:3, 3] += t * unit(rng)
    P[:3, :3] = T[:3, :3] @ Rotation.from_rotvec(np.radians(deg) * unit(rng)).as_matrix()
    return P


def setinit(a):
    T = pose(a.src)
    if a.seed is not None:
        rng = np.random.default_rng(a.seed)
        T = perturb(T, rng.uniform(0, a.max_t), rng.uniform(0, a.max_r), rng)
    path = os.path.join(a.dir, "calib.json")
    with open(path) as f:
        c = json.load(f)
    c["results"] = {"init_T_lidar_camera": to_values(T)}
    with open(path, "w") as f:
        json.dump(c, f, indent=2)


def main():
    p = argparse.ArgumentParser()
    s = p.add_subparsers(dest="cmd", required=True)
    q = s.add_parser("setinit")
    q.add_argument("dir")
    q.add_argument("src")
    q.add_argument("--seed", type=int)
    q.add_argument("--max-t", type=float, default=0.5)
    q.add_argument("--max-r", type=float, default=1.0)
    q = s.add_parser("compare")
    q.add_argument("a")
    q.add_argument("b")
    a = p.parse_args()
    if a.cmd == "compare":
        print("%.4f %.4f" % distance(pose(a.a), pose(a.b)))
    else:
        setinit(a)


if __name__ == "__main__":
    main()
