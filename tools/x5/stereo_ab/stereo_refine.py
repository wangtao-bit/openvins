"""Refine relative translation in an ordered Xingji VIO replay using measured four-view tracks."""

import argparse, csv
from pathlib import Path
from functools import lru_cache

import numpy as np
import cv2
import yaml
from scipy.spatial.transform import Rotation
from scipy import sparse
from scipy.sparse.linalg import spsolve


def norm(x):
    return np.linalg.norm(x, axis=-1)


def flow(im, dst, x, start):
    kw = dict(winSize=(17, 17), maxLevel=3, criteria=(3, 18, 0.02), flags=cv2.OPTFLOW_USE_INITIAL_FLOW)
    y, a, e = cv2.calcOpticalFlowPyrLK(im, dst, x, start.copy(), **kw)
    back, b, _ = cv2.calcOpticalFlowPyrLK(dst, im, y, x.copy(), **kw)
    ok = (a.ravel() > 0) & (b.ravel() > 0) & (e.ravel() < 24) & (norm(back - x) < 0.65)
    return y, ok & np.all((y >= 8) & (y < np.array(dst.shape[::-1]) - 8), axis=1)


class Stereo:
    """Input images must already be rectified; camera 0 is the left camera."""

    def __init__(self, config, folder):
        text = config.read_text()
        calib = yaml.safe_load(text.split("\n", 1)[1] if text.startswith("%YAML") else text)
        cams = [calib["cam0"], calib["cam1"]]
        T, U = [np.array(c["T_cam_imu"]) for c in cams]
        self.C = T[:3, :3]
        self.offset = T[:3, 3]
        lr = U @ np.linalg.inv(T)
        self.width, self.height = cams[0]["resolution"]
        self.f = np.array(cams[0]["intrinsics"])[:2]
        if self.f.shape != (2,) or not np.isfinite(self.f).all() or min(self.f) <= 0:
            raise ValueError("bad focal length")
        self.c = np.array(cams[0]["intrinsics"])[2:]
        self.K = np.diag([*self.f, 1.0])
        self.K[:2, 2] = self.c
        self.bf = -lr[0, 3] * self.f[0]
        if (
            not np.allclose(lr[:3, :3], np.eye(3), atol=1e-6)
            or norm(lr[1:3, 3]) > 1e-5
            or self.bf <= 0
            or not np.allclose(cams[0]["intrinsics"], cams[1]["intrinsics"])
            or any(any(c["distortion_coeffs"]) or c["resolution"] != cams[0]["resolution"] for c in cams)
        ):
            raise ValueError("requires rectified horizontal stereo")
        self.files = [sorted((folder / eye).glob("*.bmp"), key=lambda p: int(p.stem)) for eye in ["cam0", "cam1"]]

    @lru_cache(maxsize=48)
    def pair(self, i):
        def load(k):
            im = cv2.imread(str(self.files[k][i]), 0)
            if im is None or im.shape != (self.height, self.width):
                raise ValueError(f"bad stereo image {i}")
            return im

        return load(0), load(1)

    def stereo(self, left, right, x):
        y, m = flow(left, right, x, x - np.array([4, 0], np.float32))
        d = x[:, 0] - y[:, 0]
        return y, d, m & (abs(x[:, 1] - y[:, 1]) < 0.75) & (d > 0.9) & (d < self.bf / 0.45)

    @lru_cache(maxsize=48)
    def features(self, i):
        left, right = self.pair(i)
        x = cv2.goodFeaturesToTrack(left, 320, 0.005, 11, blockSize=5)
        if x is None or len(x) < 20:
            return None
        x = x[:, 0, :].copy()
        y, d, m = self.stereo(left, right, x)
        if m.sum() < 20:
            return None
        return x[m], y[m], d[m]

    def project(self, x):
        return x[:, :2] / x[:, 2:] * self.f + self.c

    def solve(self, x, d, y):
        X = np.c_[(x - self.c) / self.f, np.ones(len(x))] * (self.bf / d)[:, None]
        ok, r, t, ii = cv2.solvePnPRansac(
            X,
            y,
            self.K,
            None,
            iterationsCount=80,
            reprojectionError=1.55,
            confidence=0.999,
            flags=cv2.SOLVEPNP_EPNP,
        )
        if not ok or ii is None or len(ii) < 14:
            return None
        ii = ii.ravel()
        r, t = cv2.solvePnPRefineLM(X[ii], y[ii], self.K, None, r, t)
        R = Rotation.from_rotvec(r.ravel())
        z = R.apply(X) + t.ravel()
        return R, t.ravel(), norm(self.project(z) - y), z[:, 2]

    def edge(self, i, j, prior):
        seed = self.features(i)
        if seed is None:
            return
        a, b = self.pair(i)
        c, d = self.pair(j)
        x, y, disp = seed
        ray = prior.apply(np.c_[(x - self.c) / self.f, np.ones(len(x))])
        if np.min(ray[:, 2]) < 0.1:
            return
        z, k = flow(a, c, x, self.project(ray).astype(np.float32))
        if k.sum() < 16:
            return
        x, y, z, disp = x[k], y[k], z[k], disp[k]
        u, dst, k = self.stereo(c, d, z)
        if k.sum() < 16:
            return
        # Follow the other eye separately and close the four-image cycle.
        v, m = flow(b, d, y, u)
        k &= m & (norm(v - u) < 0.85)
        if k.sum() < 16:
            return
        x, z, disp, dst = x[k], z[k], disp[k], dst[k]
        ab = self.solve(x, disp, z)
        ba = self.solve(z, dst, x)
        if ab is None or ba is None:
            return
        r, t, e, h = ab
        s, w, f, g = ba
        mask = (e < 1.6) & (f < 1.6) & (h > 0.1) & (g > 0.1)
        n = mask.sum()
        if n < 16 or n < 0.6 * len(x):
            return
        for pts in [x[mask], z[mask]]:
            if len(set(map(tuple, (pts / [self.width / 4, self.height / 3]).astype(int)))) < 5:
                return
            if np.any(np.std(pts, axis=0) < [self.width * 0.11, self.height * 0.10]):
                return
        rev = norm(s.apply(t) + w)
        err = np.median(np.maximum(e[mask], f[mask]))
        rmean = Rotation.concatenate([r, s.inv()]).mean()
        delta = (rmean.inv() * prior).magnitude()
        if rev > 0.04 or (s * r).magnitude() > 0.009 or err > 0.85 or delta > 0.025:
            return
        trans = (t - s.inv().apply(w)) * 0.5
        step = self.C.T @ (rmean.inv().apply(self.offset - trans) - self.offset)
        return [i, j, n, rev, err, delta, *step]


def read(path):
    with path.open() as fp:
        rows = list(csv.DictReader(fp))
    if not rows:
        raise ValueError("empty replay")
    frames = np.array([int(r["frame"]) for r in rows])
    t = np.array([float(r["cam_s"]) for r in rows])
    x = np.array([[float(r["end_p" + k + "_m"]) for k in "xyz"] for r in rows])
    q = Rotation.from_quat([[float(r["end_q" + k]) for k in "xyzw"] for r in rows])
    breaks = np.array([r["pose_valid"] != "1" or r["stationary_reset"] == "1" for r in rows])
    if (
        frames[0] < 0
        or not np.all(np.diff(frames) == 1)
        or not np.all(np.diff(t) > 0)
        or not np.isfinite(x).all()
        or not np.isfinite(t).all()
    ):
        raise ValueError("nonfinite state or unordered trajectory")
    return frames, t, x, q, breaks, rows


def extract(rig, track, dest):
    frames, t, x, q, br, _ = track
    if any(len(files) <= frames[-1] for files in rig.files):
        raise ValueError("incomplete stereo sequence")
    for files in rig.files:
        if not np.allclose([int(files[i].stem) * 1e-9 for i in frames], t, atol=0.001, rtol=0):
            raise ValueError("frame stamps do not match")
    qa = q * Rotation.from_matrix(rig.C.T)
    cv2.setRNGSeed(17)
    result = []
    with dest.open("x") as fp:
        w = csv.writer(fp)
        w.writerow("i j n reverse_m error_px angle_rad dx dy dz".split())
        # Sparse keyframes at a 30 Hz capture rate. Short pairs handle
        # translation, longer reobservations constrain accumulated drift.
        for j in range(2, len(t), 2):
            for hop, stride in [(2, 2), (6, 4), (18, 8), (60, 20), (240, 60), (900, 180)]:
                i = j - hop
                if i < 0 or j % stride or br[i : j + 1].any() or (np.diff(t[i : j + 1]) > 0.075).any():
                    continue
                prior = qa[j].inv() * qa[i]
                if prior.magnitude() > 0.35:
                    continue
                edge = rig.edge(frames[i], frames[j], prior)
                if edge is not None:
                    w.writerow(edge)
                    result.append(edge)
            if j % 200 == 0:
                fp.flush()
    return np.asarray(result, dtype=float).reshape(-1, 9)


def refine(track, edges):
    """Solve relative translation factors. Anchor the gauge at the first VIO pose."""
    frames, t, x, q, br, rows = track
    n = len(frames)
    y = x.copy()
    if len(edges) == 0:
        return y
    i, j = edges[:, :2].astype(int).T - frames[0]
    if (i < 0).any() or (j >= n).any() or (j <= i).any():
        raise ValueError("invalid interval")
    dt = t[j] - t[i]
    target = q[i].apply(edges[:, 6:9])
    # Avoid distant/incorrect triangulations, bad gaps and bridges across resets.
    bad = np.cumsum(br | np.r_[False, np.diff(t) > 0.075])
    good = (bad[j] == bad[i]) & ~br[i] & (norm(target) < np.minimum(1.0, dt * 8.0))
    i, j, target, edges = i[good], j[good], target[good], edges[good]
    if not len(i):
        return y
    # Work on corrections to odometry. An unconstrained interval keeps its
    # measured increment. Long gaps between visual islands cannot be closed.
    motion = np.diff(x, axis=0)
    change = target - (x[j] - x[i])
    # Empirical relative weights in metres, not calibrated uncertainties.
    # A large jump is a weaker prior. Weight image edges by the two-view
    # consistency, length and pixel residual rather than treating them as truth.
    sig = 0.007 + 0.20 * norm(motion)
    obs = 0.003 + 0.35 * edges[:, 3] + 0.025 * norm(target) + 0.005 * edges[:, 4]
    a = np.arange(n - 1)
    start = np.r_[a, i]
    end = np.r_[a + 1, j]
    count = len(start)
    H = sparse.coo_matrix(
        (np.tile([-1.0, 1.0], count), (np.repeat(np.arange(count), 2), np.column_stack([start, end]).ravel())),
        shape=(count, n),
    ).tocsr()[:, 1:]
    rhs = np.vstack([np.zeros_like(motion), change])
    std = np.r_[sig, obs]
    weight = std**-2
    for _ in range(4):
        normal = H.T @ sparse.diags(weight)
        c = spsolve((normal @ H).tocsc(), normal @ rhs)
        # Huber loss on visual constraints. Keep the chain connected.
        residual = norm(H @ c - rhs)
        weight[n - 1 :] = 1 / (obs * np.maximum(obs, residual[n - 1 :] / 2.5))
    if not np.isfinite(c).all():
        raise ValueError("nonfinite translation graph solution")
    # Stop the correction at invalid frames and after every reset. Otherwise
    # an arbitrary offset from a previous segment would leak into the next.
    correction = np.vstack([np.zeros(3), c])
    origin = np.maximum.accumulate(
        np.where(br | np.r_[False, np.diff(t) > 0.075] | np.r_[False, br[:-1]], np.arange(n), 0)
    )
    y += correction - correction[origin]
    return y


def save(path, track, y):
    """Export only valid poses. Keep the input IMU velocities and logs untouched."""
    frames, t, x, q, br, rows = track
    with (path / "positions.csv").open("x") as fp, (path / "trajectory.tum").open("x") as tum:
        w = csv.writer(fp)
        w.writerow(
            "frame cam_s pose_stamp_ns x_m y_m z_m qx qy qz qw correction_x_m correction_y_m correction_z_m".split()
        )
        for idx, row in enumerate(rows):
            if row["pose_valid"] != "1":
                continue
            stamp = int(row["pose_stamp_ns"])
            if stamp < 0:
                raise ValueError("invalid pose timestamp")
            pose = [*y[idx], *q[idx].as_quat()]
            w.writerow([frames[idx], row["cam_s"], stamp, *pose, *(y[idx] - x[idx])])
            print(f"{stamp//10**9}.{stamp%10**9:09}", *pose, file=tum)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("input", type=Path, help="Replay input directory with cam0/ and cam1/ timestamped BMPs")
    parser.add_argument("config", type=Path, help="Rectified Kalibr camera chain YAML used for the replay")
    parser.add_argument("drift", type=Path, help="Original replay drift.csv")
    parser.add_argument("output", type=Path, help="New output directory")
    args = parser.parse_args()
    cv2.setNumThreads(1)
    track = read(args.drift)
    rig = Stereo(args.config, args.input)
    args.output.mkdir(parents=True, exist_ok=False)
    edges = extract(rig, track, args.output / "edges.csv")
    save(args.output, track, refine(track, edges))
    print(f"{len(edges)} verified stereo edges, output in {args.output}")


if __name__ == "__main__":
    main()
