#!/usr/bin/env python3
"""Compare a KITTI-format trajectory (N x 12, camera frame) with KITTI ground truth.
Usage: eval_kitti.py <estimate.txt> <gt_poses.txt> [label]
Prints ATE (translation RMSE, m; rotation RMSE, deg) without alignment (both trajectories start at
identity) and translation RMSE after SE(3) Umeyama alignment of positions
(aligned rotation error is not reported: the alignment is ill-conditioned on near-straight runs such as seq 04), plus the KITTI relative translational/rotational error
(segments of 100..800 m that fit in the sequence)."""
import sys
import numpy as np

def load(p):
    a = np.loadtxt(p).reshape(-1, 12)
    T = np.tile(np.eye(4), (len(a), 1, 1))
    T[:, :3, :4] = a.reshape(-1, 3, 4)
    return T

def rot_deg(R):
    return np.degrees(np.arccos(np.clip((np.trace(R) - 1) / 2, -1, 1)))

def umeyama(X, Y):  # find R,t minimising |R X + t - Y|
    mx, my = X.mean(0), Y.mean(0)
    U, D, Vt = np.linalg.svd((Y - my).T @ (X - mx))
    S = np.eye(3)
    if np.linalg.det(U) * np.linalg.det(Vt) < 0:
        S[2, 2] = -1
    R = U @ S @ Vt
    return R, my - R @ mx

def kitti_rel(gt, est):
    d = np.concatenate([[0], np.cumsum(np.linalg.norm(np.diff(gt[:, :3, 3], axis=0), axis=1))])
    terr, rerr = [], []
    for L in range(100, 900, 100):
        for f in range(0, len(gt), 10):
            j = np.searchsorted(d, d[f] + L)
            if j >= len(gt):
                break
            Eg = np.linalg.inv(gt[f]) @ gt[j]
            Ee = np.linalg.inv(est[f]) @ est[j]
            E = np.linalg.inv(Ee) @ Eg
            terr.append(np.linalg.norm(E[:3, 3]) / L)
            rerr.append(rot_deg(E[:3, :3]) / L)
    return (100 * np.mean(terr), 100 * np.mean(rerr), len(terr), d[-1]) if terr else (np.nan, np.nan, 0, d[-1])

est, gt = load(sys.argv[1]), load(sys.argv[2])
label = sys.argv[3] if len(sys.argv) > 3 else sys.argv[1]
n = min(len(est), len(gt))
est, gt = est[:n], gt[:n]
pe, pg = est[:, :3, 3], gt[:, :3, 3]
ate_raw = np.sqrt(np.mean(np.sum((pe - pg) ** 2, 1)))
rot_raw = np.sqrt(np.mean([rot_deg(g[:3, :3].T @ e[:3, :3]) ** 2 for g, e in zip(gt, est)]))
R, t = umeyama(pe, pg)
pa = pe @ R.T + t
ate_al = np.sqrt(np.mean(np.sum((pa - pg) ** 2, 1)))
tr, rr, nseg, length = kitti_rel(gt, est)
print('[eval] %s: poses=%d (gt %d) length=%.1f m' % (label, n, len(load(sys.argv[2])), length))
print('[eval] %s: ATE unaligned  trans RMSE = %.3f m, rot RMSE = %.3f deg, final pos err = %.3f m'
      % (label, ate_raw, rot_raw, np.linalg.norm(pe[-1] - pg[-1])))
print('[eval] %s: ATE SE3-aligned trans RMSE = %.3f m (Umeyama on positions)' % (label, ate_al))
print('[eval] %s: KITTI rel. error = %.3f %% trans, %.4f deg/100m rot (%d segments)' % (label, tr, rr, nseg))
print('ATE_ALIGNED=%.4f ATE_RAW=%.4f POSES=%d' % (ate_al, ate_raw, n))
