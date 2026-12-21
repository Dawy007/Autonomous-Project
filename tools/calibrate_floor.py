"""Lens, tilt and lean of the CSI camera from photos of the chessboard page lying on the FLOOR.

    scp -r pi-ip:hw_tests/calib_floor tools/
    python3 calibrate_floor.py [folder] [lens_height_m] [square_mm] [output.yaml]
    python3 calibrate_floor.py --mount [folder]      the mount was moved: 3 photos, keeps the lens values

All pages lie on one plane at a known distance below the lens, which pins the focal length much better than
a board held in the air (simulated: 0.5 px against 7 px). Writes the file csi_camera_node reads.
"""
import glob
import os
import sys

import cv2
import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
BOARD = (9, 6)
SIZE = (648, 486)


def find(gray):
    ok, c = cv2.findChessboardCornersSB(gray, BOARD, flags=cv2.CALIB_CB_ACCURACY)
    if not ok:
        return None
    c = c.reshape(BOARD[1], BOARD[0], 2).astype(np.float64)
    along, across = c[2, 5] - c[2, 3], c[3, 4] - c[1, 4]
    if along[0] * across[1] - along[1] * across[0] > 0:       # the detector may number the corners either way
        c = c[:, ::-1]                                        # round; every page must have the same sense
    return c.reshape(-1, 2)


def page(square_m):
    return (np.mgrid[0:BOARD[0], 0:BOARD[1]].T.reshape(-1, 2) - [4, 2.5]) * square_m


def rotation(pitch, roll):
    """floor frame (x right, y down, z forward) -> camera"""
    cp, sp, cr, sr = np.cos(pitch), np.sin(pitch), np.cos(roll), np.sin(roll)
    return np.array([[cr, sr, 0], [-sr, cr, 0], [0, 0, 1]]) @ np.array([[1, 0, 0], [0, cp, -sp], [0, sp, cp]])


def lens(c, P):
    """c = fx, fy, cx, cy, k1, k2 (OpenCV fisheye model)"""
    r = np.hypot(P[:, 0], P[:, 1])
    th = np.arctan2(r, P[:, 2])
    q = np.where(r > 1e-9, th * (1 + c[4] * th ** 2 + c[5] * th ** 4) / np.maximum(r, 1e-9), 1)
    return np.stack([c[0] * q * P[:, 0] + c[2], c[1] * q * P[:, 1] + c[3]], 1)


def project(c, g, v, G):
    """g = pitch, roll, height;  v = page position right, forward and its turn on the floor"""
    co, si = np.cos(v[2]), np.sin(v[2])
    X = G @ np.array([[co, si], [-si, co]]) + v[:2]
    return lens(c, np.c_[X[:, 0], np.full(len(X), g[2]), X[:, 1]] @ rotation(g[0], g[1]).T)


def matrices(c):
    return np.array([[c[0], 0, c[2]], [0, c[1], c[3]], [0, 0, 1.0]]), np.array([c[4], c[5], 0.0, 0.0])


def place(c, pts, G):
    """first guess of the floor plane and every page position, for a given lens"""
    K, D = matrices(c)
    poses, normals = [], []
    for p in pts:
        u = cv2.fisheye.undistortPoints(p.reshape(-1, 1, 2), K, D.reshape(4, 1))
        _, r, t = cv2.solvePnP(np.c_[G, np.zeros(len(G))].reshape(-1, 1, 3), u, np.eye(3), None)
        R, t = cv2.Rodrigues(r)[0], t.ravel()
        poses.append((R, t))
        normals.append(R[:, 2] * np.sign(R[:, 2] @ t))
    n = np.median(normals, 0)
    n /= np.linalg.norm(n)
    g = np.array([np.arctan2(n[2], n[1]), np.arcsin(np.clip(n[0], -1, 1)), np.median([n @ t for _, t in poses])])
    W = rotation(g[0], g[1]).T
    return g, [np.array([(W @ t)[0], (W @ t)[2], np.arctan2((W @ R)[2, 0], (W @ R)[0, 0])]) for R, t in poses]


def fit(pts, G, height, c0=(384, 384, 300, 248, -0.03, 0), steps=40, height_sd=0.003):
    c = np.array(c0, float)
    g, V = place(c, pts, G)
    lam = 1e-3

    def cost(c, g, V):
        R = [(project(c, g, v, G) - p).ravel() for v, p in zip(V, pts)]
        e = np.array([np.sqrt(2 * np.mean(r * r)) for r in R])
        w = 1 / (1 + (e / 0.6) ** 2)                      # a disturbed page counts less
        return R, w, e, sum(k * (r @ r) for k, r in zip(w, R)) + ((g[2] - height) / height_sd) ** 2
    R, w, e, f = cost(c, g, V)
    for _ in range(steps):
        M, b, parts = np.zeros((9, 9)), np.zeros(9), []
        for i, v in enumerate(V):
            base, J, Jv = project(c, g, v, G), np.zeros((2 * len(G), 9)), np.empty((2 * len(G), 3))
            for k in range(6):
                h, d = (1e-3 if k < 4 else 1e-6), c.copy()
                d[k] += h
                J[:, k] = ((project(d, g, v, G) - base) / h).ravel()
            for k in range(3):
                d, d2 = g.copy(), v.copy()
                d[k] += 1e-6
                d2[k] += 1e-6
                J[:, 6 + k] = ((project(c, d, v, G) - base) / 1e-6).ravel()
                Jv[:, k] = ((project(c, g, d2, G) - base) / 1e-6).ravel()
            C = w[i] * Jv.T @ Jv
            Ci = np.linalg.inv(C + lam * np.diag(np.diag(C)))
            X, gv = w[i] * J.T @ Jv, w[i] * Jv.T @ R[i]
            M += w[i] * J.T @ J - X @ Ci @ X.T
            b += w[i] * J.T @ R[i] - X @ Ci @ gv
            parts.append((Ci, X, gv))
        M[8, 8] += 1 / height_sd ** 2
        b[8] += (g[2] - height) / height_sd ** 2
        d = -np.linalg.solve(M + np.diag(lam * np.diag(M) + 1e-9), b)
        c2, g2 = c + d[:6], g + d[6:]
        V2 = [v - Ci @ (gv + X.T @ d) for v, (Ci, X, gv) in zip(V, parts)]
        new = cost(c2, g2, V2)
        if new[3] < f:
            small = f - new[3] < 1e-7 * f
            c, g, V, (R, w, e, f), lam = c2, g2, V2, new, max(lam / 5, 1e-9)
        else:
            lam, small = lam * 8, lam > 1e6
        if small:
            break
    return c, g, V, e


def on_floor(c, g, p):
    """picture point -> (forward, left) on the floor in m, measured from below the lens"""
    K, D = matrices(c)
    u = cv2.fisheye.undistortPoints(np.asarray(p, float).reshape(-1, 1, 2), K, D.reshape(4, 1)).reshape(-1, 2)
    y = np.c_[u, np.ones(len(u))] @ rotation(g[0], g[1])
    s = g[2] / y[:, 1]
    return np.c_[y[:, 2] * s, -y[:, 0] * s]


def mount(folder):
    """Tilt, lean and height after the mount was moved. The lens itself does not change."""
    import yaml
    path = os.path.join(HERE, '..', 'ros2_ws', 'src', 'rc_car_hardware', 'config', 'csi_camera.yaml')
    with open(path) as f:
        text = f.read()
    y = yaml.safe_load(text)
    c = np.array([y['K'][0], y['K'][4], y['K'][2], y['K'][5], *y['D'][:2]])
    K, D = matrices(c)
    G, rows = page(0.025), []
    for f in sorted(glob.glob(os.path.join(folder, 'board_*.png'))):
        p = find(cv2.imread(f, 0))
        if p is None:
            continue
        g, v = place(c, [p], G)
        e = float(np.sqrt(np.mean(np.sum((project(c, g, v[0], G) - p) ** 2, 1))))
        rows.append((np.degrees(g[0]), np.degrees(g[1]), g[2], e))
        print('%s: tilt %.2f, lean %+.2f, height %.1f cm, error %.2f px' % (
            os.path.basename(f), rows[-1][0], rows[-1][1], 100 * g[2], e))
    if not rows:
        raise SystemExit('page not found in any photo')
    r = np.median(np.array(rows), 0)
    print('NOW: tilt %.2f, lean %+.2f, height %.1f cm   (before: %.2f, %+.2f, %.1f cm)' % (
        r[0], r[1], 100 * r[2], y['tilt_deg'], y['roll_deg'], 100 * y['lens_height_m']))
    if np.ptp(np.array(rows)[:, :2], axis=0).max() > 1.5:
        raise SystemExit('photos disagree by more than 1.5 deg: page not flat? nothing written')
    for key, val in (('tilt_deg', '%.3f' % r[0]), ('roll_deg', '%.3f' % r[1]), ('lens_height_m', '%.4f' % r[2])):
        text = '\n'.join('%s: %s' % (key, val) if ln.startswith(key + ':') else ln for ln in text.split('\n'))
    with open(path, 'w', newline='\n') as f:
        f.write(text)
    print('wrote', os.path.normpath(path))


def main():
    if '--mount' in sys.argv:
        rest = [a for a in sys.argv[1:] if a != '--mount']
        return mount(rest[0] if rest else os.path.join(HERE, 'calib_mount'))
    arg = lambda i, d: type(d)(sys.argv[i]) if len(sys.argv) > i else d
    folder, height, square = arg(1, os.path.join(HERE, 'calib_floor')), arg(2, 0.18), arg(3, 25.0)
    out = arg(4, os.path.join(HERE, '..', 'ros2_ws', 'src', 'rc_car_hardware', 'config', 'csi_camera.yaml'))
    files = sorted(glob.glob(os.path.join(folder, 'board_*.png')))
    found = [(f, find(cv2.imread(f, 0))) for f in files]
    found = [(f, p) for f, p in found if p is not None]
    pts, G = [p for _, p in found], page(square / 1000)
    print('page found in %d of %d photos' % (len(pts), len(files)))
    if len(pts) < 8:
        raise SystemExit('need at least 8 photos')
    c, g, V, e = fit(pts, G, height)
    bad = e > max(1.0, 3 * np.median(e))
    if bad.any() and (~bad).sum() >= 8:
        print('left out:', ', '.join('%s (%.1f px)' % (os.path.basename(f), x) for (f, _), x, b in zip(found, e, bad) if b))
        pts = [p for p, b in zip(pts, bad) if not b]
        c, g, V, e = fit(pts, G, height, c)
    # honest check: fit without some pages, then measure those pages on the floor; squares must be true size
    size, spread = [], []
    for k in range(4):
        train = [p for i, p in enumerate(pts) if i % 4 != k]
        ct, gt = fit(train, G, height, c)[:2]
        spread.append(np.r_[ct[:4], np.degrees(gt[0])])
        for p in pts[k::4]:
            q = on_floor(ct, gt, p).reshape(BOARD[1], BOARD[0], 2)
            size.append((np.linalg.norm(q[0, -1] - q[0, 0]) + np.linalg.norm(q[-1, -1] - q[-1, 0])) / 2 / (8 * square / 1000) - 1)
    size, spread = 100 * np.array(size), np.ptp(spread, axis=0)
    X = np.vstack(V)
    print('fit error %.2f px, pages %.2f-%.2f m ahead' % (np.median(e), X[:, 1].min(), X[:, 1].max()))
    print('focal %.1f / %.1f px, centre %.1f / %.1f, moves by %.1f / %.1f px when photos are left out' % (*c[:4], spread[0], spread[2]))
    print('camera: tilt %.2f deg down (moves %.2f), lean %+.2f deg, height %.3f m' % (np.degrees(g[0]), spread[4], np.degrees(g[1]), g[2]))
    print('size of pages the fit had not seen: %+.1f %% on average, worst %+.1f %%' % (size.mean(), size[np.abs(size).argmax()]))
    good = np.median(e) < 0.6 and np.abs(size).max() < 3 and spread[0] < 8
    print('GOOD' if good else 'CHECK: not reliable yet')
    K, D = matrices(c)
    with open(out, 'w', newline='\n') as f:
        f.write('# CSI camera (OV5647 wide) from calibrate_floor.py: %d floor photos, error %.2f px%s\n' % (len(pts), np.median(e), '' if good else ' - NOT RELIABLE'))
        f.write('model: fisheye\nwidth: %d\nheight: %d\nK: [%s]\nD: [%s]\n' % (*SIZE, ', '.join('%.6f' % v for v in K.ravel()), ', '.join('%.8f' % v for v in D)))
        f.write('# mount, measured in the same photos\ntilt_deg: %.3f\nroll_deg: %.3f\nlens_height_m: %.4f\n' % (np.degrees(g[0]), np.degrees(g[1]), g[2]))
    print('wrote', os.path.normpath(out))


if __name__ == '__main__':
    main()
