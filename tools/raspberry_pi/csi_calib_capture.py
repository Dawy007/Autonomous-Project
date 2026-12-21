#!/usr/bin/env python3
"""Collect chessboard photos for the lens calibration, with a live view in the browser.

    python3 csi_calib_capture.py [port] [--hand]        then open http://<pi-address>:8080

Default, FLOOR mode: lay the page flat on the floor in front of the car, take the hands away, wait for the
green flash, slide it to another place or turn it, repeat. Then on the laptop: calibrate_floor.py
--mount: the camera was moved on its mount: 3 photos, then calibrate_floor.py --mount.
--hand: the older way, described below.

Hold the printed board (9x6 inner corners), glued FLAT on something stiff, in front of the camera. A
photo is saved by itself when the board is found, flat, held still, and in a new position. Green cells =
areas already covered. Reach the edges and corners of the picture, near and far, and tilt the board
clearly in at least half of the photos: only tilted views fix the focal length. Then on the laptop:
    calibrate_csi.py
"""
import glob
import os
import signal
import sys
import threading
import time

sys.path.insert(0, os.path.expanduser('~/ros2_ws/src/rc_car_hardware'))
import cv2
import numpy as np
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer

from rc_car_hardware.csi_capture import IMG_H, IMG_W, CsiCamera

BOARD = (9, 6)
WANT = 30
WANT_TILTED, TILT_DEG = 15, 25
MAX_BEND_PX = 0.8           # a stiff board gives 0.1-0.5, the loose sheet gave up to 3
# Rough lens from the first session (2026-12-21, photos of a loose sheet): good enough to spot a bent page.
ROUGH_K = np.array([[386.0, 0, 279.0], [0, 385.0, 249.0], [0, 0, 1.0]])
ROUGH_D = np.array([[-0.027], [-0.010], [0.0], [0.0]])
SHEET = np.zeros((BOARD[0] * BOARD[1], 1, 3))
SHEET[:, 0, :2] = np.mgrid[0:BOARD[0], 0:BOARD[1]].T.reshape(-1, 2) * 0.025
GX, GY = 6, 4
HAND, MOUNT = '--hand' in sys.argv, '--mount' in sys.argv
if MOUNT:
    sys.argv.remove('--mount')
if HAND:
    sys.argv.remove('--hand')
else:
    WANT, WANT_TILTED, MAX_BEND_PX = 16, 0, 4.0          # the floor keeps the page flat
OUT = os.path.expanduser('~/hw_tests/calib' if HAND else '~/hw_tests/calib_mount' if MOUNT else '~/hw_tests/calib_floor')
if MOUNT:
    WANT = 3                                              # mount moved: 3 photos of the page on the floor
stop = threading.Event()
cond = threading.Condition()
latest = {'jpg': None, 'n': 0}


def find(gray):
    # the sector-based detector: 0.1 s on the Pi and works in the dark (the classic one: 2.4 s, misses 3 of 10)
    ok, c = cv2.findChessboardCornersSB(gray, BOARD)
    return c.reshape(-1, 2) if ok else None


def shape(c):
    """(how far the sheet is from flat in px, tilt to the camera in degrees)"""
    u = cv2.fisheye.undistortPoints(c.reshape(-1, 1, 2).astype(np.float64), ROUGH_K, ROUGH_D)
    ok, r, t = cv2.solvePnP(SHEET, u, np.eye(3), None)
    if not ok:
        return 99.0, 0.0
    q = cv2.fisheye.projectPoints(SHEET.reshape(1, -1, 3), r, t, ROUGH_K, ROUGH_D)[0].reshape(-1, 2)
    tilt = np.degrees(np.arccos(min(1.0, abs(cv2.Rodrigues(r)[0][2, 2]))))
    return float(np.sqrt(((q - c) ** 2).sum(1).mean())), float(tilt)


def cells(c):
    return {(int(x * GX / IMG_W), int(y * GY / IMG_H)) for x, y in c
            if 0 <= x < IMG_W and 0 <= y < IMG_H}


def new_pose(c, saved):
    # not a repeat of a saved view (corner order may be reversed when the board is turned)
    return all(min(np.abs(c - s).mean(), np.abs(c[::-1] - s).mean()) > 18 for s in saved)


def capture():
    os.makedirs(OUT, exist_ok=True)
    saved, covered, tilted = [], set(), 0
    for f in sorted(glob.glob(OUT + '/board_*.png')):          # continue an earlier session
        c = find(cv2.imread(f, 0))
        if c is not None:
            saved.append(c)
            covered |= cells(c)
            tilted += shape(c)[1] >= TILT_DEG
    count = len(glob.glob(OUT + '/board_*.png'))
    # nothing moves in floor mode: long exposure, low gain = bright and clean
    cam = CsiCamera(fps=15, max_exposure_ms=40, max_gain=8) if HAND else CsiCamera(fps=9, max_exposure_ms=100, max_gain=8)
    prev, still, msg, flash, last = None, 0, 'show the board', 0.0, 0.0
    try:
        while not stop.is_set():
            buf = cam.read()
            if time.monotonic() - last < 0.12:
                continue
            last = time.monotonic()
            img = cam.to_bgr(buf)
            c = find(cv2.cvtColor(img, cv2.COLOR_BGR2GRAY))
            show = img.copy()
            if c is None:
                prev, still, msg = None, 0, 'show the whole page, closer to the car'
            else:
                still = still + 1 if prev is not None and np.abs(c - prev).mean() < 1.0 else 0
                prev = c
                cv2.drawChessboardCorners(show, BOARD, c.reshape(-1, 1, 2).astype(np.float32), True)
                bend, tilt = shape(c)
                if bend > MAX_BEND_PX and still >= 1:
                    msg = 'PAGE IS BENT (%.1f px): glue it flat on something stiff' % bend
                elif not new_pose(c, saved):
                    msg = 'saved already: move, tilt, or go to an empty cell'
                elif still < 2:
                    msg = 'hold still...'
                else:
                    cv2.imwrite('%s/board_%03d.png' % (OUT, count), img)
                    count += 1
                    saved.append(c)
                    covered |= cells(c)
                    tilted += tilt >= TILT_DEG
                    flash, still = time.monotonic(), 0
                    print('saved %d, cells %d/%d' % (count, len(covered), GX * GY), flush=True)
            for x, y in covered:
                p = (x * IMG_W // GX, y * IMG_H // GY)
                q = ((x + 1) * IMG_W // GX, (y + 1) * IMG_H // GY)
                cv2.rectangle(show, (p[0] + 3, p[1] + 3), (q[0] - 3, q[1] - 3), (0, 170, 0), 1)
            if time.monotonic() - flash < 0.5:
                cv2.rectangle(show, (0, 0), (IMG_W - 1, IMG_H - 1), (0, 255, 0), 12)
            done = count >= WANT and len(covered) >= (GX * GY - 4 if HAND else 0 if MOUNT else 12) and tilted >= WANT_TILTED
            if HAND and c is not None and count >= WANT // 2 and tilted < count // 2 and msg.startswith(('saved', 'hold')):
                msg = 'tilt the board more'
            cv2.rectangle(show, (0, 0), (IMG_W, 46), (0, 0, 0), -1)
            cv2.putText(show, '%d/%d photos   %s%d areas' % (
                count, WANT, '%d/%d tilted   ' % (tilted, WANT_TILTED) if HAND else '', len(covered)), (6, 17), 0, 0.5, (255, 255, 255), 1, cv2.LINE_AA)
            cv2.putText(show, 'DONE, you can stop' if done else msg, (6, 38), 0, 0.55,
                        (0, 255, 0) if done else (0, 80, 255) if 'BENT' in msg else (0, 220, 255), 1, cv2.LINE_AA)
            cv2.putText(show, cam.status(), (6, IMG_H - 8), 0, 0.4, (200, 200, 200), 1, cv2.LINE_AA)
            with cond:
                latest.update(jpg=cv2.imencode('.jpg', show, [cv2.IMWRITE_JPEG_QUALITY, 80])[1].tobytes(),
                              n=latest['n'] + 1)
                cond.notify_all()
    finally:
        cam.close()


class Handler(BaseHTTPRequestHandler):
    def log_message(self, *a):
        pass

    def do_GET(self):
        self.send_response(200)
        try:
            if self.path != '/stream':
                self.send_header('Content-Type', 'text/html')
                self.end_headers()
                self.wfile.write(b"<body style='margin:0;background:#111'><img src=/stream "
                                 b"style='width:100%;max-width:972px;display:block;margin:auto'>")
                return
            self.send_header('Content-Type', 'multipart/x-mixed-replace; boundary=frame')
            self.end_headers()
            seen = -1
            while not stop.is_set():
                with cond:
                    cond.wait_for(lambda: latest['n'] != seen or stop.is_set(), timeout=5)
                    jpg, new = latest['jpg'], latest['n'] != seen
                    seen = latest['n']
                if jpg and new:
                    self.wfile.write(b'--frame\r\nContent-Type: image/jpeg\r\n\r\n' + jpg + b'\r\n')
        except (BrokenPipeError, ConnectionResetError):
            pass


if __name__ == '__main__':
    for s in (signal.SIGTERM, signal.SIGINT):
        signal.signal(s, lambda *a: stop.set())
    srv = ThreadingHTTPServer(('0.0.0.0', int(sys.argv[1]) if len(sys.argv) > 1 else 8080), Handler)
    srv.daemon_threads = True
    threading.Thread(target=srv.serve_forever, daemon=True).start()
    print('open http://<pi-address>:%d' % srv.server_port, flush=True)
    capture()
