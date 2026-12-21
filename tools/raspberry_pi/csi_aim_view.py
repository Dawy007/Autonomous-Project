#!/usr/bin/env python3
"""Aim the CSI camera on its mount: live straightened view with the angles read from the two lane tapes.

    python3 csi_aim_view.py [port]      then open http://<pi-address>:8080   (car drivers must be stopped)

Stand the car CENTRED and STRAIGHT in a lane first. The green line is where the lens really points (its
centre is not the middle of the picture). The lane's end point (dot) belongs on that line.
Tilt and lean come from the tapes too, using the known lens height and tape spacing.
"""
import math
import os
import signal
import sys
import threading
import time
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer

sys.path.insert(0, os.path.expanduser('~/ros2_ws/src/rc_car_hardware'))
import cv2
import numpy as np
import yaml

from rc_car_hardware.csi_capture import CsiCamera, Rectifier

W, H, F, VT = 640, 360, 260.0, 20.0
SPACING = 0.445                                   # tape centre to tape centre, right lane
cond, stop, latest = threading.Condition(), threading.Event(), {'jpg': None, 'n': 0}


def find_tapes(img):
    """the two tall thin dark lines, as (slope, offset): column = slope * row + offset"""
    L = cv2.GaussianBlur(cv2.cvtColor(img, cv2.COLOR_BGR2GRAY), (5, 5), 0).astype(np.float32)
    ratio = np.interp(np.arange(H), [118, 353], [0.10, 0.38])[:, None]
    m = (L < cv2.morphologyEx(L, cv2.MORPH_CLOSE, np.ones((9, 41))) * (1 - ratio)).astype(np.uint8)
    m[:125] = 0
    n, lab, st, _ = cv2.connectedComponentsWithStats(m)
    lines = []
    for i in range(1, n):
        x, y, w, h, a = st[i]
        if h < 70 or a / h > 45:
            continue
        rows, cols = np.nonzero(lab[y:y + h, x:x + w] == i)
        q = np.polyfit(rows + y, cols + x, 1)
        for _ in range(3):
            e = np.abs(np.polyval(q, rows + y) - cols - x)
            k = e < np.interp(rows + y, [120, 350], [5, 16])
            if k.sum() < 60:
                break
            q = np.polyfit((rows + y)[k], (cols + x)[k], 1)
        lines.append((h, q))
    left = [t for t in lines if np.polyval(t[1], 330) < W / 2]
    right = [t for t in lines if np.polyval(t[1], 330) > W / 2]
    return (max(left, key=lambda t: t[0])[1], max(right, key=lambda t: t[0])[1]) if left and right else None


def angles(tapes, height):
    """view angles against the lane: (tilt, lean, sideways + = points left, car offset + = right of centre)"""
    normals = []
    for a, b in tapes:
        r = [np.array([(a * v + b - W / 2) / F, (v - H / 2) / F, 1.0]) for v in (150.0, 340.0)]
        normals.append(np.cross(r[0], r[1]))
    end = np.cross(normals[0], normals[1])
    end *= np.sign(end[2]) / np.linalg.norm(end)
    # look along the lane: direction of each tape around the end point gives lean and position
    up = np.array([0, 1, 0]) - end[1] * end
    up /= np.linalg.norm(up)
    side = np.cross(up, end)
    ang = []
    for a, b in tapes:
        r = np.array([(a * 340.0 + b - W / 2) / F, (340.0 - H / 2) / F, 1.0])
        ang.append(math.atan2(r @ side, r @ up))
    best = min(np.linspace(-0.3, 0.3, 601), key=lambda c: abs(
        (math.atan((c + SPACING / 2) / height) - math.atan((c - SPACING / 2) / height)) - (ang[1] - ang[0])
        ) + 1e-3 * abs(c - (ang[0] + ang[1]) / 2 * height))
    lean = (ang[0] + ang[1]) / 2 - (math.atan((best + SPACING / 2) / height) + math.atan((best - SPACING / 2) / height)) / 2
    # floor direction in the picture frame, then the three mount angles (same order as Rectifier._camera)
    down = math.cos(lean) * up + math.sin(lean) * side
    tilt, roll = math.asin(down[2]), math.atan2(down[0], down[1])
    fwd = Rectifier._camera(math.degrees(tilt), math.degrees(roll)).T @ end
    return math.degrees(tilt), math.degrees(roll), math.degrees(math.atan2(fwd[0], fwd[2])), -best, end


def capture():
    with open(os.path.expanduser('~/ros2_ws/src/rc_car_hardware/config/csi_camera.yaml')) as f:
        calib = yaml.safe_load(f)
    view = Rectifier({**calib, 'yaw_deg': 0.0}, W, H, F, VT)
    cam = CsiCamera(fps=10, max_exposure_ms=60, max_gain=8)
    smooth = None
    try:
        while not stop.is_set():
            img = view(cam.to_bgr(cam.read()))
            tapes = find_tapes(img)
            cv2.line(img, (W // 2, 60), (W // 2, H), (0, 255, 0), 1)
            text, colour = 'both tapes not found', (0, 80, 255)
            if tapes:
                now = np.array(angles(tapes, calib['lens_height_m'])[:4])
                smooth = now if smooth is None or np.abs(now - smooth)[:3].max() > 4 else 0.8 * smooth + 0.2 * now
                for a, b in tapes:
                    cv2.line(img, (int(a * 355 + b), 355), (int(a * 90 + b), 90), (0, 255, 255), 1)
                vr = (tapes[1][1] - tapes[0][1]) / (tapes[0][0] - tapes[1][0])
                cv2.circle(img, (int(tapes[0][0] * vr + tapes[0][1]), int(vr)), 6, (255, 200, 0), 2)
                t, lean, yaw, off = smooth
                points = -yaw                                  # lane end right of the line = camera points left
                ok = abs(points) < 0.7
                text = 'SIDEWAYS OK' if ok else 'camera points %.1f deg %s: turn it %s' % (
                    abs(points), 'RIGHT' if points > 0 else 'LEFT', 'left' if points > 0 else 'right')
                colour = (0, 255, 0) if ok else (0, 220, 255)
                cv2.putText(img, 'tilt %.1f deg down   lean %+.1f   car %.0f cm %s of the lane centre' % (
                    calib['tilt_deg'] + t - VT, lean + calib['roll_deg'], abs(off * 100), 'right' if off > 0 else 'left'),
                    (8, 42), 0, 0.48, (255, 255, 255), 1, cv2.LINE_AA)
            cv2.rectangle(img, (0, 0), (W, 24), (0, 0, 0), -1)
            cv2.putText(img, text, (8, 17), 0, 0.55, colour, 1, cv2.LINE_AA)
            with cond:
                latest.update(jpg=cv2.imencode('.jpg', img, [cv2.IMWRITE_JPEG_QUALITY, 80])[1].tobytes(), n=latest['n'] + 1,
                              text=text, values=None if smooth is None else [round(float(x), 2) for x in smooth])
                cond.notify_all()
    finally:
        cam.close()


class Handler(BaseHTTPRequestHandler):
    def log_message(self, *a):
        pass

    def do_GET(self):
        self.send_response(200)
        try:
            if self.path == '/values':
                self.end_headers()
                self.wfile.write(('%s | tilt, lean, yaw, offset: %s\n' % (latest.get('text'), latest.get('values'))).encode())
            elif self.path != '/stream':
                self.send_header('Content-Type', 'text/html')
                self.end_headers()
                self.wfile.write(b"<body style='margin:0;background:#111'><img src=/stream "
                                 b"style='width:100%;max-width:1100px;display:block;margin:auto'>")
            else:
                self.send_header('Content-Type', 'multipart/x-mixed-replace; boundary=frame')
                self.end_headers()
                seen = -1
                while not stop.is_set():
                    with cond:
                        cond.wait_for(lambda: latest['n'] != seen or stop.is_set(), timeout=5)
                        jpg, seen = latest['jpg'], latest['n']
                    if jpg:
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
