#!/usr/bin/env python3
"""Live browser view of the CSI camera (OV5647, wide lens), for setting its height and tilt.

    python3 csi_live_view.py [port]        then open http://<pi-address>:8080 on the laptop

Needs no ROS and no libcamera: reads raw 10-bit Bayer frames from the sensor in its full-view
1296x972 mode, bins them to a 648x486 colour image, and runs its own exposure/gain and white balance.
(2026-12-21: both packaged libcamera builds, Ubuntu 0.2.0 and ROS 0.8.0, crash on this Pi.)

Pages: /  view with buttons    /stream[?grid=0&flip=1]  MJPEG    /snapshot.jpg  one clean frame
Only one program can use the camera at a time.
"""
import re
import signal
import subprocess
import sys
import threading
import time
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from urllib.parse import parse_qs, urlparse

import cv2
import numpy as np

PORT = int(sys.argv[1]) if len(sys.argv) > 1 else 8080
VIDEO, SENSOR = '/dev/video0', '/dev/v4l-subdev0'
W, H = 1296, 972
BLACK = 16                  # OV5647 black level, 8-bit scale
TARGET = 105                # wanted mean brightness of the final image
GAMMA = np.clip(255 * (np.arange(256) / 255.0) ** (1 / 2.0), 0, 255).astype(np.uint8)

latest = {'img': None, 'n': 0, 'info': ''}
cond = threading.Condition()
stop = threading.Event()


def sh(*args):
    return subprocess.run(args, capture_output=True, text=True)


def ctrl_range(name):
    m = re.search(r'\b%s\b.*?min=(\d+) max=(\d+)' % name, sh('v4l2-ctl', '-d', SENSOR, '-L').stdout)
    return (int(m.group(1)), int(m.group(2))) if m else (0, 0)


def set_ctrl(**kw):
    sh('v4l2-ctl', '-d', SENSOR, '-c', ','.join('%s=%d' % kv for kv in kw.items()))


def capture():
    sh('v4l2-ctl', '-d', SENSOR, '--set-subdev-fmt', 'pad=0,width=%d,height=%d,code=0x300e' % (W, H))
    r = sh('v4l2-ctl', '-d', VIDEO, '--set-fmt-video=width=%d,height=%d,pixelformat=pGAA' % (W, H))
    fmt = sh('v4l2-ctl', '-d', VIDEO, '--get-fmt-video').stdout
    stride = int(re.search(r'Bytes per Line\s*:\s*(\d+)', fmt).group(1))
    size = int(re.search(r'Size Image\s*:\s*(\d+)', fmt).group(1))
    print('format:', re.search(r'Width/Height\s*:\s*(\S+)', fmt).group(1), 'stride', stride, 'size', size,
          r.stderr.strip(), flush=True)
    emin, emax = ctrl_range('exposure')
    gmin, gmax = ctrl_range('analogue_gain')
    emax = min(emax, 900)
    gmax = min(gmax, 160)                 # 10x: beyond that the picture is mostly noise
    exposure, gain = emax // 2, gmin * 2
    set_ctrl(auto_exposure=1, gain_automatic=0, exposure=exposure, analogue_gain=gain)
    proc = subprocess.Popen(['v4l2-ctl', '-d', VIDEO, '--stream-mmap=4', '--stream-to=-'],
                            stdout=subprocess.PIPE, stderr=subprocess.DEVNULL, bufsize=0)
    buf = bytearray(size)
    wb = np.array([1.6, 1.0, 1.5])        # B, G, R gains, then grey-world adapts them
    last_out = last_ae = 0.0
    try:
        while not stop.is_set():
            view, got = memoryview(buf), 0
            while got < size:
                k = proc.stdout.readinto(view[got:])
                if not k:
                    raise RuntimeError('camera stream ended')
                got += k
            now = time.monotonic()
            if now - last_out < 0.09:     # ~11 pictures/s is plenty for aiming; skip the rest undecoded
                continue
            last_out = now
            raw = np.frombuffer(buf, np.uint8)[:stride * H].reshape(H, stride)[:, :W * 5 // 4]
            raw = raw.reshape(H, W // 4, 5)[:, :, :4].reshape(H, W)     # top 8 of the 10 bits
            b, g, r_ = raw[0::2, 1::2], cv2.addWeighted(raw[0::2, 0::2].copy(), 0.5, raw[1::2, 1::2].copy(), 0.5, 0), raw[1::2, 0::2]
            planes = [cv2.subtract(p.copy(), BLACK) for p in (b, g, r_)]
            means = np.array([max(p[::8, ::8].mean(), 0.5) for p in planes])
            wb += 0.1 * (np.clip(means[1] / means, 0.5, 4.0) - wb)
            out = [cv2.LUT(cv2.convertScaleAbs(p, alpha=float(k) * 255 / (255 - BLACK)), GAMMA) for p, k in zip(planes, wb)]
            img = cv2.merge(out)
            level = float(out[1][::8, ::8].mean())
            if now - last_ae > 0.35 and abs(level - TARGET) > 8:
                last_ae = now
                # brightness ~ sqrt(exposure x gain) after the gamma; damped step, exposure first
                want = exposure * gain * float(np.clip((TARGET / max(level, 4.0)) ** 2, 0.4, 2.5)) ** 0.8
                exposure = int(np.clip(want / gmin, max(emin, 8), emax))
                gain = int(np.clip(want / exposure, gmin, gmax))
                set_ctrl(exposure=exposure, analogue_gain=gain)
            with cond:
                latest.update(img=img, n=latest['n'] + 1,
                              info='exposure %d  gain %.1fx  brightness %.0f' % (exposure, gain / gmin, level))
                cond.notify_all()
    finally:
        proc.terminate()


def grid(img, info):
    h, w = img.shape[:2]
    for f in (0.25, 0.5, 0.75):
        main = f == 0.5
        c = (0, 255, 0) if main else (0, 200, 255)
        cv2.line(img, (0, int(h * f)), (w, int(h * f)), c, 1)
        cv2.putText(img, 'centre' if main else '%d%%' % (100 * f), (4, int(h * f) - 4), 0, 0.42, c, 1, cv2.LINE_AA)
    cv2.line(img, (w // 2, 0), (w // 2, h), (0, 255, 0), 1)
    cv2.putText(img, info, (6, h - 8), 0, 0.42, (255, 255, 255), 1, cv2.LINE_AA)
    return img


PAGE = b"""<!doctype html><meta name=viewport content="width=device-width"><title>Car camera</title>
<body style="margin:0;background:#111;color:#ddd;font:15px system-ui;text-align:center">
<img id=v style="width:100%;max-width:972px;display:block;margin:auto">
<p><label><input type=checkbox id=g checked> grid</label> &nbsp;
<label><input type=checkbox id=f> rotate 180&deg;</label> &nbsp; <a href=/snapshot.jpg style="color:#8cf">snapshot</a></p>
<script>const v=document.getElementById('v'),g=document.getElementById('g'),f=document.getElementById('f');
function u(){v.src='/stream?grid='+(+g.checked)+'&flip='+(+f.checked)+'&t='+Date.now()}g.onchange=f.onchange=u;u()</script>"""


class Handler(BaseHTTPRequestHandler):
    def log_message(self, *a):
        pass

    def head(self, kind):
        self.send_response(200)
        self.send_header('Content-Type', kind)
        self.send_header('Cache-Control', 'no-store')
        self.end_headers()

    def frame(self, seen, want_grid, flip):
        with cond:
            cond.wait_for(lambda: latest['n'] != seen or stop.is_set(), timeout=5)
            img, n, info = latest['img'], latest['n'], latest['info']
        if img is None or n == seen:
            return seen, None
        img = cv2.rotate(img, cv2.ROTATE_180) if flip else img.copy()
        if want_grid:
            img = grid(img, info)
        return n, cv2.imencode('.jpg', img, [cv2.IMWRITE_JPEG_QUALITY, 80])[1].tobytes()

    def do_GET(self):
        url = urlparse(self.path)
        q = parse_qs(url.query)
        opt = lambda k, d: q.get(k, [d])[0] == '1'
        try:
            if url.path == '/stream':
                self.head('multipart/x-mixed-replace; boundary=frame')
                seen = -1
                while not stop.is_set():
                    seen, jpg = self.frame(seen, opt('grid', '1'), opt('flip', '0'))
                    if jpg is None:
                        continue
                    self.wfile.write(b'--frame\r\nContent-Type: image/jpeg\r\nContent-Length: %d\r\n\r\n' % len(jpg)
                                     + jpg + b'\r\n')
            elif url.path == '/snapshot.jpg':
                jpg = self.frame(-1, opt('grid', '0'), opt('flip', '0'))[1]
                self.head('image/jpeg')
                self.wfile.write(jpg or b'')
            else:
                self.head('text/html')
                self.wfile.write(PAGE)
        except (BrokenPipeError, ConnectionResetError):
            pass


def main():
    signal.signal(signal.SIGTERM, lambda *a: stop.set())
    signal.signal(signal.SIGINT, lambda *a: stop.set())
    server = ThreadingHTTPServer(('0.0.0.0', PORT), Handler)
    server.daemon_threads = True
    threading.Thread(target=server.serve_forever, daemon=True).start()
    print('open http://<pi-address>:%d' % PORT, flush=True)
    try:
        capture()
    except Exception as e:
        print('camera error:', e, flush=True)
        sys.exit(1)


if __name__ == '__main__':
    main()
