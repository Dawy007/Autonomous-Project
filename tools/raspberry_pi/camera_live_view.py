#!/usr/bin/env python3
"""Live camera view in a browser, with a levelling guide.

Run on the Pi while the drivers are up:
    python3 camera_live_view.py [port]
Open http://<pi-address>:8080 on the laptop.

Overlay:
  green line   image centre row: the horizon of a level camera
  red          dark-tape mask (relative threshold, 15 % darker than local floor)
  yellow lines tape centre lines fitted in each image half, extended
  cyan dot     where the tape lines meet (vanishing point)
  text         pitch estimate: + = camera points up, - = camera points down
For a level camera on parallel tapes the cyan dot sits on the green line.
"""
import sys
import threading
import time
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer

import cv2
import numpy as np
import rclpy
from cv_bridge import CvBridge
from sensor_msgs.msg import Image

PORT = int(sys.argv[1]) if len(sys.argv) > 1 else 8080
FY = 733.0          # focal length in pixels at 640x360 (measured 2026-12-19)
TOP_RATIO = 0.62    # rows above this are ignored when fitting the tapes
EDGE_PX = 40        # columns at each side ignored (clutter at the frame edges)

latest_jpeg = None
lock = threading.Lock()


def fit_half(mask, x0, x1, top):
    ys, xs = [], []
    for y in range(top, mask.shape[0]):
        cols = np.nonzero(mask[y, x0:x1])[0]
        if len(cols):
            ys.append(y)
            xs.append(np.median(cols) + x0)
    if len(ys) < 15:
        return None
    a, b = np.polyfit(ys, xs, 1)
    resid = np.abs(np.polyval([a, b], ys) - np.array(xs))
    keep = resid < 8
    if keep.sum() < 15:
        return None
    return np.polyfit(np.array(ys)[keep], np.array(xs)[keep], 1)


def annotate(img):
    h, w = img.shape[:2]
    cy = h / 2.0
    top = int(h * TOP_RATIO)
    lum = cv2.GaussianBlur(cv2.cvtColor(img, cv2.COLOR_BGR2LAB)[:, :, 0], (3, 3), 0)
    bg = cv2.morphologyEx(lum, cv2.MORPH_CLOSE,
                          cv2.getStructuringElement(cv2.MORPH_RECT, (41, 9)))
    mask = lum.astype(np.float32) < bg.astype(np.float32) * 0.85
    mask[:top] = False
    mask[:, :EDGE_PX] = False
    mask[:, w - EDGE_PX:] = False

    out = img.copy()
    out[mask] = (0, 0, 255)
    cv2.line(out, (0, int(cy)), (w, int(cy)), (0, 255, 0), 1)
    cv2.line(out, (0, top), (w, top), (120, 120, 120), 1)

    left = fit_half(mask, 0, w // 2, top)
    right = fit_half(mask, w // 2, w, top)
    text = "tapes not found in both halves"
    for line in (left, right):
        if line is not None:
            a, b = line
            cv2.line(out, (int(a * h + b), h), (int(a * cy * 0.5 + b), int(cy * 0.5)),
                     (0, 255, 255), 1)
    if left is not None and right is not None and abs(left[0] - right[0]) > 1e-3:
        vy = (right[1] - left[1]) / (left[0] - right[0])
        vx = left[0] * vy + left[1]
        pitch = np.degrees(np.arctan((vy - cy) / FY))
        if 0 <= vx < w and 0 <= vy < h:
            cv2.circle(out, (int(vx), int(vy)), 5, (255, 255, 0), -1)
        state = "LEVEL" if abs(pitch) < 0.7 else ("points UP" if pitch > 0 else "points DOWN")
        text = "pitch %+.1f deg  %s   (vanish row %.0f, centre %.0f)" % (pitch, state, vy, cy)
    cv2.rectangle(out, (0, 0), (w, 22), (0, 0, 0), -1)
    cv2.putText(out, text, (6, 16), cv2.FONT_HERSHEY_SIMPLEX, 0.5, (255, 255, 255), 1)
    return out


class Handler(BaseHTTPRequestHandler):
    def log_message(self, *args):
        pass

    def do_GET(self):
        if self.path != "/stream":
            body = (b"<html><body style='margin:0;background:#111'>"
                    b"<img src='/stream' style='width:100%;max-width:1280px'></body></html>")
            self.send_response(200)
            self.send_header("Content-Type", "text/html")
            self.end_headers()
            self.wfile.write(body)
            return
        self.send_response(200)
        self.send_header("Content-Type", "multipart/x-mixed-replace; boundary=frame")
        self.end_headers()
        try:
            while True:
                with lock:
                    jpg = latest_jpeg
                if jpg is not None:
                    self.wfile.write(b"--frame\r\nContent-Type: image/jpeg\r\n\r\n" + jpg + b"\r\n")
                time.sleep(0.1)
        except (BrokenPipeError, ConnectionResetError):
            pass


def main():
    global latest_jpeg
    rclpy.init()
    node = rclpy.create_node("camera_live_view")
    bridge = CvBridge()

    last = [0.0]

    def on_image(msg):
        global latest_jpeg
        now = time.monotonic()
        if now - last[0] < 0.2:          # at most 5 frames/s: keep CPU for the pipeline
            return
        last[0] = now
        img = annotate(bridge.imgmsg_to_cv2(msg, "bgr8"))
        ok, jpg = cv2.imencode(".jpg", img, [cv2.IMWRITE_JPEG_QUALITY, 75])
        if ok:
            with lock:
                latest_jpeg = jpg.tobytes()

    node.create_subscription(Image, "/camera/image_raw", on_image, 1)
    server = ThreadingHTTPServer(("0.0.0.0", PORT), Handler)
    threading.Thread(target=server.serve_forever, daemon=True).start()
    print("serving on port %d" % PORT, flush=True)
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    server.shutdown()


if __name__ == "__main__":
    main()
