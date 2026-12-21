"""Raw capture from the CSI camera (OV5647) plus lens correction. No ROS and no libcamera in here.

Why raw V4L2: on this Pi (Ubuntu 24.04, kernel 6.8) both packaged libcamera builds fail (Ubuntu 0.2.0
asserts in prepareIsp, ROS 0.8.0 loses its isolated IPA helper), while the sensor's raw stream works.

    CsiCamera      1296x972 full-view 10-bit Bayer -> 648x486 BGR, own exposure / gain / white balance
    Rectifier      wide-lens image -> straight-line (pinhole) image with a chosen focal length

All calibration files refer to the 648x486 image.
"""
import fcntl
import math
import mmap
import os
import re
import select
import struct
import subprocess
import time

import cv2
import numpy as np

RAW_W, RAW_H = 1296, 972
IMG_W, IMG_H = RAW_W // 2, RAW_H // 2
BLACK = 16                                   # OV5647 black level on the 8-bit scale


class Stream:
    """Minimal V4L2 memory-mapped capture (64-bit struct layout). latest() = newest frame, older ones dropped."""
    REQBUFS, QUERYBUF, QBUF, DQBUF, ON, OFF = 0xc0145608, 0xc0585609, 0xc058560f, 0xc0585611, 0x40045612, 0x40045613

    def __init__(self, device, count=4):
        self.fd = os.open(device, os.O_RDWR | os.O_NONBLOCK)
        try:
            req = bytearray(struct.pack('5I', count, 1, 1, 0, 0))            # type 1 capture, memory 1 mmap
            fcntl.ioctl(self.fd, self.REQBUFS, req)
            self.maps = []
            for i in range(struct.unpack_from('I', req)[0]):
                b = self._buffer(i)
                fcntl.ioctl(self.fd, self.QUERYBUF, b)
                offset, length = struct.unpack_from('I', b, 64)[0], struct.unpack_from('I', b, 72)[0]
                self.maps.append(mmap.mmap(self.fd, length, mmap.MAP_SHARED, mmap.PROT_READ, offset=offset))
                fcntl.ioctl(self.fd, self.QBUF, self._buffer(i))
            fcntl.ioctl(self.fd, self.ON, struct.pack('I', 1))
        except OSError as e:
            os.close(self.fd)
            raise RuntimeError('camera is busy or missing (%s): only one program can use it' % e)
        self.sequence, self.age = -1, 0.0

    @staticmethod
    def _buffer(index):
        b = bytearray(88)
        struct.pack_into('2I', b, 0, index, 1)
        struct.pack_into('I', b, 60, 1)
        return b

    def latest(self, timeout=2.0):
        if not select.select([self.fd], [], [], timeout)[0]:
            raise RuntimeError('no frame from the camera for %.0f s' % timeout)
        newest = None
        while True:
            b = self._buffer(0)
            try:
                fcntl.ioctl(self.fd, self.DQBUF, b)
            except BlockingIOError:
                break
            if newest is not None:
                fcntl.ioctl(self.fd, self.QBUF, self._buffer(newest))
            newest = struct.unpack_from('I', b)[0]
            sec, usec = struct.unpack_from('2q', b, 24)
            self.sequence = struct.unpack_from('I', b, 56)[0]
            self.age = time.monotonic() - sec - usec * 1e-6         # since the frame started to be read out
        data = self.maps[newest][:]
        fcntl.ioctl(self.fd, self.QBUF, self._buffer(newest))
        return data

    def close(self):
        try:
            fcntl.ioctl(self.fd, self.OFF, struct.pack('I', 1))
        except OSError:
            pass
        os.close(self.fd)


def bayer_to_planes(buf, stride):
    """Packed 10-bit GBRG frame -> B, G, R planes at half resolution, top 8 bits."""
    raw = np.frombuffer(buf, np.uint8, count=stride * RAW_H).reshape(RAW_H, stride)[:, :RAW_W * 5 // 4]

    def pick(row, col):                      # 5 bytes hold 4 pixels: 4 top bytes, then the low bits
        rows, out = raw[row::2], np.empty((IMG_H, IMG_W), np.uint8)
        out[:, 0::2], out[:, 1::2] = rows[:, col::5], rows[:, col + 2::5]
        return out
    return pick(0, 1), cv2.addWeighted(pick(0, 0), 0.5, pick(1, 1), 0.5, 0), pick(1, 0)


class CsiCamera:
    """read() blocks for the next frame and returns its bytes; to_bgr() converts the ones you want."""

    def __init__(self, video='/dev/video0', sensor='/dev/v4l-subdev0', fps=15.0, max_exposure_ms=30.0,
                 max_gain=16.0, target=105.0, meter_top=0.35):
        self.video, self.sensor, self.target = video, sensor, float(target)
        self.meter_row = int(IMG_H * meter_top)      # exposure is measured on the floor below this row
        self._run('-d', sensor, '--set-subdev-fmt', 'pad=0,width=%d,height=%d,code=0x300e' % (RAW_W, RAW_H))
        self._run('-d', video, '--set-fmt-video=width=%d,height=%d,pixelformat=pGAA' % (RAW_W, RAW_H))
        fmt = self._run('-d', video, '--get-fmt-video')
        size = re.search(r'Width/Height\s*:\s*(\d+)/(\d+)', fmt)
        if not size or (int(size.group(1)), int(size.group(2))) != (RAW_W, RAW_H):
            raise RuntimeError('camera did not accept %dx%d raw: %s' % (RAW_W, RAW_H, fmt.strip() or 'no answer'))
        self.stride = int(re.search(r'Bytes per Line\s*:\s*(\d+)', fmt).group(1))
        self.size = int(re.search(r'Size Image\s*:\s*(\d+)', fmt).group(1))
        ctrls = self._run('-d', sensor, '-L')
        num = lambda name, key: int(re.search(r'\b%s\b.*?\b%s=(\d+)' % (name, key), ctrls).group(1))
        # frame rate and exposure in real units: one line = (width + horizontal blanking) / pixel rate
        self.line_s = (RAW_W + num('horizontal_blanking', 'value')) / float(num('pixel_rate', 'value'))
        vmin, vmax = num('vertical_blanking', 'min'), num('vertical_blanking', 'max')
        vblank = int(np.clip(1.0 / (fps * self.line_s) - RAW_H, vmin, vmax))
        self._set(vertical_blanking=vblank)
        self.fps = 1.0 / ((RAW_H + vblank) * self.line_s)
        self.exp_max = int(min(max_exposure_ms / 1000.0 / self.line_s, RAW_H + vblank - 8))
        self.gain_min = num('analogue_gain', 'min')
        self.gain_max = min(num('analogue_gain', 'max'), int(self.gain_min * max_gain))
        self.exposure, self.gain, self.level = self.exp_max // 2, self.gain_min * 2, 0.0
        self._set(auto_exposure=1, gain_automatic=0)
        self._set(exposure=self.exposure, analogue_gain=self.gain)
        self.wb = np.array([1.6, 1.0, 1.5])
        self.next_ae = 0.0
        self.stream = Stream(video)

    def _run(self, *args):
        return subprocess.run(['v4l2-ctl', *args], capture_output=True, text=True, timeout=5).stdout

    def _set(self, **kw):
        self._run('-d', self.sensor, '-c', ','.join('%s=%d' % kv for kv in kw.items()))

    def read(self):
        return self.stream.latest()

    def to_bgr(self, buf):
        planes = [cv2.subtract(p, BLACK) for p in bayer_to_planes(buf, self.stride)]
        floor = [max(float(p[self.meter_row::8, ::8].mean()), 0.5) for p in planes]
        self.wb += 0.1 * (np.clip(floor[1] / np.array(floor), 0.5, 4.0) - self.wb)
        lut = lambda k: np.clip(255 * np.sqrt(np.arange(256) * k / (255.0 - BLACK)), 0, 255).astype(np.uint8)
        img = cv2.merge([cv2.LUT(p, lut(k)) for p, k in zip(planes, self.wb)])
        self.level = float(img[self.meter_row::8, ::8, 1].mean())
        self.auto_expose()
        return img

    def auto_expose(self):
        now = time.monotonic()
        if now < self.next_ae or abs(self.level - self.target) < 8:
            return
        self.next_ae = now + 0.35
        # brightness ~ sqrt(exposure x gain); damped step, exposure first (less noise), then gain
        step = float(np.clip((self.target / max(self.level, 4.0)) ** 2, 0.4, 2.5)) ** 0.8
        want = self.exposure * self.gain * step
        exposure = int(np.clip(want / self.gain_min, 8, self.exp_max))
        gain = int(np.clip(want / exposure, self.gain_min, self.gain_max))
        if (exposure, gain) != (self.exposure, self.gain):
            self.exposure, self.gain = exposure, gain
            self._set(exposure=exposure, analogue_gain=gain)

    def status(self):
        return 'exposure %.1f ms  gain %.1fx  brightness %.0f' % (
            self.exposure * self.line_s * 1000, self.gain / self.gain_min, self.level)

    def close(self):
        self.stream.close()


class Rectifier:
    """Undistorts to a pinhole image: focal_px, optical centre in the middle of the output.

    The output looks as if the camera pointed exactly virtual_tilt_deg down and stood perfectly upright,
    straight ahead of the car, whatever the real mount does (tilt_deg, roll_deg and, measured while driving,
    yaw_deg = camera pointing left of the car's forward axis, in the calibration file). The projection therefore
    always uses virtual_tilt_deg; after touching the mount only the calibration file has to be redone.
    """

    @staticmethod
    def _camera(tilt_deg, roll_deg, yaw_deg=0.0):
        """level frame (x right, y down, z forward) -> camera"""
        t, r, y = math.radians(tilt_deg), math.radians(roll_deg), math.radians(yaw_deg)
        turn = np.array([[math.cos(y), 0, math.sin(y)], [0, 1, 0], [-math.sin(y), 0, math.cos(y)]])
        ct, st, cr, sr = math.cos(t), math.sin(t), math.cos(r), math.sin(r)
        return np.array([[cr, sr, 0], [-sr, cr, 0], [0, 0, 1]]) @ np.array([[1, 0, 0], [0, ct, -st], [0, st, ct]]) @ turn

    def __init__(self, calib, width, height, focal_px, virtual_tilt_deg):
        K, D = np.array(calib['K'], float).reshape(3, 3), np.array(calib['D'], float)
        R = self._camera(virtual_tilt_deg, 0.0) @ self._camera(calib['tilt_deg'], calib['roll_deg'],
                                                                calib.get('yaw_deg', 0.0)).T
        P = np.array([[focal_px, 0, width / 2.0], [0, focal_px, height / 2.0], [0, 0, 1.0]])
        if calib['model'] == 'fisheye':
            maps = cv2.fisheye.initUndistortRectifyMap(K, D.reshape(4, 1), R, P, (width, height), cv2.CV_32FC1)
        else:
            maps = cv2.initUndistortRectifyMap(K, D, R, P, (width, height), cv2.CV_32FC1)
        inside = (maps[0] >= 0) & (maps[0] < IMG_W - 1) & (maps[1] >= 0) & (maps[1] < IMG_H - 1)
        self.coverage = float(inside.mean())         # part of the output the lens really sees
        self.maps = cv2.convertMaps(maps[0], maps[1], cv2.CV_16SC2)

    def __call__(self, img):
        # outside the lens: repeat the edge, a black area would look like tape
        return cv2.remap(img, self.maps[0], self.maps[1], cv2.INTER_LINEAR, borderMode=cv2.BORDER_REPLICATE)
