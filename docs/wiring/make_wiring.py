"""Generate the RC car wiring diagram (illustrated components) as SVG.

Run:  python make_wiring.py            -> writes wiring-diagram.svg next to this file
Edit the coordinates / pin map below and re-run; index.html embeds the SVG.
"""
import os

W, H = 1800, 1640
BG = "#f8f9fb"
FONT = "Segoe UI, Helvetica, Arial, sans-serif"
out = []


def add(s):
    out.append(s)


def text(x, y, s, size=13, fill="#212529", weight="normal", anchor="start", extra=""):
    s = s.replace("&", "&amp;").replace("<", "&lt;").replace(">", "&gt;")
    add(f'<text x="{x}" y="{y}" font-family="{FONT}" font-size="{size}" fill="{fill}" '
        f'text-anchor="{anchor}" font-weight="{weight}"{extra}>{s}</text>')


def label(x, y, title, sub=None, anchor="start"):
    text(x, y, title, 16, "#212529", "700", anchor)
    if sub:
        for i, line in enumerate(sub if isinstance(sub, list) else [sub]):
            text(x, y + 18 + 16 * i, line, 12.5, "#495057", "normal", anchor)


def path_d(pts):
    return "M" + " L".join(f"{x},{y}" for x, y in pts)


def wire(pts, color, w=4, dash=False, halo=True):
    d = path_d(pts)
    da = ' stroke-dasharray="9 7"' if dash else ""
    if halo:
        add(f'<path d="{d}" fill="none" stroke="{BG}" stroke-width="{w + 6}" stroke-linecap="round" stroke-linejoin="round"/>')
        add(f'<path d="{d}" fill="none" stroke="#1b1f24" stroke-opacity="0.55" stroke-width="{w + 2}" stroke-linecap="round" stroke-linejoin="round"{da}/>')
    add(f'<path d="{d}" fill="none" stroke="{color}" stroke-width="{w}" stroke-linecap="round" stroke-linejoin="round"{da}/>')


def dot(x, y, color, r=5):
    add(f'<circle cx="{x}" cy="{y}" r="{r}" fill="{color}" stroke="#1b1f24" stroke-opacity="0.6" stroke-width="1.2"/>')


def pill(x, y, s, color, size=11):
    w = 7 + len(s) * size * 0.56
    add(f'<rect x="{x - w / 2:.1f}" y="{y - 8}" width="{w:.1f}" height="16" rx="8" fill="#ffffff" stroke="{color}" stroke-width="1.6"/>')
    text(x, y + 4, s, size, "#212529", "500", "middle")


def rect(x, y, w, h, fill, rx=6, stroke="none", sw=1, extra=""):
    add(f'<rect x="{x}" y="{y}" width="{w}" height="{h}" rx="{rx}" fill="{fill}" stroke="{stroke}" stroke-width="{sw}"{extra}/>')


def circle(x, y, r, fill, stroke="none", sw=1):
    add(f'<circle cx="{x}" cy="{y}" r="{r}" fill="{fill}" stroke="{stroke}" stroke-width="{sw}"/>')


def dashed_box(x, y, w, h, color="#e8590c"):
    add(f'<rect x="{x}" y="{y}" width="{w}" height="{h}" rx="8" fill="none" stroke="{color}" stroke-width="1.6" stroke-dasharray="6 5"/>')


def screw(x, y, r=6):
    circle(x, y, r, "url(#metal)", "#495057", 1)
    add(f'<line x1="{x - r * 0.6}" y1="{y}" x2="{x + r * 0.6}" y2="{y}" stroke="#495057" stroke-width="1.4"/>')


def terminal(x, y, n=2, horizontal=False, pitch=24):
    """Green screw terminal block; returns screw centres."""
    if horizontal:
        rect(x, y, pitch * n, 24, "#2f9e44", 3, "#1b5e20")
        pts = [(x + pitch / 2 + i * pitch, y + 12) for i in range(n)]
    else:
        rect(x, y, 24, pitch * n, "#2f9e44", 3, "#1b5e20")
        pts = [(x + 12, y + pitch / 2 + i * pitch) for i in range(n)]
    for px, py in pts:
        screw(px, py)
    return pts


def header_pins(x, y, n, pitch=15, vertical=False):
    pts = []
    for i in range(n):
        px, py = (x, y + i * pitch) if vertical else (x + i * pitch, y)
        rect(px - 5, py - 5, 10, 10, "#212529", 1)
        rect(px - 2.5, py - 2.5, 5, 5, "#e3b341", 1)
        pts.append((px, py))
    return pts


# ---------------------------------------------------------------- colours
C12, C5, C33, CGND = "#e03131", "#f76707", "#ae3ec9", "#212529"
CSDA, CSCL, CPWM = "#1c7ed6", "#0ca678", "#2f9e44"
CTRIG, CECHO = "#f59f00", "#e67700"

# ---------------------------------------------------------------- defs
add(f'<svg xmlns="http://www.w3.org/2000/svg" class="wd" viewBox="0 0 {W} {H}" role="img" '
    'aria-label="Illustrated wiring diagram of the RC car: 3S battery, 20 A BMS, main switch and fuse feed a 5.1 V buck converter and, through an emergency stop, the motor driver; '
    'the buck powers the Raspberry Pi 4 by USB-C and the steering servo; MPU6050 and the motor driver share I2C on header pins 3 and 5; '
    '3.3 V HC-SR04 on GPIO23 and GPIO24; servo signal on GPIO12; two encoder motors on driver ports M1 and M2; CSI ribbon camera; laptop over Wi-Fi.">')
add("""<defs>
<linearGradient id="metal" x1="0" y1="0" x2="0" y2="1"><stop offset="0" stop-color="#f1f3f5"/><stop offset="0.45" stop-color="#b8bec5"/><stop offset="0.55" stop-color="#a7aeb6"/><stop offset="1" stop-color="#e9ecef"/></linearGradient>
<linearGradient id="metalh" x1="0" y1="0" x2="1" y2="0"><stop offset="0" stop-color="#dfe3e8"/><stop offset="0.5" stop-color="#a3abb4"/><stop offset="1" stop-color="#dfe3e8"/></linearGradient>
<linearGradient id="brass" x1="0" y1="0" x2="0" y2="1"><stop offset="0" stop-color="#f3d27a"/><stop offset="0.5" stop-color="#b8892a"/><stop offset="1" stop-color="#ecc864"/></linearGradient>
<linearGradient id="black" x1="0" y1="0" x2="0" y2="1"><stop offset="0" stop-color="#4a4f55"/><stop offset="0.5" stop-color="#1e2125"/><stop offset="1" stop-color="#3d4247"/></linearGradient>
<linearGradient id="cell" x1="0" y1="0" x2="0" y2="1"><stop offset="0" stop-color="#f7b6c2"/><stop offset="0.5" stop-color="#e07a91"/><stop offset="1" stop-color="#f2a4b4"/></linearGradient>
<linearGradient id="capb" x1="0" y1="0" x2="1" y2="0"><stop offset="0" stop-color="#1d3c78"/><stop offset="0.5" stop-color="#3a64b8"/><stop offset="1" stop-color="#1d3c78"/></linearGradient>
<radialGradient id="lens" cx="0.38" cy="0.35" r="0.7"><stop offset="0" stop-color="#6c8bb3"/><stop offset="0.5" stop-color="#1b2a44"/><stop offset="1" stop-color="#05080f"/></radialGradient>
<radialGradient id="mesh" cx="0.5" cy="0.5" r="0.55"><stop offset="0" stop-color="#5c636b"/><stop offset="1" stop-color="#2b3036"/></radialGradient>
<radialGradient id="rocker" cx="0.4" cy="0.3" r="0.8"><stop offset="0" stop-color="#ff6b6b"/><stop offset="1" stop-color="#b80000"/></radialGradient>
<pattern id="dots" width="5" height="5" patternUnits="userSpaceOnUse"><circle cx="2.5" cy="2.5" r="1" fill="#8a929b"/></pattern>
</defs>""")
rect(0, 0, W, H, BG, 0)
text(40, 54, "RC car: wiring", 30, "#212529", "700")
text(40, 82, "Raspberry Pi 4 · Hiwonder 4-ch encoder driver (I2C) · 2 × JGA25-370 encoder motors · MG996R servo · "
     "MPU6050 · HC-SR04 · OV5647 CSI camera · XL4016 buck · 3S 18650", 14, "#495057")

# ================================================================ battery
bx, by = 40, 150
label(bx, by - 22, "3S battery pack", "3 × Samsung INR18650-30Q · 11.1 V nom, 12.6 V full")
rect(bx, by, 300, 125, "url(#black)", 10)
for i in range(3):
    cy = by + 12 + i * 36
    rect(bx + 18, cy, 252, 30, "url(#cell)", 6)
    rect(bx + 14, cy + 6, 8, 18, "url(#metal)", 2)
    rect(bx + 266, cy + 6, 8, 18, "url(#metal)", 2)
    text(bx + 144, cy + 20, "SAMSUNG  INR18650-30Q", 10.5, "#5c1a2b", "700", "middle")
text(bx + 288, by + 28, "+", 16, "#ffffff", "700", "middle")
text(bx + 288, by + 108, "−", 16, "#ffffff", "700", "middle")
BAT_P, BAT_N = (bx + 300, by + 22), (bx + 300, by + 102)

# ================================================================ BMS 3S 20 A
mx, my = 370, 140
rect(mx, my, 70, 140, "#2b8a3e", 6, "#1b5e20")
for i in range(4):
    rect(mx + 10, my + 24 + i * 24, 20, 14, "#212529", 2)
    rect(mx + 40, my + 24 + i * 24, 20, 14, "#212529", 2)
text(mx + 35, my + 128, "3S · 20 A", 10.5, "#ffffff", "700", "middle")
text(mx + 35, my - 14, "BMS 20 A", 12.5, "#212529", "600", "middle")

# ================================================================ switch + fuse
sx, sy = 462, BAT_P[1] - 18
rect(sx, sy, 56, 36, "url(#black)", 5)
rect(sx + 9, sy + 6, 38, 24, "url(#rocker)", 4)
text(sx + 20, sy + 23, "I", 11, "#ffffff", "700", "middle")
text(sx + 37, sy + 23, "O", 11, "#ffffff", "700", "middle")
text(sx + 28, sy - 16, "Main switch", 12.5, "#212529", "600", "middle")
fx, fy = 534, BAT_P[1] - 12
rect(fx, fy, 22, 24, "#7a4a22", 3, "#4a2c12")
rect(fx - 6, fy + 4, 34, 16, "none", 3, "#212529", 2)
text(fx + 11, fy + 16, "7.5", 9.5, "#ffffff", "700", "middle")
text(fx + 11, fy + 46, "Fuse 7.5 A", 12, "#212529", "600", "middle")

# ================================================================ emergency stop (driver branch)
ESx, ESy = 615, 196
rect(ESx - 22, ESy, 44, 40, "#fcc419", 6, "#e67700", 1.5)
circle(ESx, ESy + 20, 15, "url(#rocker)", "#7a0000", 1.5)
circle(ESx - 4, ESy + 15, 4, "#ffb3b3")

# ================================================================ buck XL4016
ux, uy, uw, uh = 660, 125, 320, 170
label(ux, uy - 24, "XL4016 buck converter", "set OUT to 5.1 V before connecting the Pi")
rect(ux, uy, uw, uh, "#1f4f96", 8, "#143b73")
for hx, hy in ((ux + 10, uy + 10), (ux + uw - 10, uy + 10), (ux + 10, uy + uh - 10), (ux + uw - 10, uy + uh - 10)):
    circle(hx, hy, 5, "#dee2e6", "#adb5bd")
# heatsink
rect(ux + 110, uy + 22, 110, 95, "url(#metalh)", 3, "#868e96")
for i in range(9):
    add(f'<line x1="{ux + 118 + i * 12}" y1="{uy + 26}" x2="{ux + 118 + i * 12}" y2="{uy + 113}" stroke="#6c757d" stroke-width="2"/>')
# inductor + caps + trimmer
circle(ux + 265, uy + 60, 26, "#343a40", "#212529", 2)
circle(ux + 265, uy + 60, 12, "#adb5bd")
for i in range(2):
    rect(ux + 40 + i * 30, uy + 30, 22, 40, "url(#capb)", 4)
rect(ux + 240, uy + 108, 24, 24, "#1c7ed6", 3, "#0b4f8a")
circle(ux + 252, uy + 120, 7, "url(#brass)")
text(ux + 150, uy + 140, "XL4016E1 · 8 A", 12, "#ffffff", "700", "middle")
inp = terminal(ux - 12, uy + 34, 2, False, 58)          # IN+, IN-
BUCK_IN_P, BUCK_IN_N = inp[0], inp[1]
text(ux + 18, uy + 66, "IN+", 10.5, "#ffffff", "700")
text(ux + 18, uy + 124, "IN−", 10.5, "#ffffff", "700")
outp = terminal(ux + 228, uy + uh - 12, 2, True, 40)     # OUT+, OUT-
BUCK_OUT_P, BUCK_OUT_N = outp[0], outp[1]
text(ux + 248, uy + uh - 18, "OUT+", 10, "#ffffff", "700", "middle")
text(ux + 288, uy + uh - 18, "OUT−", 10, "#ffffff", "700", "middle")

# ================================================================ Raspberry Pi 4
px, py, pw, ph = 715, 590, 560, 380
label(px + pw / 2 + 60, py + ph + 72, "Raspberry Pi 4 Model B · 8 GB", "3.3 V GPIO, not 5 V tolerant · powered by USB-C from the buck", "middle")
rect(px, py, pw, ph, "#3a8f4a", 14, "#24683a", 2)
for hx, hy in ((px + 18, py + 18), (px + 18, py + ph - 18), (px + pw - 80, py + 18), (px + pw - 80, py + ph - 18)):
    circle(hx, hy, 8, "#f1f3f5", "#e3b341", 2.5)
HX0, HROW_E, HROW_O = 770, py + 14, py + 36
rect(HX0 - 14, py + 3, 22 * 19 + 28, 44, "#1e2125", 3)


def pin_xy(n):
    c = (n - 1) // 2
    return HX0 + 22 * c, (HROW_E if n % 2 == 0 else HROW_O)


for n in range(1, 41):
    x, y = pin_xy(n)
    rect(x - 5, y - 5, 10, 10, "#e3b341", 1.5)
text(HX0 - 20, HROW_O + 4, "1", 10.5, "#ffffff", "700", "end")
text(HX0 - 20, HROW_E + 4, "2", 10.5, "#ffffff", "700", "end")
text(HX0 + 22 * 19 + 20, HROW_O + 4, "39", 10.5, "#ffffff", "700")
text(HX0 + 22 * 19 + 20, HROW_E + 4, "40", 10.5, "#ffffff", "700")
rect(px + 40, py + 70, 78, 56, "url(#metal)", 4, "#868e96")       # wireless module
text(px + 79, py + 102, "Wi-Fi / BT", 10, "#343a40", "600", "middle")
rect(px + 180, py + 120, 118, 118, "url(#metal)", 6, "#868e96")    # SoC shield
text(px + 239, py + 184, "BCM2711", 13, "#343a40", "700", "middle")
rect(px + 330, py + 140, 96, 62, "#1e2125", 4)
text(px + 378, py + 176, "8 GB RAM", 11, "#ced4da", "600", "middle")
rect(px + pw - 40, py + 48, 76, 78, "url(#metal)", 4, "#868e96")   # Ethernet
rect(px + pw - 30, py + 62, 54, 48, "#343a40", 3)
rect(px + pw - 40, py + 146, 76, 74, "url(#metal)", 4, "#868e96")  # USB 3
rect(px + pw - 32, py + 156, 54, 16, "#1c7ed6", 2)
rect(px + pw - 32, py + 192, 54, 16, "#1c7ed6", 2)
rect(px + pw - 40, py + 240, 76, 74, "url(#metal)", 4, "#868e96")  # USB 2
rect(px + pw - 32, py + 250, 54, 16, "#212529", 2)
rect(px + pw - 32, py + 286, 54, 16, "#212529", 2)
text(px + pw - 50, py + 186, "USB 3", 10.5, "#ffffff", "700", "end")
text(px + pw - 50, py + 280, "USB 2", 10.5, "#ffffff", "700", "end")
rect(px + 249, py + ph - 60, 16, 42, "#e9ecef", 2, "#868e96")       # camera (CSI) connector
rect(px + 249, py + ph - 60, 6, 42, "#343a40", 2)
text(px + 274, py + ph - 36, "CAMERA (CSI)", 10, "#ffffff", "600")
CSI = (px + 260, py + ph - 38)
rect(px + 50, py + ph - 14, 40, 22, "url(#metal)", 6, "#868e96")   # USB-C
rect(px + 140, py + ph - 12, 30, 18, "url(#metal)", 3, "#868e96")  # micro HDMI
rect(px + 200, py + ph - 12, 30, 18, "url(#metal)", 3, "#868e96")
circle(px + 280, py + ph - 4, 11, "#1e2125")
text(px + 70, py + ph - 22, "USB-C", 10.5, "#ffffff", "700", "middle")
text(px + 185, py + ph - 20, "micro HDMI", 10, "#ffffff", "600", "middle")
USBC = (px + 70, py + ph + 8)
pin_note = [("1", "3V3"), ("3", "SDA"), ("5", "SCL"), ("9", "GND"), ("17", "3V3"),
            ("16", "GPIO23"), ("18", "GPIO24"), ("20", "GND"), ("32", "GPIO12")]
text(px + 40, py + 256, "Pins used:", 12, "#ffffff", "700")
for i, (n, f) in enumerate(pin_note):
    text(px + 40 + (i % 3) * 110, py + 274 + (i // 3) * 16, f"{n} · {f}", 11.5, "#e9ecef", "500")

# ================================================================ MPU6050 (GY-521)
gx, gy, gw, gh = 400, 390, 160, 100
label(gx, gy - 24, "MPU6050 IMU (GY-521)", "I2C 0x68 · centre, 20 mm up")
rect(gx, gy, gw, gh, "#1864ab", 6, "#0b4f8a")
rect(gx + 58, gy + 18, 36, 36, "#1e2125", 3)
text(gx + 76, gy + 40, "MPU", 8.5, "#ced4da", "700", "middle")
add(f'<line x1="{gx + 16}" y1="{gy + 30}" x2="{gx + 42}" y2="{gy + 30}" stroke="#ffffff" stroke-width="1.6"/>')
add(f'<polygon points="{gx + 42},{gy + 26} {gx + 49},{gy + 30} {gx + 42},{gy + 34}" fill="#ffffff"/>')
add(f'<line x1="{gx + 16}" y1="{gy + 30}" x2="{gx + 16}" y2="{gy + 8}" stroke="#ffffff" stroke-width="1.6"/>')
add(f'<polygon points="{gx + 12},{gy + 10} {gx + 16},{gy + 3} {gx + 20},{gy + 10}" fill="#ffffff"/>')
text(gx + 52, gy + 34, "X", 9, "#ffffff", "700")
text(gx + 22, gy + 11, "Y", 9, "#ffffff", "700")
mpu_names = ["VCC", "GND", "SCL", "SDA", "XDA", "XCL", "AD0", "INT"]
mp = header_pins(gx + 28, gy + gh - 8, 8, 15)
for (x, y), nm in zip(mp, mpu_names):
    text(x, y - 10, nm, 7.5, "#ffffff", "600", "middle", ' transform="rotate(-90 %s %s)"' % (x + 3, y - 12))
MPU = dict(zip(mpu_names, mp))

# ================================================================ HC-SR04
hx, hy, hw, hh = 1010, 350, 320, 110
label(hx - 14, hy + 20, "HC-SR04 (3.3 V)", ["ultrasonic, 3.3 V logic", "2 cm – 4 m"], "end")
rect(hx, hy, hw, hh, "#1d5fa8", 6, "#0b4f8a")
for cx in (hx + 75, hx + hw - 75):
    circle(cx, hy + 50, 44, "url(#metal)", "#868e96", 2)
    circle(cx, hy + 50, 34, "url(#mesh)")
    circle(cx, hy + 50, 34, "url(#dots)")
text(hx + 75, hy + 104, "T", 10, "#ffffff", "700", "middle")
text(hx + hw - 75, hy + 104, "R", 10, "#ffffff", "700", "middle")
rect(hx + hw / 2 - 14, hy + 14, 28, 12, "url(#metal)", 5)
hc_names = ["VCC", "Trig", "Echo", "Gnd"]
hp = header_pins(hx + hw / 2 - 33, hy + hh - 10, 4, 22)
for (x, y), nm in zip(hp, hc_names):
    text(x, y - 10, nm, 9, "#ffffff", "600", "middle")
HC = dict(zip(hc_names, hp))

# ================================================================ servo MG996R
vx, vy = 1520, 360
label(vx, vy - 24, "Steering servo MG996R", "4.8–7.2 V · brown GND, red V+, orange signal")
rect(vx - 18, vy + 22, 236, 18, "url(#black)", 3)
rect(vx, vy, 200, 96, "url(#black)", 8)
circle(vx + 52, vy + 48, 26, "#f1f3f5", "#adb5bd", 2)
rect(vx + 22, vy + 42, 60, 12, "#ffffff", 4, "#adb5bd")
rect(vx + 46, vy + 18, 12, 60, "#ffffff", 4, "#adb5bd")
circle(vx + 52, vy + 48, 6, "url(#metal)")
text(vx + 140, vy + 54, "MG996R", 15, "#ced4da", "700", "middle")
# cable to connector
for i, c in enumerate(("#7a4a22", "#e03131", "#f76707")):
    add(f'<path d="M{vx},{vy + 70 + i * 5} C{vx - 30},{vy + 70 + i * 5} {vx - 30},{vy + 44 + i * 14} {vx - 52},{vy + 44 + i * 14}" '
        f'fill="none" stroke="{c}" stroke-width="3.5"/>')
rect(vx - 76, vy + 34, 24, 48, "#1e2125", 3)
SRV_GND, SRV_V, SRV_SIG = (vx - 76, vy + 44), (vx - 76, vy + 58), (vx - 76, vy + 72)

# ================================================================ motor driver
dx, dy, dw, dh = 50, 1110, 470, 220
label(dx, dy - 24, "Hiwonder 4-channel encoder motor driver", "I2C 0x34 · DC 3–12 V · 2 A per channel")
rect(dx, dy, dw, dh, "#1e2125", 10, "#000000", 1.5)
for hx2, hy2 in ((dx + 14, dy + 14), (dx + dw - 14, dy + 14), (dx + 14, dy + dh - 14), (dx + dw - 14, dy + dh - 14)):
    circle(hx2, hy2, 6, "#e9ecef", "#adb5bd")
rect(dx + 170, dy + 70, 70, 70, "#343a40", 4)
text(dx + 205, dy + 110, "MCU", 11, "#ced4da", "700", "middle")
for i in range(4):
    rect(dx + 40 + i * 100, dy + 160, 36, 24, "#343a40", 2)
    text(dx + 58 + i * 100, dy + 176, "8870", 8, "#adb5bd", "600", "middle")
pw_t = terminal(dx + dw - 140, dy - 12, 3, True, 40)       # power port: -, +, nc
DRV_GND, DRV_VM = pw_t[0], pw_t[1]
for (tx_, _), nm in zip(pw_t, ("−", "+", "nc")):
    text(tx_, dy + 30, nm, 12, "#ffffff", "700", "middle")
i2c = header_pins(dx + dw - 8, dy + 70, 4, 22, vertical=True)    # I2C port: SCL, SDA, GND, 5V
DRV_SCL, DRV_SDA = i2c[0], i2c[1]
for (ix_, iy_), nm in zip(i2c, ("SCL", "SDA", "GND", "5V")):
    text(dx + dw - 22, iy_ + 4, nm, 10.5, "#ffffff", "700", "end")
text(dx + dw + 10, i2c[3][1] + 4, "5V: leave open (input only)", 10.5, "#868e96", "500")
text(dx + dw + 10, i2c[2][1] + 4, "GND: common via power", 10.5, "#868e96", "500")
ports = []
for i in range(4):
    x0 = dx + 30 + i * 112
    rect(x0, dy + dh - 8, 70, 22, "#f1f3f5", 3, "#adb5bd")
    for k in range(6):
        rect(x0 + 6 + k * 10.5, dy + dh - 2, 6, 10, "#495057", 1)
    text(x0 + 35, dy + dh - 16, f"M{i + 1}", 11, "#ffffff", "700", "middle")
    if i == 0:
        text(x0 + 35, dy + dh - 30, "GND A B VCC M+ M−", 8.5, "#adb5bd", "500", "middle")
    ports.append((x0, dy + dh + 14))
text(dx + dw / 2, dy + 56, "layout drawn for clarity: follow the board's silkscreen", 11, "#868e96", "500", "middle")

# ================================================================ motors
MOT_COLS = ["#212529", "#fab005", "#2f9e44", "#1c7ed6", "#e03131", "#f1f3f5"]   # port order: GND A B VCC M+ M-


def motor(x, y, title):
    label(x, y + 118, title, ["JGA25-370 · 12 V · 250 rpm · 34:1", "Hall encoder: 374 pulses per wheel turn"])
    rect(x, y + 10, 34, 70, "#2b8a3e", 4, "#1b5e20")                  # encoder board
    circle(x + 34, y + 45, 22, "#495057")
    rect(x + 34, y + 12, 160, 66, "url(#metal)", 14, "#868e96")       # can
    rect(x + 190, y + 6, 96, 78, "url(#brass)", 6, "#8d6e1c")         # gearbox
    for i in range(4):
        add(f'<line x1="{x + 200 + i * 22}" y1="{y + 8}" x2="{x + 200 + i * 22}" y2="{y + 82}" stroke="#8d6e1c" stroke-width="1.5"/>')
    rect(x + 286, y + 38, 44, 14, "url(#metal)", 3, "#868e96")       # shaft
    text(x + 110, y + 50, "JGA25-370", 12, "#343a40", "700", "middle")
    return [(x + 6 + i * 5, y + 10) for i in range(6)]


m1 = motor(60, 1430, "Rear-left motor")
m2 = motor(430, 1430, "Rear-right motor")
for (p0x, p0y), mp_ in ((ports[0], m1), (ports[1], m2)):
    for k, c in enumerate(MOT_COLS):
        sx_ = p0x + 9 + k * 10.5
        ex, ey = mp_[k]
        mid = p0y + 22 + k * 3
        wire([(sx_, p0y - 4), (sx_, mid), (ex, mid), (ex, ey)], c, 2.6, halo=False)
text(800, 1400, "Motor cables, driver port order GND · A · B · VCC · M+ · M− = black · yellow · green · blue · red · white", 12, "#495057")

# ================================================================ camera
cx_, cy_ = 1440, 720
label(cx_, cy_ - 24, "Camera: OV5647, wide lens (CSI)", "5 MP · power and data over the ribbon")
rect(cx_ + 25, cy_, 100, 90, "#2b8a3e", 6, "#1b5e20", 1.5)
for hx, hy in ((cx_ + 35, cy_ + 10), (cx_ + 115, cy_ + 10), (cx_ + 35, cy_ + 68), (cx_ + 115, cy_ + 68)):
    circle(hx, hy, 4, "#f1f3f5", "#e3b341", 1.5)
circle(cx_ + 75, cy_ + 38, 28, "#212529", "#495057", 2)
circle(cx_ + 75, cy_ + 38, 19, "url(#lens)")
circle(cx_ + 67, cy_ + 30, 5, "#ffffff")
rect(cx_ + 47, cy_ + 76, 56, 12, "#e9ecef", 2, "#868e96")
CAM = (cx_ + 75, cy_ + 90)

# ================================================================ laptop
lx, ly = 1440, 1120
label(lx + 150, ly + 236, "Laptop: ROS 2 Jazzy, RViz", "talks to the Pi over Wi-Fi · same ROS_DOMAIN_ID", "middle")
rect(lx + 20, ly, 260, 170, "url(#black)", 10)
rect(lx + 34, ly + 14, 232, 140, "#0b1622", 4)
text(lx + 44, ly + 36, "ROS 2 · RViz", 11, "#74c0fc", "600")
add(f'<path d="M{lx + 60},{ly + 140} L{lx + 130},{ly + 60}" stroke="#ced4da" stroke-width="3"/>')
add(f'<path d="M{lx + 240},{ly + 140} L{lx + 170},{ly + 60}" stroke="#ced4da" stroke-width="3"/>')
rect(lx + 142, ly + 98, 18, 26, "#37b24d", 3)
add(f'<polygon points="{lx},{ly + 172} {lx + 300},{ly + 172} {lx + 316},{ly + 196} {lx - 16},{ly + 196}" fill="#ced4da" stroke="#868e96"/>')
for r_ in (16, 30, 44):
    add(f'<path d="M{lx + 150 - r_},{ly - 14 - r_ * 0.2} A{r_},{r_} 0 0 1 {lx + 150 + r_},{ly - 14 - r_ * 0.2}" fill="none" stroke="#1c7ed6" stroke-width="3" stroke-linecap="round"/>')

# ================================================================ WIRES
# -- 12 V and battery ground
J12x, JGx = 615, 597
wire([BAT_P, (sx + 9, BAT_P[1])], C12, 5)
wire([(sx + 47, BAT_P[1]), (fx - 6, BAT_P[1])], C12, 5)
wire([(fx + 28, BAT_P[1]), BUCK_IN_P], C12, 5)
wire([(J12x, BAT_P[1]), (J12x, ESy)], C12, 5)
wire([(J12x, ESy + 40), (J12x, 1070), (DRV_VM[0], 1070), DRV_VM], C12, 5)
dot(J12x, BAT_P[1], C12)
wire([BAT_N, BUCK_IN_N], CGND, 5)
wire([(JGx, BAT_N[1]), (JGx, 1056), (DRV_GND[0], 1056), DRV_GND], CGND, 5)
dot(JGx, BAT_N[1], CGND)
pill(J12x, 760, "12 V", C12)

# -- 5 V rail: buck OUT -> Pi USB-C and servo
J5y, JG5y = 318, 334
L5x, LG5x = 672, 690
wire([BUCK_OUT_P, (BUCK_OUT_P[0], J5y), (L5x, J5y), (L5x, 1000), (USBC[0] - 8, 1000), (USBC[0] - 8, USBC[1])], C5, 4.5)
wire([BUCK_OUT_N, (BUCK_OUT_N[0], JG5y), (LG5x, JG5y), (LG5x, 1014), (USBC[0] + 8, 1014), (USBC[0] + 8, USBC[1])], CGND, 4.5)
wire([(BUCK_OUT_P[0], J5y), (1418, J5y), (1418, SRV_V[1]), SRV_V], C5, 4.5)
wire([(BUCK_OUT_N[0], JG5y), (1402, JG5y), (1402, SRV_GND[1]), SRV_GND], CGND, 4.5)
dot(BUCK_OUT_P[0], J5y, C5)
dot(BUCK_OUT_N[0], JG5y, CGND)
rect(USBC[0] - 16, USBC[1], 32, 16, "#495057", 4)                      # USB-C pigtail plug
text(USBC[0] + 28, USBC[1] + 14, "USB-C pigtail", 11, "#495057", "600")
pill(L5x, 760, "5.1 V", C5)

# -- MPU6050 -> header (odd pins approached through the gap between columns)
def to_odd(n, src, lane, color):
    x, y = pin_xy(n)
    wire([src, (src[0], lane), (x - 11, lane), (x - 11, y), (x, y)], color, 3.5)


def to_even(n, src, lane, color):
    x, y = pin_xy(n)
    wire([src, (src[0], lane), (x, lane), (x, y)], color, 3.5)


to_odd(9, MPU["GND"], 530, CGND)
to_odd(5, MPU["SCL"], 548, CSCL)
to_odd(3, MPU["SDA"], 566, CSDA)
to_odd(1, MPU["VCC"], 584, C33)
pill(MPU["GND"][0] + 44, 530, "GND · pin 9", CGND, 10)
pill(MPU["SCL"][0] + 112, 548, "SCL · pin 5", CSCL, 10)
pill(MPU["SDA"][0] + 30, 566, "SDA · pin 3", CSDA, 10)
pill(MPU["VCC"][0] + 118, 584, "3V3 · pin 1", C33, 10)

# -- driver I2C taps off the shared bus
TSx, TCx = 651, 633
wire([(TSx, 566), (TSx, DRV_SDA[1]), DRV_SDA], CSDA, 3.5)
wire([(TCx, 548), (TCx, DRV_SCL[1]), DRV_SCL], CSCL, 3.5)
dot(TSx, 566, CSDA, 4.5)
dot(TCx, 548, CSCL, 4.5)
pill(TSx + 1, 940, "SDA", CSDA, 10)
pill(TCx - 1, 900, "SCL", CSCL, 10)

# -- HC-SR04 -> header (all from the right, no crossings among them)
def hc_even(n, src, lane, color):
    x, y = pin_xy(n)
    wire([src, (src[0], lane), (x, lane), (x, y)], color, 3.5)


# 3.3 V sensor: VCC from pin 17 (3V3, inner row), echo straight to GPIO24
x17, y17 = pin_xy(17)
wire([HC["VCC"], (HC["VCC"][0], 470), (x17 - 11, 470), (x17 - 11, y17), (x17, y17)], C33, 3.5)
hc_even(16, HC["Trig"], 490, CTRIG)
hc_even(18, HC["Echo"], 510, CECHO)
hc_even(20, HC["Gnd"], 538, CGND)
pill(1215, 470, "3V3 · pin 17", C33, 10)
pill(1250, 490, "TRIG · GPIO23 · pin 16", CTRIG, 10)
pill(1240, 510, "ECHO · GPIO24 · pin 18", CECHO, 10)
pill(1230, 538, "GND · pin 20", CGND, 10)

# -- servo signal -> GPIO12 (pin 32)
x32, y32 = pin_xy(32)
wire([SRV_SIG, (1386, SRV_SIG[1]), (1386, 560), (x32, 560), (x32, y32)], CPWM, 3.5)
pill(1300, 560, "PWM · GPIO12 · pin 32", CPWM, 10)

# -- camera ribbon (CSI)
wire([CAM, (CAM[0], 870), (1345, 870), (1345, 1000), (CSI[0], 1000), CSI], "#e9ecef", 11)
wire([CAM, (CAM[0], 870), (1345, 870), (1345, 1000), (CSI[0], 1000), CSI], "#74c0fc", 2, halo=False)
pill(1430, 870, "CSI ribbon", "#495057", 10)

# -- Wi-Fi link (dashed)
wire([(lx + 150, ly - 20), (lx + 150, 1060), (px + pw - 40, 1060), (px + pw - 40, py + ph + 6)], "#1c7ed6", 3, dash=True, halo=False)
pill(lx + 40, 1060, "Wi-Fi · ROS 2 topics", "#1c7ed6", 10)

pill(560, 304, "E-STOP · cuts driver power only", C12, 10)

# ================================================================ legend + notes
gx2, gy2 = 720, 1120
rect(gx2, gy2, 640, 250, "#ffffff", 10, "#dee2e6")
text(gx2 + 16, gy2 + 28, "Wires", 15, "#212529", "700")
legend = [(C12, "12 V battery (switched, fused)", 5), (CGND, "GND (one common ground)", 4.5), (C5, "5.1 V rail from the buck", 4.5),
          (C33, "3.3 V from the Pi (pins 1, 17)", 3.5), (CSDA, "I2C SDA (pin 3)", 3.5), (CSCL, "I2C SCL (pin 5)", 3.5),
          (CPWM, "Servo PWM (GPIO12)", 3.5), (CTRIG, "Ultrasonic trigger", 3.5), (CECHO, "Ultrasonic echo", 3.5)]
for i, (c, s, w_) in enumerate(legend):
    yy = gy2 + 52 + (i % 5) * 22
    xx = gx2 + 20 + (i // 5) * 310
    wire([(xx, yy), (xx + 40, yy)], c, w_)
    text(xx + 52, yy + 4, s, 12.5)
text(gx2 + 16, gy2 + 182, "Protection chain: BMS 20 A → main switch → 7.5 A fuse; the emergency stop cuts the motor driver only.", 12, "#495057")
text(gx2 + 16, gy2 + 200, "Set the buck to 5.1 V before connecting the Pi. The HC-SR04 must be the 3.3 V type.", 12, "#495057")
text(gx2 + 16, gy2 + 218, "I2C runs at Pi level (checked); the driver's SDA/SCL labels are correct on this board.", 12, "#495057")
text(gx2 + 16, gy2 + 236, "Driver is rated DC 3–12 V; a full 3S pack is 12.6 V. Positions are schematic.", 12, "#495057")
add("</svg>")

here = os.path.dirname(os.path.abspath(__file__))
with open(os.path.join(here, "wiring-diagram.svg"), "w", encoding="utf-8") as f:
    f.write("\n".join(out))
print("wrote wiring-diagram.svg")
