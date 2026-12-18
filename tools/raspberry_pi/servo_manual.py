"""Manual servo control on GPIO12 (hardware PWM0, pwmchip0/pwm0), 50 Hz.

Run:  python3 ~/hw_tests/servo_manual.py   (no sudo: PWM access is given to the dialout group)

Type an angle 0-180 and Enter (90 = centre), or:
  +  /  -      one degree        ++  /  --   five degrees
  c            centre (90)       p           show angle and pulse
  q            quit, servo keeps holding its angle
  off          stop the pulses (servo goes limp)
Angle -> pulse: 500 us at 0 deg, 1500 us at 90 deg, 2500 us at 180 deg.
Change MIN_US / MAX_US if your servo's range differs.
"""
import os
import time

CHIP = "/sys/class/pwm/pwmchip0"
PWM = CHIP + "/pwm0"
MIN_US, MAX_US, PERIOD_NS = 500, 2500, 20_000_000


def w(path, val):
    with open(path, "w") as f:
        f.write(str(val))


def pulse_us(angle):
    return MIN_US + (MAX_US - MIN_US) * angle / 180.0


def set_angle(angle):
    w(PWM + "/duty_cycle", int(pulse_us(angle) * 1000))


def main():
    if not os.path.isdir(PWM):
        w(CHIP + "/export", 0)
        time.sleep(0.2)
    # Order matters: on a fresh channel the period is 0, and this kernel rejects any
    # write to enable or duty_cycle with EINVAL until a period is set. Period first.
    if int(open(PWM + "/period").read()) != PERIOD_NS:
        w(PWM + "/period", PERIOD_NS)
    angle = 90.0
    set_angle(angle)
    w(PWM + "/enable", 1)
    print(__doc__)
    print("Servo at 90 deg (1500 us).")
    while True:
        try:
            cmd = input("angle> ").strip().lower()
        except (EOFError, KeyboardInterrupt):
            cmd = "q"
        if cmd in ("q", "quit", "exit"):
            print("Quit: pulses keep running, servo holds %.0f deg." % angle)
            break
        if cmd == "off":
            w(PWM + "/enable", 0)
            print("Pulses stopped, servo is limp.")
            break
        step = {"+": 1, "-": -1, "++": 5, "--": -5}.get(cmd)
        if step is not None:
            angle += step
        elif cmd == "c":
            angle = 90.0
        elif cmd == "p":
            print("angle %.0f deg, pulse %.0f us" % (angle, pulse_us(angle)))
            continue
        else:
            try:
                angle = float(cmd)
            except ValueError:
                print("type a number 0-180, + - ++ --, c, p, off or q")
                continue
        angle = max(0.0, min(180.0, angle))
        set_angle(angle)
        print("-> %.0f deg (%.0f us)" % (angle, pulse_us(angle)))


if __name__ == "__main__":
    main()
