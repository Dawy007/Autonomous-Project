"""HC-SR04 (3.3 V version) range test: TRIG on GPIO23 (pin 16), ECHO on GPIO24 (pin 18).

Run:  python3 ~/hw_tests/ultrasonic_test.py [seconds]   (default 10 s, 10 readings per second)
Prints each reading and a summary (median, spread, how many readings had no echo).
Distance = echo pulse length x speed of sound / 2 (343 m/s at about 20 C).
"""
import statistics
import sys
import time

import lgpio

TRIG, ECHO = 23, 24
SPEED = 343.0           # m/s
TIMEOUT = 0.03          # s: no echo within 30 ms = nothing within about 5 m


def measure(h):
    lgpio.gpio_write(h, TRIG, 1)
    time.sleep(10e-6)                       # 10 us trigger pulse
    lgpio.gpio_write(h, TRIG, 0)
    t0 = time.perf_counter()
    while lgpio.gpio_read(h, ECHO) == 0:    # wait for the echo pulse to start
        if time.perf_counter() - t0 > TIMEOUT:
            return None
    start = time.perf_counter()
    while lgpio.gpio_read(h, ECHO) == 1:    # measure how long it stays high
        if time.perf_counter() - start > TIMEOUT:
            return None
    return (time.perf_counter() - start) * SPEED / 2.0


def main():
    dur = float(sys.argv[1]) if len(sys.argv) > 1 else 10.0
    h = lgpio.gpiochip_open(0)
    lgpio.gpio_claim_output(h, TRIG, 0)
    lgpio.gpio_claim_input(h, ECHO)
    time.sleep(0.1)
    vals, misses = [], 0
    t_end = time.time() + dur
    try:
        while time.time() < t_end:
            d = measure(h)
            if d is None:
                misses += 1
                print("no echo")
            else:
                vals.append(d)
                print("%.3f m" % d)
            time.sleep(0.1)
    finally:
        lgpio.gpiochip_close(h)
    n = len(vals) + misses
    if vals:
        print("summary: %d readings, median %.3f m, min %.3f, max %.3f, spread (stdev) %.3f m, no echo %d of %d"
              % (len(vals), statistics.median(vals), min(vals), max(vals),
                 statistics.pstdev(vals), misses, n))
    else:
        print("summary: no echo at all in %d tries: check wiring (TRIG pin 16, ECHO pin 18, VCC 3.3 V, GND)" % n)


if __name__ == "__main__":
    main()
