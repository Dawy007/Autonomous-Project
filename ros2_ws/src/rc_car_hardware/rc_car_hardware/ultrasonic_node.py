"""HC-SR04 (3.3 V version) range driver for the RC car.

Publishes  /obstacle_distance (std_msgs/Float32): distance ahead in metres, +inf when no echo
                                                  (the format the team's obstacle_detector expects)
           /ultrasonic/range  (sensor_msgs/Range): the same reading with the sensor cone, for RViz

Wiring (verified 2026-12-16): TRIG GPIO23 (pin 16), ECHO GPIO24 (pin 18), VCC 3.3 V (pin 17), GND (pin 20).
Bench result: 0.501 m median at 0.5 m, 5 mm spread, no missed echoes.

Each reading: 10 us trigger pulse, then time the echo pulse; distance = time x speed of sound / 2.
The published value is the median of the last `median_window` readings (one bad echo cannot fake an
obstacle). Readings beyond `max_range_m`, or with no echo, count as +inf.
"""
import math
import statistics
import time
from collections import deque

import lgpio
import rclpy
import rclpy.executors
from rclpy.node import Node
from sensor_msgs.msg import Range
from std_msgs.msg import Float32


class UltrasonicNode(Node):
    def __init__(self):
        super().__init__('ultrasonic_node')
        p = self.declare_parameter
        p('trig_gpio', 23)
        p('echo_gpio', 24)
        p('rate_hz', 15.0)               # HC-SR04 needs about 60 ms between pings
        p('speed_of_sound', 343.0)       # m/s at about 20 C
        p('min_range_m', 0.02)
        p('max_range_m', 4.0)
        p('median_window', 3)
        p('frame_id', 'ultrasonic_sensor_frame')
        p('field_of_view_deg', 15.0)
        g = lambda n: self.get_parameter(n).value
        self.trig, self.echo = g('trig_gpio'), g('echo_gpio')
        self.c, self.rmin, self.rmax = g('speed_of_sound'), g('min_range_m'), g('max_range_m')
        self.frame, self.fov = g('frame_id'), math.radians(g('field_of_view_deg'))
        self.timeout = 2.0 * (self.rmax + 0.5) / self.c          # longest echo worth waiting for
        self.window = deque(maxlen=max(1, int(g('median_window'))))

        self.h = lgpio.gpiochip_open(0)
        lgpio.gpio_claim_output(self.h, self.trig, 0)
        lgpio.gpio_claim_input(self.h, self.echo)
        time.sleep(0.05)

        self.dist_pub = self.create_publisher(Float32, '/obstacle_distance', 10)
        self.range_pub = self.create_publisher(Range, '/ultrasonic/range', 10)
        self.misses = 0
        self.create_timer(1.0 / g('rate_hz'), self.tick)
        self.get_logger().info('ultrasonic on TRIG GPIO%d / ECHO GPIO%d at %.0f Hz'
                               % (self.trig, self.echo, g('rate_hz')))

    def measure(self):
        """One ping. Returns metres, or inf for no echo / out of range.
        (An lgpio edge-alert version was tried on 2026-12-19: same accuracy but no CPU saving,
        because lgpio's Python callbacks poll internally, and it added one period of delay.)"""
        if lgpio.gpio_read(self.h, self.echo) == 1:          # previous echo still high
            return math.inf
        lgpio.gpio_write(self.h, self.trig, 1)
        time.sleep(10e-6)
        lgpio.gpio_write(self.h, self.trig, 0)
        t0 = time.perf_counter()
        while lgpio.gpio_read(self.h, self.echo) == 0:
            if time.perf_counter() - t0 > 0.01:               # echo pulse should start within ~0.5 ms
                return math.inf
        start = time.perf_counter()
        while lgpio.gpio_read(self.h, self.echo) == 1:
            if time.perf_counter() - start > self.timeout:
                return math.inf
        d = (time.perf_counter() - start) * self.c / 2.0
        return d if self.rmin < d <= self.rmax else math.inf

    def tick(self):
        d = self.measure()
        self.misses = self.misses + 1 if math.isinf(d) else 0
        self.window.append(d)
        value = statistics.median(self.window)
        self.dist_pub.publish(Float32(data=float(value)))
        r = Range()
        r.header.stamp = self.get_clock().now().to_msg()
        r.header.frame_id = self.frame
        r.radiation_type = Range.ULTRASOUND
        r.field_of_view = self.fov
        r.min_range, r.max_range = float(self.rmin), float(self.rmax)
        r.range = float(value)
        self.range_pub.publish(r)

    def destroy_node(self):
        try:
            lgpio.gpiochip_close(self.h)
        finally:
            super().destroy_node()


def main(args=None):
    rclpy.init(args=args)
    node = UltrasonicNode()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
