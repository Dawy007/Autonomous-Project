"""Motor + steering driver for the RC car on the Raspberry Pi.

Subscribes  /ackermann_cmd (ackermann_msgs/AckermannDriveStamped): speed [m/s], steering_angle [rad, + = left]
Publishes   /joint_states (sensor_msgs/JointState): rear wheel angle/speed from the encoders,
                                                    front steering angles from the commanded angle
            /battery (sensor_msgs/BatteryState): battery voltage measured by the motor driver

Hardware (verified on the bench, 2026-12-16):
  Hiwonder 4-channel encoder motor driver, I2C bus 1, address 0x34
    reg 20 motor type (write 3), reg 21 encoder polarity (write 0), then wait 2 s
    reg 51 closed-loop speed, 4 x int8, unit = encoder counts per 10 ms   <- the only drive mode that works
    reg 31 fixed PWM is ignored by this board's firmware
    reg 60 encoder totals, 4 x int32 little-endian;  reg 0 battery mV, uint16 little-endian
  Rear left motor = port M1, rear right = M2, forward = positive on both. 1496 counts per wheel turn.
  Steering servo on GPIO12, hardware PWM (pwmchip0/pwm0), 50 Hz, 500-2500 us = 0-180 deg,
  straight = 90 deg, servo angle above 90 steers LEFT, 40 deg servo = 35 deg wheel.

Safety: no command for `cmd_timeout_s` -> motors stop (steering holds). On shutdown: motors stop and
steering centres. Run it detached or under a launch file, so a dropped SSH session cannot kill it
before it stops the motors.
"""
import math
import os
import signal
import struct
import time

import rclpy
import rclpy.executors
from ackermann_msgs.msg import AckermannDriveStamped
from rclpy.node import Node
from sensor_msgs.msg import BatteryState, JointState
from smbus2 import SMBus, i2c_msg

REG_BATTERY, REG_MOTOR_TYPE, REG_POLARITY, REG_SPEED, REG_COUNTS = 0, 20, 21, 51, 60


class HiwonderDriver:
    """Minimal driver for the Hiwonder 4-channel encoder motor board."""

    def __init__(self, bus=1, addr=0x34, motor_type=3, polarity=0):
        self.addr = addr
        self.bus = SMBus(bus)
        self.bus.write_i2c_block_data(addr, REG_MOTOR_TYPE, [motor_type])
        time.sleep(0.005)
        self.bus.write_i2c_block_data(addr, REG_POLARITY, [polarity])
        time.sleep(2.0)                      # as in Hiwonder's examples
        self.set_speeds([0, 0, 0, 0])

    def _read(self, reg, n):
        w = i2c_msg.write(self.addr, [reg])
        r = i2c_msg.read(self.addr, n)
        self.bus.i2c_rdwr(w, r)
        return bytes(r)

    def set_speeds(self, vals):
        """vals: 4 ints, encoder counts per 10 ms, clamped to int8."""
        data = [max(-127, min(127, int(round(v)))) & 0xFF for v in vals]
        self.bus.write_i2c_block_data(self.addr, REG_SPEED, data)

    def counts(self):
        return struct.unpack('<4i', self._read(REG_COUNTS, 16))

    def battery_v(self):
        return struct.unpack('<H', self._read(REG_BATTERY, 2))[0] / 1000.0

    def close(self):
        try:
            self.set_speeds([0, 0, 0, 0])
        finally:
            self.bus.close()


class ServoPWM:
    """Hobby servo on the Pi's hardware PWM via sysfs (no sudo once the udev rule is installed)."""

    def __init__(self, chip=0, channel=0, min_us=500.0, max_us=2500.0, period_ns=20_000_000):
        self.chip_dir = '/sys/class/pwm/pwmchip%d' % chip
        self.dir = '%s/pwm%d' % (self.chip_dir, channel)
        self.min_us, self.max_us = min_us, max_us
        if not os.path.isdir(self.dir):
            self._w(self.chip_dir + '/export', channel)
            time.sleep(0.5)
        # this kernel rejects duty/enable writes while the period is 0: period first
        if int(open(self.dir + '/period').read()) != period_ns:
            self._w(self.dir + '/period', period_ns)

    @staticmethod
    def _w(path, val):
        with open(path, 'w') as f:
            f.write(str(val))

    def set_angle(self, deg):
        us = self.min_us + (self.max_us - self.min_us) * max(0.0, min(180.0, deg)) / 180.0
        self._w(self.dir + '/duty_cycle', int(us * 1000))
        self._w(self.dir + '/enable', 1)


class MotorServoDriver(Node):
    def __init__(self):
        super().__init__('motor_servo_driver')
        p = self.declare_parameter
        p('wheel_radius_m', 0.0325)
        p('wheelbase_m', 0.230)
        p('track_m', 0.188)
        p('counts_per_rev', 1496.0)
        p('max_speed_mps', 0.85)
        p('max_steer_deg', 35.0)             # at the wheels
        p('servo_center_deg', 90.0)          # servo angle for straight ahead
        p('servo_per_wheel', 40.0 / 35.0)    # servo degrees per wheel degree
        p('servo_left_positive', True)       # servo angle above centre steers left
        p('left_port', 1)
        p('right_port', 2)
        p('left_sign', 1)
        p('right_sign', 1)
        p('steer_backlash_deg', 0.0)         # total play in the steering linkage, wheel degrees
        p('steer_backlash_hyst_deg', 0.5)    # command change needed to count as a direction reversal
        p('rear_differential', True)         # inner rear wheel slower in turns
        p('cmd_timeout_s', 0.5)
        p('publish_rate_hz', 25.0)          # encoder reads + /joint_states (keeps I2C load on the board low)
        p('battery_period_s', 5.0)
        p('speed_refresh_s', 0.5)           # re-send an unchanged speed command this often
        g = lambda n: self.get_parameter(n).value
        self.r, self.L, self.track = g('wheel_radius_m'), g('wheelbase_m'), g('track_m')
        self.cpr, self.vmax = g('counts_per_rev'), g('max_speed_mps')
        self.max_steer = math.radians(g('max_steer_deg'))
        self.servo_center, self.servo_ratio = g('servo_center_deg'), g('servo_per_wheel')
        self.servo_sign = 1.0 if g('servo_left_positive') else -1.0
        self.lp, self.rp = g('left_port') - 1, g('right_port') - 1
        self.ls, self.rs = g('left_sign'), g('right_sign')
        self.diff, self.timeout = g('rear_differential'), g('cmd_timeout_s')
        self.backlash = g('steer_backlash_deg')
        self.hyst = g('steer_backlash_hyst_deg')

        self.board = HiwonderDriver()
        self.servo = ServoPWM()
        self.steer = 0.0
        # backlash state: direction of the last steering movement (+1 = towards left) and the
        # command at which it was last reversed
        self.bl_dir, self.bl_ref = 1.0, 0.0
        if self.backlash > 0.0:
            # take up the play in a known direction: start right of centre, then approach from the right
            self.servo.set_angle(self.servo_center - self.servo_sign * self.servo_ratio * self.backlash)
            time.sleep(0.3)
        self.set_steer_deg(0.0)
        self.last_cmd = None
        self.stopped = True
        self.prev = None                     # (time, counts) for wheel speed
        self.i2c_fail_since, self.i2c_errors, self.bus_stuck = None, 0, False
        self.last_speeds, self.last_speed_write = [0, 0, 0, 0], 0.0
        self.speed_refresh = g('speed_refresh_s')

        self.create_subscription(AckermannDriveStamped, '/ackermann_cmd', self.on_cmd, 10)
        self.js_pub = self.create_publisher(JointState, '/joint_states', 20)
        self.bat_pub = self.create_publisher(BatteryState, '/battery', 5)
        self.create_timer(1.0 / g('publish_rate_hz'), self.tick)
        self.create_timer(g('battery_period_s'), self.publish_battery)
        self.get_logger().info(
            'ready: battery %.2f V, motors L=M%d R=M%d, servo centre %.0f deg, timeout %.1f s'
            % (self.board.battery_v(), self.lp + 1, self.rp + 1, self.servo_center, self.timeout))

    # ---- commands -------------------------------------------------------------------------
    def mps_to_reg(self, v):
        """wheel surface speed [m/s] -> driver speed register [encoder counts per 10 ms]."""
        return v / (2.0 * math.pi * self.r) * self.cpr / 100.0

    def set_steer_deg(self, wheel_deg):
        """Wheel angle -> servo angle, with backlash compensation.

        With play b in the linkage, the wheels lag the servo by b/2 against the direction of the
        last movement. So while the command moves left the servo is driven b/2 further left, and
        while it moves right b/2 further right. A reversal only counts once the command has moved
        `steer_backlash_hyst_deg` back, so small dithering does not make the servo jump across the gap."""
        if self.backlash > 0.0:
            if self.bl_dir > 0:
                if wheel_deg > self.bl_ref:
                    self.bl_ref = wheel_deg                  # still moving left: follow the peak
                elif wheel_deg < self.bl_ref - self.hyst:
                    self.bl_dir, self.bl_ref = -1.0, wheel_deg
            else:
                if wheel_deg < self.bl_ref:
                    self.bl_ref = wheel_deg
                elif wheel_deg > self.bl_ref + self.hyst:
                    self.bl_dir, self.bl_ref = 1.0, wheel_deg
            wheel_deg = wheel_deg + self.bl_dir * self.backlash / 2.0
        self.servo.set_angle(self.servo_center + self.servo_sign * wheel_deg * self.servo_ratio)

    def on_cmd(self, msg):
        v = max(-self.vmax, min(self.vmax, msg.drive.speed))
        d = max(-self.max_steer, min(self.max_steer, msg.drive.steering_angle))
        self.steer = d
        self.set_steer_deg(math.degrees(d))
        k = self.track / 2.0 * math.tan(d) / self.L if self.diff else 0.0
        vl, vr = v * (1.0 - k), v * (1.0 + k)
        speeds = [0, 0, 0, 0]
        speeds[self.lp] = self.ls * self.mps_to_reg(vl)
        speeds[self.rp] = self.rs * self.mps_to_reg(vr)
        self.last_cmd = time.monotonic()
        # only write when the command changes (or as a periodic refresh): fewer transfers to the board's
        # microcontroller, which can hang on the Pi's I2C under heavy traffic
        speeds = [int(round(x)) for x in speeds]
        now = time.monotonic()
        if speeds != self.last_speeds or now - self.last_speed_write > self.speed_refresh:
            ok, _ = self.i2c(self.board.set_speeds, speeds, what='speed command')
            if ok:
                self.last_speeds, self.last_speed_write = speeds, now
        self.stopped = (v == 0.0)

    # ---- I2C error handling ---------------------------------------------------------------
    def i2c(self, fn, *args, what='I2C'):
        """Run one board access. On an I2C error: warn, count, never crash. Returns (ok, result).
        After errors lasting longer than the command timeout the bus is treated as stuck: software can
        no longer reach the motors (the board keeps its last speed), so the e-stop is the only way."""
        try:
            r = fn(*args)
        except OSError as e:
            now = time.monotonic()
            if self.i2c_fail_since is None:
                self.i2c_fail_since = now
            self.i2c_errors += 1
            if now - self.i2c_fail_since > self.timeout and not self.bus_stuck:
                self.bus_stuck = True
                self.get_logger().error(
                    'I2C bus to the motor driver not responding for %.1f s (%s): the motors may still be '
                    'running at the last speed - USE THE E-STOP. Clearing the bus needs a power cycle.'
                    % (now - self.i2c_fail_since, e))
            elif not self.bus_stuck:
                self.get_logger().warn('%s failed: %s' % (what, e), throttle_duration_sec=1.0)
            return False, None
        if self.i2c_fail_since is not None:
            self.get_logger().warn('I2C to the motor driver works again after %d errors' % self.i2c_errors)
            self.i2c_fail_since, self.i2c_errors, self.bus_stuck = None, 0, False
            if self.stopped:
                try:
                    self.board.set_speeds([0, 0, 0, 0])      # re-assert the stop first
                except OSError:
                    pass
        return True, r

    # ---- periodic: watchdog + joint states ------------------------------------------------
    def tick(self):
        now = time.monotonic()
        if not self.stopped and (self.last_cmd is None or now - self.last_cmd > self.timeout):
            ok, _ = self.i2c(self.board.set_speeds, [0, 0, 0, 0], what='watchdog stop')
            if ok:
                self.last_speeds, self.last_speed_write = [0, 0, 0, 0], time.monotonic()
            self.stopped = True
            self.get_logger().warn('no /ackermann_cmd for %.1f s: motors stopped' % self.timeout)
        ok, c = self.i2c(self.board.counts, what='encoder read')
        if not ok:
            return
        cl, cr = self.ls * c[self.lp], self.rs * c[self.rp]
        wl = wr = 0.0
        if self.prev is not None:
            dt = now - self.prev[0]
            if dt > 0:
                wl = (cl - self.prev[1]) / self.cpr * 2.0 * math.pi / dt
                wr = (cr - self.prev[2]) / self.cpr * 2.0 * math.pi / dt
        self.prev = (now, cl, cr)
        # front wheel angles from the commanded bicycle angle (Ackermann geometry)
        d = self.steer
        if abs(d) < 1e-6:
            dl = dr = 0.0
        else:
            R = self.L / math.tan(d)
            dl = math.atan(self.L / (R - self.track / 2.0))
            dr = math.atan(self.L / (R + self.track / 2.0))
        js = JointState()
        js.header.stamp = self.get_clock().now().to_msg()
        # the front wheels have no encoders: their spin is estimated from the rear wheels
        # (used only to draw the model; odometry uses the rear wheels)
        pl, pr = cl / self.cpr * 2.0 * math.pi, cr / self.cpr * 2.0 * math.pi
        js.name = ['rear_left_wheel_joint', 'rear_right_wheel_joint',
                   'front_left_steer_joint', 'front_right_steer_joint',
                   'front_left_wheel_joint', 'front_right_wheel_joint']
        js.position = [pl, pr, dl, dr, pl, pr]
        js.velocity = [wl, wr, 0.0, 0.0, wl, wr]
        self.js_pub.publish(js)

    def publish_battery(self):
        b = BatteryState()
        b.header.stamp = self.get_clock().now().to_msg()
        ok, volts = self.i2c(self.board.battery_v, what='battery read')
        if not ok:
            return
        b.voltage = volts
        b.power_supply_technology = BatteryState.POWER_SUPPLY_TECHNOLOGY_LION
        b.cell_voltage = [b.voltage / 3.0] * 3
        b.present = True
        self.bat_pub.publish(b)

    def shutdown(self):
        try:
            self.board.close()
        finally:
            self.servo.set_angle(self.servo_center)


def main(args=None):
    signal.signal(signal.SIGHUP, signal.SIG_IGN)   # a dropped SSH session must not skip the stop
    rclpy.init(args=args)
    node = MotorServoDriver()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
        pass
    finally:
        node.shutdown()
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
