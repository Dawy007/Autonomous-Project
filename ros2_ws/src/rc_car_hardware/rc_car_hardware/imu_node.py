"""MPU6050 IMU driver for the RC car.

Publishes  /imu (sensor_msgs/Imu, frame imu_link): angular velocity [rad/s] and linear acceleration
           [m/s^2, gravity included], in the SENSOR's axes. The sensor is mounted with +x backward,
           +y right, +z up; the URDF's imu_joint (yaw 180 deg) rotates that into the car frame, so
           consumers such as the EKF must use TF, exactly as in the simulation.
           No orientation: the MPU6050 has no magnetometer (orientation_covariance[0] = -1).

Bench results (new sensor, 2026-12-16, car still and level): az +9.42 m/s^2 (|a| about 4 % low),
gyro offsets +1.2 / +0.2 / -5.0 deg/s, noise 0.02 m/s^2 and 0.05 deg/s.

Start-up calibration (`calib_s`, car still): measures the gyro offsets and scales the accelerometer so
that |a| = 9.81. If the car moves during calibration (gyro spread too large) it retries.
"""
import math
import statistics
import time

import rclpy
import rclpy.executors
from rclpy.node import Node
from sensor_msgs.msg import Imu
from smbus2 import SMBus

G = 9.80665
PWR_MGMT_1, SMPLRT_DIV, CONFIG, GYRO_CONFIG, ACCEL_CONFIG, ACCEL_OUT, WHO_AM_I = \
    0x6B, 0x19, 0x1A, 0x1B, 0x1C, 0x3B, 0x75
GYRO_FS = {250: (0x00, 131.0), 500: (0x08, 65.5), 1000: (0x10, 32.8), 2000: (0x18, 16.4)}
ACCEL_FS = {2: (0x00, 16384.0), 4: (0x08, 8192.0), 8: (0x10, 4096.0), 16: (0x18, 2048.0)}


def s16(h, l):
    v = (h << 8) | l
    return v - 65536 if v > 32767 else v


class ImuNode(Node):
    def __init__(self):
        super().__init__('imu_node')
        p = self.declare_parameter
        p('bus', 1)
        p('address', 0x68)
        p('rate_hz', 100.0)
        p('gyro_range_dps', 500)
        p('accel_range_g', 4)
        p('dlpf', 3)                     # 3 = about 44 Hz bandwidth
        p('frame_id', 'imu_link')
        p('calib_s', 2.0)
        p('calib_max_gyro_std_dps', 0.5)
        p('calib_retries', 5)
        p('scale_accel_to_g', True)
        p('gyro_noise_std', 0.002)       # rad/s, for the covariance
        p('accel_noise_std', 0.03)       # m/s^2
        g = lambda n: self.get_parameter(n).value
        self.addr, self.frame = g('address'), g('frame_id')
        greg, self.gsens = GYRO_FS[int(g('gyro_range_dps'))]
        areg, self.asens = ACCEL_FS[int(g('accel_range_g'))]
        rate = float(g('rate_hz'))

        self.bus = SMBus(int(g('bus')))
        who = self.bus.read_byte_data(self.addr, WHO_AM_I)
        if who != 0x68:
            self.get_logger().warn('WHO_AM_I = 0x%02x (expected 0x68): continuing' % who)
        self.cfg = [(CONFIG, int(g('dlpf')) & 7),
                    (SMPLRT_DIV, max(0, int(round(1000.0 / rate)) - 1)),
                    (GYRO_CONFIG, greg), (ACCEL_CONFIG, areg)]
        self.configure(reset=True)

        self.gbias = [0.0, 0.0, 0.0]
        self.ascale = 1.0
        self.calibrate(g('calib_s'), g('calib_max_gyro_std_dps'), int(g('calib_retries')),
                       g('scale_accel_to_g'), rate)

        gv, av = g('gyro_noise_std') ** 2, g('accel_noise_std') ** 2
        self.gcov = [gv, 0.0, 0.0, 0.0, gv, 0.0, 0.0, 0.0, gv]
        self.acov = [av, 0.0, 0.0, 0.0, av, 0.0, 0.0, 0.0, av]
        self.pub = self.create_publisher(Imu, '/imu', 20)
        self.errors = 0
        self.recoveries = 0
        self.create_timer(1.0 / rate, self.tick)
        self.create_timer(0.5, self.health_check)

    def configure(self, reset=False):
        """Wake the sensor and apply the settings. A brief power loss resets the MPU6050 to
        sleep with default ranges and all-zero outputs, so this is also the recovery path."""
        if reset:
            self.bus.write_byte_data(self.addr, PWR_MGMT_1, 0x80)
            time.sleep(0.1)
        self.bus.write_byte_data(self.addr, PWR_MGMT_1, 0x01)    # wake, clock from gyro X PLL
        for reg, val in self.cfg:
            self.bus.write_byte_data(self.addr, reg, val)
        time.sleep(0.05)

    def health_check(self):
        """Detect a sensor reset (power glitch: PWR_MGMT_1 back to 0x40, settings lost) and recover,
        keeping the start-up calibration (the gyro offsets do not change with a reset)."""
        try:
            pm = self.bus.read_byte_data(self.addr, PWR_MGMT_1)
            gc = self.bus.read_byte_data(self.addr, GYRO_CONFIG)
        except OSError as e:
            self.get_logger().warn('IMU not answering: %s' % e, throttle_duration_sec=5.0)
            return
        if pm != 0x01 or gc != self.cfg[2][1]:
            try:
                self.configure()
                self.recoveries += 1
                self.get_logger().warn(
                    'IMU had reset (PWR_MGMT_1 0x%02x, GYRO_CONFIG 0x%02x): settings re-applied, '
                    'recovery %d. Check the IMU power wires.' % (pm, gc, self.recoveries))
            except OSError as e:
                self.get_logger().warn('IMU recovery failed: %s' % e, throttle_duration_sec=5.0)

    def read_raw(self):
        """Returns (ax, ay, az) in m/s^2 and (gx, gy, gz) in deg/s, before calibration."""
        d = self.bus.read_i2c_block_data(self.addr, ACCEL_OUT, 14)
        a = [s16(d[k], d[k + 1]) / self.asens * G for k in (0, 2, 4)]
        w = [s16(d[k], d[k + 1]) / self.gsens for k in (8, 10, 12)]
        return a, w

    def calibrate(self, secs, max_std, retries, scale_accel, rate):
        n = max(20, int(secs * rate))
        for attempt in range(1, retries + 1):
            acc, gyr = [], []
            for _ in range(n):
                a, w = self.read_raw()
                acc.append(a)
                gyr.append(w)
                time.sleep(1.0 / rate)
            gstd = max(statistics.pstdev(c[i] for c in gyr) for i in range(3))
            if gstd <= max_std:
                self.gbias = [statistics.mean(c[i] for c in gyr) for i in range(3)]
                amean = [statistics.mean(c[i] for c in acc) for i in range(3)]
                mag = math.sqrt(sum(x * x for x in amean))
                if scale_accel and 0.8 * G < mag < 1.2 * G:
                    self.ascale = G / mag
                self.get_logger().info(
                    'IMU calibrated: gyro offset %+.2f %+.2f %+.2f deg/s (spread %.2f), '
                    '|a| %.3f m/s^2 -> scale %.4f'
                    % (*self.gbias, gstd, mag, self.ascale))
                return
            self.get_logger().warn('IMU moved during calibration (gyro spread %.2f deg/s > %.2f), '
                                   'attempt %d of %d: keep the car still' % (gstd, max_std, attempt, retries))
        self.get_logger().error('IMU calibration failed: publishing WITHOUT gyro offset correction')

    def tick(self):
        try:
            a, w = self.read_raw()
        except OSError as e:
            self.errors += 1
            if self.errors % 100 == 1:
                self.get_logger().warn('IMU read error (%d so far): %s' % (self.errors, e))
            return
        if not any(a) and not any(w):          # all-zero frame: sensor asleep after a reset
            self.health_check()
            return
        m = Imu()
        m.header.stamp = self.get_clock().now().to_msg()
        m.header.frame_id = self.frame
        m.orientation_covariance[0] = -1.0
        m.angular_velocity.x, m.angular_velocity.y, m.angular_velocity.z = (
            math.radians(w[i] - self.gbias[i]) for i in range(3))
        m.angular_velocity_covariance = self.gcov
        m.linear_acceleration.x, m.linear_acceleration.y, m.linear_acceleration.z = (
            a[i] * self.ascale for i in range(3))
        m.linear_acceleration_covariance = self.acov
        self.pub.publish(m)

    def destroy_node(self):
        try:
            self.bus.close()
        finally:
            super().destroy_node()


def main(args=None):
    rclpy.init(args=args)
    node = ImuNode()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
