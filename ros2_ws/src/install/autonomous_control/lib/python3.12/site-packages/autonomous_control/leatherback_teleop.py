import time
import threading

import rclpy
from rclpy.node import Node
from ackermann_msgs.msg import AckermannDriveStamped
from pynput import keyboard


class LeatherbackTeleop(Node):

    def __init__(self):
        super().__init__('leatherback_teleop')

        self.publisher = self.create_publisher(
            AckermannDriveStamped,
            '/ackermann_cmd',
            10
        )

        # Vehicle limits
        self.max_speed = 1.0
        self.max_steering = 0.35

        # Current vehicle commands
        self.speed = 0.0
        self.steering = 0.0

        # Keys currently being held
        self.pressed_keys = set()
        self.lock = threading.Lock()

        # Motion response
        self.acceleration_rate = 0.6       # m/s^2
        self.deceleration_rate = 1.2       # m/s^2
        self.steering_rate = 1.0           # rad/s
        self.steering_return_rate = 1.2    # rad/s

        self.emergency_stop = False
        self.running = True

        # Keyboard listener
        self.listener = keyboard.Listener(
            on_press=self.on_key_press,
            on_release=self.on_key_release
        )

        self.listener.start()

        # Control loop: 20 Hz
        self.last_time = time.monotonic()
        self.timer = self.create_timer(0.05, self.control_loop)

        self.get_logger().info('Leatherback teleoperation started.')

    def on_key_press(self, key):

        try:
            char = key.char.lower() if key.char else None
        except AttributeError:
            char = None

        with self.lock:

            if char in ('w', 'a', 's', 'd'):
                self.pressed_keys.add(char)

            elif key == keyboard.Key.space:
                self.emergency_stop = True

            elif char == 'x':
                self.running = False

    def on_key_release(self, key):

        try:
            char = key.char.lower() if key.char else None
        except AttributeError:
            char = None

        with self.lock:

            if char in ('w', 'a', 's', 'd'):
                self.pressed_keys.discard(char)

    def approach(self, current, target, rate, dt):

        difference = target - current
        max_change = rate * dt

        if abs(difference) <= max_change:
            return target

        return current + max_change * (
            1.0 if difference > 0 else -1.0
        )

    def publish_command(self):

        msg = AckermannDriveStamped()

        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = 'base_link'

        msg.drive.speed = float(self.speed)
        msg.drive.steering_angle = float(self.steering)

        self.publisher.publish(msg)

    def control_loop(self):

        now = time.monotonic()
        dt = min(now - self.last_time, 0.1)
        self.last_time = now

        with self.lock:

            keys = self.pressed_keys.copy()
            emergency = self.emergency_stop

        # Emergency stop
        if emergency:

            self.speed = 0.0
            self.steering = 0.0

            self.publish_command()

            with self.lock:
                self.emergency_stop = False
                self.pressed_keys.clear()

            return

        # Calculate target speed
        if 'w' in keys and 's' not in keys:
            target_speed = self.max_speed

        elif 's' in keys and 'w' not in keys:
            target_speed = -self.max_speed

        else:
            target_speed = 0.0

        # Calculate target steering
        if 'a' in keys and 'd' not in keys:
            target_steering = self.max_steering

        elif 'd' in keys and 'a' not in keys:
            target_steering = -self.max_steering

        else:
            target_steering = 0.0

        # Smooth acceleration and deceleration
        if abs(target_speed) > abs(self.speed) and (
            target_speed * self.speed >= 0
        ):
            speed_rate = self.acceleration_rate
        else:
            speed_rate = self.deceleration_rate

        self.speed = self.approach(
            self.speed,
            target_speed,
            speed_rate,
            dt
        )

        # Smooth steering and automatic centering
        if target_steering == 0.0:
            steering_rate = self.steering_return_rate
        else:
            steering_rate = self.steering_rate

        self.steering = self.approach(
            self.steering,
            target_steering,
            steering_rate,
            dt
        )

        self.publish_command()

        print(
            f'\rSpeed: {self.speed:+.2f} m/s | '
            f'Steering: {self.steering:+.2f} rad',
            end='',
            flush=True
        )

    def destroy_node(self):

        self.speed = 0.0
        self.steering = 0.0

        # Publish several stop commands before exiting
        for _ in range(5):
            self.publish_command()
            time.sleep(0.05)

        self.running = False

        self.listener.stop()

        super().destroy_node()


def main(args=None):

    rclpy.init(args=args)

    node = LeatherbackTeleop()

    print('\n========== LEATHERBACK TELEOPERATION ==========')
    print(' Hold W     : Accelerate')
    print(' Hold S     : Reverse')
    print(' Hold A     : Steer left')
    print(' Hold D     : Steer right')
    print(' Release A/D: Return steering to center')
    print(' Release W/S: Gradually stop')
    print(' SPACE      : Emergency stop')
    print(' X          : Exit')
    print('===============================================\n')

    try:

        while rclpy.ok() and node.running:
            rclpy.spin_once(node, timeout_sec=0.05)

    except KeyboardInterrupt:
        pass

    finally:

        node.destroy_node()
        rclpy.shutdown()

        print('\nTeleoperation stopped.')


if __name__ == '__main__':
    main()