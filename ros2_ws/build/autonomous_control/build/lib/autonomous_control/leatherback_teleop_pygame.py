#!/usr/bin/env python3

"""
Leatherback keyboard teleoperation using a dedicated Pygame window.

Controls:
    W       Forward
    S       Reverse
    A       Steer left
    D       Steer right
    SPACE   Stop (takes priority while held)
    X / ESC Quit

Publishes:
    /ackermann_cmd (ackermann_msgs/msg/AckermannDriveStamped)

The node publishes continuously at 20 Hz. Key release is handled explicitly:
releasing W/S returns speed to zero; releasing A/D returns steering to zero.
"""

import sys
import pygame
import rclpy

from rclpy.node import Node
from ackermann_msgs.msg import AckermannDriveStamped


class LeatherbackTeleop(Node):
    def __init__(self):
        super().__init__("leatherback_teleop")

        self.declare_parameter("ackermann_topic", "/ackermann_cmd")
        self.publisher = self.create_publisher(
            AckermannDriveStamped,
            str(self.get_parameter("ackermann_topic").value),
            10,
        )

        # Adjustable parameters
        self.declare_parameter("speed", 1.0)
        self.declare_parameter("steering_angle", 0.35)
        self.declare_parameter("publish_rate", 20.0)

        self.speed_value = float(self.get_parameter("speed").value)
        self.steering_value = float(
            self.get_parameter("steering_angle").value
        )
        publish_rate = float(self.get_parameter("publish_rate").value)

        if publish_rate <= 0.0:
            raise ValueError("publish_rate must be greater than zero")

        self.pressed_keys = set()
        self.speed = 0.0
        self.steering = 0.0
        self.emergency_stop = False

        self.timer = self.create_timer(
            1.0 / publish_rate,
            self.publish_command,
        )

        self.get_logger().info(
            "Pygame teleoperation started. "
            "W/S: speed | A/D: steering | SPACE: stop | X/ESC: quit"
        )

    def update_command_from_keys(self):
        # Space has priority over all movement commands.
        if self.emergency_stop:
            self.speed = 0.0
            self.steering = 0.0
            return

        forward = pygame.K_w in self.pressed_keys
        reverse = pygame.K_s in self.pressed_keys
        left = pygame.K_a in self.pressed_keys
        right = pygame.K_d in self.pressed_keys

        if forward and not reverse:
            self.speed = self.speed_value
        elif reverse and not forward:
            self.speed = -self.speed_value
        else:
            self.speed = 0.0

        if left and not right:
            self.steering = self.steering_value
        elif right and not left:
            self.steering = -self.steering_value
        else:
            self.steering = 0.0

    def publish_command(self):
        msg = AckermannDriveStamped()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = "base_link"
        msg.drive.speed = float(self.speed)
        msg.drive.steering_angle = float(self.steering)
        self.publisher.publish(msg)

    def stop_vehicle(self, repeat=3):
        self.speed = 0.0
        self.steering = 0.0
        for _ in range(repeat):
            self.publish_command()


def main(args=None):
    rclpy.init(args=args)
    node = LeatherbackTeleop()

    pygame.init()
    pygame.display.set_caption("Leatherback Robot - Keyboard Teleoperation")
    screen = pygame.display.set_mode((560, 360))
    clock = pygame.time.Clock()

    font = pygame.font.Font(None, 34)
    small_font = pygame.font.Font(None, 25)

    running = True
    window_focused = True

    try:
        while running and rclpy.ok():
            for event in pygame.event.get():
                if event.type == pygame.QUIT:
                    running = False

                elif event.type == pygame.KEYDOWN:
                    if event.key in (pygame.K_x, pygame.K_ESCAPE):
                        running = False
                    elif event.key == pygame.K_SPACE:
                        node.emergency_stop = True
                        node.pressed_keys.clear()
                    else:
                        node.pressed_keys.add(event.key)

                elif event.type == pygame.KEYUP:
                    if event.key == pygame.K_SPACE:
                        node.emergency_stop = False
                    else:
                        node.pressed_keys.discard(event.key)

                # Avoid a held key remaining active if the window loses focus.
                elif event.type == pygame.WINDOWFOCUSLOST:
                    window_focused = False
                    node.pressed_keys.clear()
                    node.emergency_stop = False

                elif event.type == pygame.WINDOWFOCUSGAINED:
                    window_focused = True

            node.update_command_from_keys()
            rclpy.spin_once(node, timeout_sec=0.0)

            screen.fill((28, 32, 40))

            title = font.render("LEATHERBACK TELEOPERATION", True, (245, 245, 245))
            screen.blit(title, (35, 28))

            status = "FOCUS: ACTIVE" if window_focused else "FOCUS LOST - CLICK WINDOW"
            status_color = (100, 220, 130) if window_focused else (255, 190, 80)
            screen.blit(small_font.render(status, True, status_color), (35, 78))

            speed_text = small_font.render(
                f"Speed: {node.speed:.2f} m/s",
                True,
                (245, 245, 245),
            )
            steering_text = small_font.render(
                f"Steering: {node.steering:.2f} rad",
                True,
                (245, 245, 245),
            )
            screen.blit(speed_text, (35, 125))
            screen.blit(steering_text, (35, 160))

            if node.emergency_stop:
                state_text = "STOP ACTIVE"
                state_color = (255, 90, 90)
            elif node.speed == 0.0 and node.steering == 0.0:
                state_text = "IDLE"
                state_color = (190, 190, 190)
            else:
                state_text = "MOVING"
                state_color = (100, 220, 130)

            screen.blit(
                font.render(state_text, True, state_color),
                (35, 210),
            )

            instructions = [
                "W: Forward     S: Reverse",
                "A: Left        D: Right",
                "Release a key to return that command to zero",
                "SPACE: Stop    X / ESC: Quit",
            ]
            for index, line in enumerate(instructions):
                screen.blit(
                    small_font.render(line, True, (205, 210, 220)),
                    (35, 255 + index * 23),
                )

            pygame.display.flip()
            clock.tick(60)

    except KeyboardInterrupt:
        pass
    finally:
        node.stop_vehicle()
        node.destroy_node()
        pygame.quit()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
