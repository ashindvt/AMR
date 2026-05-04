#!/usr/bin/env python3
"""
base_controller.py
------------------
Subscribes to /cmd_vel and drives Johnson DC motors via MDD3A
using proportional differential drive PWM on Pi5 GPIO.

Robot specs:
  Wheel radius : 0.03622 m
  Wheelbase    : 0.29 m
  Max speed    : 0.5 m/s (tune this to your motor's actual max)
"""

import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Twist

try:
    from gpiozero import PWMOutputDevice
except ImportError:
    raise RuntimeError("gpiozero not found. Run: pip install gpiozero")

# ── Robot physical constants ──────────────────────────────────────────────────
WHEEL_RADIUS = 0.03619   # metres
WHEELBASE    = 0.29      # metres (centre-to-centre)
MAX_SPEED    = 0.5       # m/s — robot's maximum linear speed (tune this)
MIN_PWM      = 0.15      # minimum PWM to overcome motor stiction (tune this)

# ── GPIO pin assignments (MDD3A) ──────────────────────────────────────────────
# Left motor
LEFT_A_PIN  = 23
LEFT_B_PIN  = 18
# Right motor
RIGHT_A_PIN = 24
RIGHT_B_PIN = 19


class BaseController(Node):

    def __init__(self):
        super().__init__('base_controller')

        # --- Motor PWM outputs -------------------------------------------
        self.m1a = PWMOutputDevice(LEFT_A_PIN)
        self.m1b = PWMOutputDevice(LEFT_B_PIN)
        self.m2a = PWMOutputDevice(RIGHT_A_PIN)
        self.m2b = PWMOutputDevice(RIGHT_B_PIN)

        # --- ROS subscriber ----------------------------------------------
        self.create_subscription(Twist, '/cmd_vel', self.cmd_vel_callback, 10)

        # --- Safety timer: stop if no cmd_vel for 0.5 s ------------------
        self._last_cmd_time = self.get_clock().now()
        self.create_timer(0.1, self._watchdog)

        self.get_logger().info(
            f"BaseController ready | radius={WHEEL_RADIUS}m "
            f"wheelbase={WHEELBASE}m max={MAX_SPEED}m/s"
        )

    # ── Watchdog ──────────────────────────────────────────────────────────────
    def _watchdog(self):
        """Stop motors if no command received for 500 ms."""
        dt = (self.get_clock().now() - self._last_cmd_time).nanoseconds / 1e9
        if dt > 0.5:
            self._set_motors(0.0, 0.0)

    # ── cmd_vel callback ──────────────────────────────────────────────────────
    def cmd_vel_callback(self, msg: Twist):
        self._last_cmd_time = self.get_clock().now()

        linear  = msg.linear.x
        angular = msg.angular.z

        # Differential drive kinematics → wheel speeds (m/s)
        left_speed  = linear - (angular * WHEELBASE / 2.0)
        right_speed = linear + (angular * WHEELBASE / 2.0)

        # Normalise to [-1, +1] using MAX_SPEED
        left_pwm  = left_speed  / MAX_SPEED
        right_pwm = right_speed / MAX_SPEED

        # Clamp to valid range
        left_pwm  = max(-1.0, min(1.0, left_pwm))
        right_pwm = max(-1.0, min(1.0, right_pwm))

        self._set_motors(left_pwm, right_pwm)

        self.get_logger().debug(
            f"cmd_vel → L={left_pwm:.2f} R={right_pwm:.2f}"
        )

    # ── Motor output ──────────────────────────────────────────────────────────
    def _set_motors(self, left: float, right: float):
        """
        Set motor PWM.  Positive = forward, negative = backward.
        Applies MIN_PWM deadband to overcome stiction.
        """
        self._drive_motor(self.m1a, self.m1b, left)
        self._drive_motor(self.m2a, self.m2b, right)

    def _drive_motor(self, pin_a, pin_b, value: float):
        if abs(value) < 0.01:          # dead zone → full stop
            pin_a.value = 0.0
            pin_b.value = 0.0
        elif value > 0:                # forward
            pwm = MIN_PWM + (1.0 - MIN_PWM) * value
            pin_a.value = 0.0
            pin_b.value = pwm
        else:                          # backward
            pwm = MIN_PWM + (1.0 - MIN_PWM) * abs(value)
            pin_a.value = pwm
            pin_b.value = 0.0

    # ── Cleanup ───────────────────────────────────────────────────────────────
    def destroy_node(self):
        self._set_motors(0.0, 0.0)
        super().destroy_node()


def main(args=None):
    rclpy.init(args=args)
    node = BaseController()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()