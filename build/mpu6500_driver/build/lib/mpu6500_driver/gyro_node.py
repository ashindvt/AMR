#!/usr/bin/env python3
"""
gyro_node.py
------------
Reads MPU6500 over I2C and publishes sensor_msgs/Imu on /imu/data.

Improvements over original:
  - Uses smbus2 (more reliable on Pi 5 than smbus)
  - Catches I2C errors per-read with retry — a single glitch does NOT
    kill the node, it just skips that cycle and logs a warning
  - Wakes the sensor on init and verifies WHO_AM_I register
"""

import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Imu

try:
    import smbus2 as smbus
except ImportError:
    import smbus          # fallback to original smbus if smbus2 not installed

import math
import time

MPU6500_ADDR   = 0x68
REG_PWR_MGMT_1 = 0x6B
REG_WHO_AM_I   = 0x75
REG_ACCEL_XOUT = 0x3B
REG_GYRO_XOUT  = 0x43

ACCEL_SCALE = 16384.0   # ±2g range
GYRO_SCALE  = 131.0     # ±250 °/s range
DEG_TO_RAD  = math.pi / 180.0
GRAVITY     = 9.81


class Mpu6500Node(Node):

    def __init__(self):
        super().__init__('mpu6500_node')

        # --- Open I2C bus --------------------------------------------------
        try:
            self.bus = smbus.SMBus(1)
        except Exception as e:
            self.get_logger().fatal(f'Cannot open I2C bus: {e}')
            raise

        # --- Wake up MPU6500 -----------------------------------------------
        time.sleep(0.5)  # give I2C bus time to settle on boot
        
        max_retries = 10
        for attempt in range(max_retries):
            try:
                self.bus.write_byte_data(MPU6500_ADDR, REG_PWR_MGMT_1, 0x00)
                time.sleep(0.1)
                self.get_logger().info(f'MPU6500 woke up on attempt {attempt+1}')
                break
            except Exception as e:
                self.get_logger().warn(f'Wake attempt {attempt+1}/{max_retries} failed: {e}')
                time.sleep(1.0)
        else:
            self.get_logger().fatal('Failed to wake MPU6500 after all retries')
            raise RuntimeError('MPU6500 unreachable')

        # --- Verify WHO_AM_I (should be 0x70 for MPU6500) ------------------
        try:
            who = self.bus.read_byte_data(MPU6500_ADDR, REG_WHO_AM_I)
            self.get_logger().info(f'MPU WHO_AM_I = 0x{who:02X}  (expect 0x70 for MPU6500)')
        except Exception as e:
            self.get_logger().warn(f'WHO_AM_I read failed: {e}')

        # --- ROS publisher -------------------------------------------------
        self.publisher_ = self.create_publisher(Imu, '/imu/data', 10)
        self.timer = self.create_timer(0.1, self.timer_callback)  # 10 Hz
        self.get_logger().info('MPU6500 node started.')

    # -----------------------------------------------------------------------
    def read_word_2c(self, reg, retries=3):
        """Read a signed 16-bit word from reg:reg+1 with retry on I2C error."""
        for attempt in range(retries):
            try:
                high = self.bus.read_byte_data(MPU6500_ADDR, reg)
                low  = self.bus.read_byte_data(MPU6500_ADDR, reg + 1)
                val  = (high << 8) + low
                return val - 65536 if val >= 0x8000 else val
            except Exception as e:
                if attempt < retries - 1:
                    time.sleep(0.002)   # 2 ms before retry
                else:
                    raise               # re-raise on final attempt

    # -----------------------------------------------------------------------
    def timer_callback(self):
        msg = Imu()
        msg.header.stamp    = self.get_clock().now().to_msg()
        msg.header.frame_id = 'imu_link'

        # --- Read all 6 axes — skip this cycle if I2C fails ----------------
        try:
            ax = self.read_word_2c(REG_ACCEL_XOUT)
            ay = self.read_word_2c(REG_ACCEL_XOUT + 2)
            az = self.read_word_2c(REG_ACCEL_XOUT + 4)
            gx = self.read_word_2c(REG_GYRO_XOUT)
            gy = self.read_word_2c(REG_GYRO_XOUT + 2)
            gz = self.read_word_2c(REG_GYRO_XOUT + 4)
        except Exception as e:
            self.get_logger().warn(f'I2C read failed, skipping cycle: {e}')
            return      # <-- skip this cycle, node stays alive

        # --- Linear acceleration (m/s²) ------------------------------------
        msg.linear_acceleration.x = (ax / ACCEL_SCALE) * GRAVITY
        msg.linear_acceleration.y = (ay / ACCEL_SCALE) * GRAVITY
        msg.linear_acceleration.z = (az / ACCEL_SCALE) * GRAVITY

        # --- Angular velocity (rad/s) --------------------------------------
        msg.angular_velocity.x = (gx / GYRO_SCALE) * DEG_TO_RAD
        msg.angular_velocity.y = (gy / GYRO_SCALE) * DEG_TO_RAD
        msg.angular_velocity.z = (gz / GYRO_SCALE) * DEG_TO_RAD

        # --- Orientation (neutral — use a filter like robot_localization
        #     to compute real orientation from accel+gyro) ------------------
        msg.orientation.w = 1.0
        msg.orientation.x = 0.0
        msg.orientation.y = 0.0
        msg.orientation.z = 0.0

        # Unknown covariance
        msg.orientation_covariance[0]         = -1.0
        msg.angular_velocity_covariance[0]    =  0.01
        msg.linear_acceleration_covariance[0] =  0.01

        self.publisher_.publish(msg)
        self.get_logger().info('Publishing IMU data...', throttle_duration_sec=5.0)

    # -----------------------------------------------------------------------
    def destroy_node(self):
        if hasattr(self, 'bus'):
            self.bus.close()
        super().destroy_node()


def main(args=None):
    rclpy.init(args=args)
    node = Mpu6500Node()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()