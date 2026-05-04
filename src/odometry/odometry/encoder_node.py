#!/usr/bin/env python3
"""
encoder_node.py
---------------
Receives pre-computed odometry from the Arduino over serial and
publishes it as nav_msgs/Odometry + broadcasts odom → base_link TF.

Arduino sends at 20 Hz:
    "x,y,theta\n"   e.g.  "0.1234,0.0056,0.0120\n"

On startup, sends 'r' to the Arduino to reset its pose to (0, 0, 0).
"""

import math
import time

import rclpy
from rclpy.node import Node
import serial

from nav_msgs.msg import Odometry
from geometry_msgs.msg import TransformStamped, Quaternion
from tf2_ros import TransformBroadcaster

SERIAL_PORT = '/dev/ttyACM0'
BAUD_RATE   = 115200


class EncoderNode(Node):

    def __init__(self):
        super().__init__('encoder_node')

        # --- Serial port ---------------------------------------------------
        self.get_logger().info(f'Opening {SERIAL_PORT} @ {BAUD_RATE} baud ...')
        self.ser = serial.Serial(SERIAL_PORT, BAUD_RATE, timeout=1.0)

        # Wait for Arduino to finish booting (DTR reset takes ~1-2 s)
        time.sleep(2.0)

        # Reset Arduino odometry to (0, 0, 0)
        self.ser.write(b'r')
        self.ser.flush()
        self.get_logger().info("Sent 'r' — Arduino odometry reset.")

        # --- ROS publisher + TF broadcaster --------------------------------
        self.odom_pub       = self.create_publisher(Odometry, '/odom', 10)
        self.tf_broadcaster = TransformBroadcaster(self)

        # Poll serial at 50 Hz (Arduino only sends at 20 Hz, but we want
        # to drain the buffer promptly)
        self.create_timer(0.02, self.read_serial)

    # -----------------------------------------------------------------------
    def read_serial(self):
        if not self.ser.in_waiting:
            return

        try:
            line = self.ser.readline().decode('utf-8', errors='ignore').strip()
        except Exception as e:
            self.get_logger().warn(f'Serial read error: {e}')
            return

        if not line:
            return

        parts = line.split(',')
        if len(parts) != 3:
            return                          # ignore malformed lines silently

        try:
            x     = float(parts[0])
            y     = float(parts[1])
            theta = float(parts[2])
        except ValueError:
            return                          # ignore non-numeric lines silently

        now = self.get_clock().now().to_msg()

        # theta (radians) → quaternion  (only conversion needed; all pose
        # math was already done on the Arduino)
        q = Quaternion()
        q.x = 0.0
        q.y = 0.0
        q.z = math.sin(theta / 2.0)
        q.w = math.cos(theta / 2.0)

        # --- Publish /odom --------------------------------------------------
        odom = Odometry()
        odom.header.stamp       = now
        odom.header.frame_id    = 'odom'
        odom.child_frame_id     = 'base_link'

        odom.pose.pose.position.x  = x
        odom.pose.pose.position.y  = y
        odom.pose.pose.position.z  = 0.0
        odom.pose.pose.orientation = q

        self.odom_pub.publish(odom)

        # --- Broadcast TF: odom → base_link ---------------------------------
        tf = TransformStamped()
        tf.header.stamp       = now
        tf.header.frame_id    = 'odom'
        tf.child_frame_id     = 'base_link'

        tf.transform.translation.x = x
        tf.transform.translation.y = y
        tf.transform.translation.z = 0.0
        tf.transform.rotation      = q

        self.tf_broadcaster.sendTransform(tf)

    # -----------------------------------------------------------------------
    def destroy_node(self):
        if hasattr(self, 'ser') and self.ser.is_open:
            self.ser.close()
        super().destroy_node()


def main(args=None):
    rclpy.init(args=args)
    node = EncoderNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()