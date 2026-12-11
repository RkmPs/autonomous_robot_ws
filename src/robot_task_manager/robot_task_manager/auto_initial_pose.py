"""Kirim initial pose AMCL berulang sampai map->odom tersedia.

HANYA aman bila robot pasti berada di pose ini, misalnya baru di-spawn oleh launch
yang sama (spawn di x=0, y=0). Exit 0 = siap, 1 = timeout, 130 = dihentikan.
"""
import math
import sys
import time

import rclpy
from geometry_msgs.msg import PoseWithCovarianceStamped
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.time import Time
from tf2_ros import Buffer, TransformListener


class Sender(Node):
    def __init__(self):
        super().__init__(
            'auto_initial_pose',
            parameter_overrides=[
                Parameter('use_sim_time', Parameter.Type.BOOL, True)])
        for name, default in (('x', 0.0), ('y', 0.0), ('yaw', 0.0),
                              ('timeout_sec', 120.0), ('period_sec', 2.0)):
            self.declare_parameter(name, default)
        self.pub = self.create_publisher(PoseWithCovarianceStamped, '/initialpose', 10)
        self.buf = Buffer()
        self.tfl = TransformListener(self.buf, self)
        self.sent = 0

    def val(self, name):
        return float(self.get_parameter(name).value)

    def map_odom_age(self):
        tf = self.buf.lookup_transform('map', 'odom', Time())
        return (self.get_clock().now()
                - Time.from_msg(tf.header.stamp)).nanoseconds / 1e9

    def send(self):
        yaw = self.val('yaw')
        m = PoseWithCovarianceStamped()
        m.header.frame_id = 'map'
        m.pose.pose.position.x = self.val('x')
        m.pose.pose.position.y = self.val('y')
        m.pose.pose.orientation.z = math.sin(yaw / 2.0)
        m.pose.pose.orientation.w = math.cos(yaw / 2.0)
        cov = [0.0] * 36
        cov[0] = 0.25
        cov[7] = 0.25
        cov[35] = 0.0685
        m.pose.covariance = cov
        self.pub.publish(m)
        self.sent += 1


def main(args=None):
    rclpy.init(args=args)
    node = Sender()
    timeout = node.val('timeout_sec')
    period = node.val('period_sec')
    t0 = time.monotonic()
    last_send = -999.0
    last_wait = -999.0
    code = 1
    try:
        while time.monotonic() - t0 < timeout:
            rclpy.spin_once(node, timeout_sec=0.2)
            try:
                age = node.map_odom_age()
                if -5.0 <= age <= 2.0:
                    node.get_logger().info(
                        f'map->odom tersedia (umur {age:.2f} s) setelah '
                        f'{node.sent} kali kirim initial pose '
                        f'({node.val("x"):.2f}, {node.val("y"):.2f}, '
                        f'yaw {node.val("yaw"):.2f})')
                    code = 0
                    break
            except Exception:
                pass
            waited = time.monotonic() - t0
            if waited - last_send >= period:
                if node.pub.get_subscription_count() >= 1:
                    node.send()
                    last_send = waited
                    if node.sent == 1 or node.sent % 5 == 0:
                        node.get_logger().info(
                            f'initial pose dikirim ({node.sent}x); menunggu map->odom')
                elif waited - last_wait >= 5.0:
                    last_wait = waited
                    node.get_logger().warning(
                        'menunggu subscriber /initialpose (AMCL sudah aktif?)')
        if code != 0:
            node.get_logger().error(
                f'TIMEOUT {timeout:.0f} s: map->odom tidak tersedia setelah '
                f'{node.sent} kali kirim initial pose')
    except KeyboardInterrupt:
        code = 130
    except Exception:  # shutdown bersamaan (Ctrl+C) melempar error konteks
        code = 130 if not rclpy.ok() else 1
    finally:
        try:
            node.destroy_node()
        except Exception:
            pass
        if rclpy.ok():
            rclpy.shutdown()
    sys.exit(code)


if __name__ == '__main__':
    main()
