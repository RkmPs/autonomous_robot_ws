"""Tunggu simulasi siap: /clock berjalan, /scan masuk, dan TF odom->base_footprint ada.

Exit 0 = siap, 1 = timeout, 130 = dihentikan.
"""
import sys
import time

import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from rclpy.time import Time
from rosgraph_msgs.msg import Clock
from sensor_msgs.msg import LaserScan
from tf2_ros import Buffer, TransformListener


class Waiter(Node):
    def __init__(self):
        super().__init__('wait_for_sim')
        self.declare_parameter('timeout_sec', 180.0)
        self.clock_n = 0
        self.scan_n = 0
        self.buf = Buffer()
        self.tfl = TransformListener(self.buf, self)
        self.create_subscription(
            Clock, '/clock', self._on_clock, qos_profile_sensor_data)
        self.create_subscription(
            LaserScan, '/scan', self._on_scan, qos_profile_sensor_data)

    def _on_clock(self, _msg):
        self.clock_n += 1

    def _on_scan(self, _msg):
        self.scan_n += 1

    def missing(self):
        out = []
        if self.clock_n < 5:
            out.append('/clock')
        if self.scan_n < 1:
            out.append('/scan')
        try:
            self.buf.lookup_transform('odom', 'base_footprint', Time())
        except Exception:
            out.append('TF odom->base_footprint')
        return out


def main(args=None):
    rclpy.init(args=args)
    node = Waiter()
    timeout = float(node.get_parameter('timeout_sec').value)
    t0 = time.monotonic()
    last_msg = -999.0
    code = 1
    try:
        while time.monotonic() - t0 < timeout:
            rclpy.spin_once(node, timeout_sec=0.2)
            miss = node.missing()
            if not miss:
                node.get_logger().info(
                    f'simulasi siap (clock={node.clock_n} scan={node.scan_n}, '
                    'TF odom->base_footprint ada)')
                code = 0
                break
            waited = time.monotonic() - t0
            if waited - last_msg >= 5.0:
                last_msg = waited
                node.get_logger().warning(
                    f'menunggu simulasi: belum ada {", ".join(miss)} '
                    f'({waited:.0f}/{timeout:.0f} s)')
        if code != 0:
            node.get_logger().error(
                f'TIMEOUT {timeout:.0f} s: simulasi belum siap '
                f'({", ".join(node.missing())}). Sistem dihentikan.')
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
