"""Tunggu transform map -> odom (AMCL sudah punya pose). Exit 0 = siap, 1 = timeout."""
import sys
import time

import rclpy
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.time import Time
from tf2_ros import Buffer, TransformListener


class Waiter(Node):
    def __init__(self):
        super().__init__(
            'wait_for_map_odom',
            parameter_overrides=[
                Parameter('use_sim_time', Parameter.Type.BOOL, True)])
        self.declare_parameter('timeout_sec', 60.0)
        self.declare_parameter('max_age_sec', 2.0)
        self.buf = Buffer()
        self.tfl = TransformListener(self.buf, self)

    def age(self):
        tf = self.buf.lookup_transform('map', 'odom', Time())
        stamp = Time.from_msg(tf.header.stamp)
        return (self.get_clock().now() - stamp).nanoseconds / 1e9


def main(args=None):
    rclpy.init(args=args)
    node = Waiter()
    timeout = float(node.get_parameter('timeout_sec').value)
    max_age = float(node.get_parameter('max_age_sec').value)
    t0 = time.monotonic()
    last_msg = -999.0
    code = 1
    try:
        while time.monotonic() - t0 < timeout:
            rclpy.spin_once(node, timeout_sec=0.2)
            try:
                age = node.age()
                if -5.0 <= age <= max_age:  # AMCL memajukan stempel sampai transform_tolerance
                    node.get_logger().info(f'map->odom tersedia (umur {age:.2f} s)')
                    code = 0
                    break
                reason = (f'map->odom ada tetapi umur {age:.2f} s '
                          f'(maks {max_age:.1f} s)')
            except Exception as exc:
                reason = f'map->odom belum tersedia ({type(exc).__name__})'
            waited = time.monotonic() - t0
            if waited - last_msg >= 5.0:
                last_msg = waited
                node.get_logger().warning(
                    f'{reason}; menunggu {waited:.0f}/{timeout:.0f} s. '
                    f'Pastikan localization berjalan dan beri initial pose AMCL.')
        if code != 0:
            node.get_logger().error(
                f'TIMEOUT {timeout:.0f} s: map->odom tidak tersedia. '
                f'Nav2 TIDAK diluncurkan.')
    except KeyboardInterrupt:
        code = 130
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
    sys.exit(code)


if __name__ == '__main__':
    main()
