"""Klien CLI untuk action /transport_task."""
import argparse
import math
import signal
import sys
import time

import rclpy
from nav_msgs.msg import Odometry
from rclpy.action import ActionClient
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data

from robot_interfaces.action import TransportTask

EXIT = {'SUCCEEDED': 0, 'FAILED': 12, 'CANCELED': 10, 'REJECTED': 11}
HARD_LIMIT_SEC = 400.0


class Client(Node):
    def __init__(self, quiet):
        super().__init__('task_client')
        self.quiet = quiet
        self.ac = ActionClient(self, TransportTask, 'transport_task')
        self.odom = []
        self.fb = []
        self.create_subscription(
            Odometry, '/omni_base_controller/odom', self._on_odom,
            qos_profile_sensor_data)

    def _on_odom(self, m):
        v = m.twist.twist
        self.odom.append((time.monotonic(), math.hypot(v.linear.x, v.linear.y),
                          abs(v.angular.z)))

    def on_feedback(self, msg):
        f = msg.feedback
        self.fb.append((f.state, f.distance_remaining, f.elapsed_sec))
        if not self.quiet:
            print(f'  {f.state} sisa={f.distance_remaining:.2f} m '
                  f't={f.elapsed_sec:.1f} s recoveries={f.recoveries}', flush=True)


def spin_until(node, cond, timeout):
    t0 = time.monotonic()
    while time.monotonic() - t0 < timeout:
        if cond():
            return True
        rclpy.spin_once(node, timeout_sec=0.05)
    return cond()


def run(node, a, intr):
    if not node.ac.wait_for_server(timeout_sec=a.server_wait):
        print(f'{a.label} | GAGAL: server /transport_task tidak tersedia '
              f'dalam {a.server_wait:.0f} s (task_manager sudah berjalan?)')
        return 2
    spin_until(node, lambda: len(node.odom) > 0, 3.0)  # tunggu odom pertama (discovery)
    goal = TransportTask.Goal(x=a.x, y=a.y, yaw=a.yaw, timeout_sec=a.timeout)
    send = node.ac.send_goal_async(goal, feedback_callback=node.on_feedback)
    if not spin_until(node, send.done, 10.0):
        print(f'{a.label} | GAGAL: tidak ada respons dari server dalam 10 s')
        return 3
    handle = send.result()
    if not handle.accepted:
        print(f'{a.label} | goal DITOLAK server (sedang sibuk atau nilai tidak valid)')
        return 4
    res_fut = handle.get_result_async()
    t_acc = time.monotonic()
    cancel_fut, canceled_by = None, None
    while not res_fut.done():
        now = time.monotonic()
        if cancel_fut is None:
            if intr['v']:
                canceled_by = 'ctrl+c'
            elif a.cancel_after is not None and now - t_acc >= a.cancel_after:
                canceled_by = 'cancel-after'
            elif now - t_acc > HARD_LIMIT_SEC:
                canceled_by = 'batas-klien'
            if canceled_by:
                cancel_fut = handle.cancel_goal_async()
        rclpy.spin_once(node, timeout_sec=0.05)

    res = res_fut.result().result
    cancel_txt = 'tanpa cancel'
    if cancel_fut is not None:
        spin_until(node, cancel_fut.done, 3.0)
        if cancel_fut.done():
            cr = cancel_fut.result()
            cancel_txt = (f'cancel({canceled_by}) rc={cr.return_code} '
                          f'n={len(cr.goals_canceling)}')
        else:
            cancel_txt = f'cancel({canceled_by}) tanpa respons'

    stop_txt = ''
    if a.verify_stop:
        t_end = time.monotonic()
        spin_until(node, lambda: False, 3.0)
        smp = [s for s in node.odom if s[0] >= t_end]
        if smp:
            nan = float('nan')
            first = [s for s in smp if s[0] <= t_end + 0.2]
            tail = [s for s in smp if s[0] >= t_end + 2.0]
            moving = [s for s in smp if s[1] > 0.01 or s[2] > 0.02]
            settle = (moving[-1][0] - t_end) if moving else 0.0
            stop_txt = (
                f'stop: awal_lin={max([s[1] for s in first] or [nan]):.3f} '
                f'settle={settle:.2f}s '
                f'akhir_lin={max([s[1] for s in tail] or [nan]):.4f} '
                f'akhir_ang={max([s[2] for s in tail] or [nan]):.4f} n={len(smp)}')
        else:
            stop_txt = 'stop: TIDAK TERUKUR (n=0)'

    sisa = ','.join(f'{d:.2f}' for s, d, _ in node.fb if s == 'NAVIGATING') or '-'
    line = (f'{a.label} | {cancel_txt} | outcome={res.outcome} '
            f'ec={res.nav2_error_code} final_dist={res.final_distance:.3f} | '
            f'{stop_txt} | sisa={sisa}')
    if res.outcome in ('FAILED', 'REJECTED'):
        line += f' | msg={res.message[:140]}'
    print(line, flush=True)
    return 130 if canceled_by == 'ctrl+c' else EXIT.get(res.outcome, 12)


def main(args=None):
    ap = argparse.ArgumentParser(description='Klien CLI /transport_task')
    ap.add_argument('--x', type=float, required=True)
    ap.add_argument('--y', type=float, required=True)
    ap.add_argument('--yaw', type=float, default=0.0, help='radian')
    ap.add_argument('--timeout', type=float, default=0.0, help='detik; 0 = default server')
    ap.add_argument('--cancel-after', type=float, default=None,
                    help='batalkan N detik setelah goal diterima')
    ap.add_argument('--server-wait', type=float, default=10.0)
    ap.add_argument('--verify-stop', action='store_true')
    ap.add_argument('--quiet', action='store_true')
    ap.add_argument('--label', default='tugas')
    a = ap.parse_args(args)

    rclpy.init()
    intr = {'v': False}
    signal.signal(signal.SIGINT, lambda *_: intr.__setitem__('v', True))
    node = Client(a.quiet)
    code = 1
    try:
        code = run(node, a, intr)
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
    sys.exit(code)


if __name__ == '__main__':
    main()
