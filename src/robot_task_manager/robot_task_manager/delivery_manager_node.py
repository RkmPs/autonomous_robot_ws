import math
import os
import signal
import threading
import time

import rclpy
from nav_msgs.msg import OccupancyGrid
from rclpy.action import ActionClient, ActionServer, CancelResponse, GoalResponse
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from rclpy.signals import SignalHandlerOptions

from robot_interfaces.action import DeliveryTask, TransportTask
from robot_task_manager.station_record import (DEFAULT_FILE, cell_value,
                                               clearance, load)

POLL_SEC = 0.1
FEEDBACK_SEC = 1.0
SEND_RESPONSE_TIMEOUT_SEC = 10.0
CANCEL_CONFIRM_TIMEOUT_SEC = 15.0
SERVER_WAIT_SEC = 3.0
LEG_EXTRA_SEC = 45.0


class DeliveryManager(Node):
    """Action server /delivery_task: pickup lalu dropoff lewat /transport_task."""

    def __init__(self):
        super().__init__(
            'delivery_manager',
            parameter_overrides=[
                Parameter('use_sim_time', Parameter.Type.BOOL, True)])
        self.declare_parameter('stations_file', DEFAULT_FILE)
        self.declare_parameter('default_leg_timeout_sec', 240.0)
        self.declare_parameter('pickup_dwell_sec', 3.0)
        self.declare_parameter('min_clearance', 0.35)
        self._lock = threading.Lock()
        self._busy = False
        self._stopping = threading.Event()
        self._map = None
        cb = ReentrantCallbackGroup()
        map_qos = QoSProfile(
            depth=1, reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.create_subscription(
            OccupancyGrid, '/map', self._on_map, map_qos, callback_group=cb)
        self._tc = ActionClient(
            self, TransportTask, 'transport_task', callback_group=cb)
        self._server = ActionServer(
            self, DeliveryTask, 'delivery_task',
            execute_callback=self._execute,
            goal_callback=self._on_goal,
            cancel_callback=self._on_cancel,
            callback_group=cb)
        self.get_logger().info('delivery_manager siap')

    def _on_map(self, msg):
        self._map = msg

    # ---------- callback action server ----------
    def _on_goal(self, goal):
        if self._stopping.is_set():
            self.get_logger().warning('goal ditolak: delivery_manager sedang berhenti')
            return GoalResponse.REJECT
        with self._lock:
            if self._busy:
                self.get_logger().warning('goal ditolak: masih ada pengantaran aktif')
                return GoalResponse.REJECT
            self._busy = True
        self.get_logger().info(
            f'goal diterima: pickup="{goal.pickup}" dropoff="{goal.dropoff}" '
            f'leg_timeout={goal.leg_timeout_sec:.1f}')
        return GoalResponse.ACCEPT

    def _on_cancel(self, goal_handle):
        self.get_logger().info('permintaan cancel diterima')
        return CancelResponse.ACCEPT

    def begin_stop(self):
        self.get_logger().info('shutdown: membatalkan pengantaran aktif (jika ada)')
        self._stopping.set()

    def is_busy(self):
        with self._lock:
            return self._busy

    # ---------- hasil ----------
    def _finish(self, goal_handle, outcome, failed_stage, message, dist):
        try:
            if outcome == 'SUCCEEDED':
                goal_handle.succeed()
            elif outcome == 'CANCELED':
                goal_handle.canceled()
            else:
                goal_handle.abort()
        except Exception as exc:
            self.get_logger().error(f'set status gagal: {type(exc).__name__}: {exc}')
        self.get_logger().info(
            f'pengantaran selesai: {outcome} tahap_gagal={failed_stage or "-"} '
            f'jarak_akhir={dist:.3f} m | {message}')
        return DeliveryTask.Result(
            success=(outcome == 'SUCCEEDED'), outcome=outcome,
            failed_stage=failed_stage, message=message,
            final_distance=float(dist))

    def _leg_end(self, goal_handle, stage, kind, msg, dist):
        if kind == 'CANCELED':
            return self._finish(goal_handle, 'CANCELED', stage,
                                'dibatalkan oleh klien', dist)
        if kind == 'STOPPED':
            return self._finish(goal_handle, 'FAILED', stage,
                                'delivery_manager berhenti; perjalanan dibatalkan', dist)
        if kind == 'REJECTED' and stage == 'TO_PICKUP':
            return self._finish(goal_handle, 'REJECTED', stage, msg, dist)
        return self._finish(goal_handle, 'FAILED', stage, msg, dist)

    # ---------- validasi ----------
    def _validate(self, pickup, dropoff):
        errors = []
        path = os.path.expanduser(str(self.get_parameter('stations_file').value))
        st = load(path)
        if not st:
            errors.append(f'stations.yaml kosong atau tidak ada: {path}')
        pts = {}
        for role, name in (('pickup', pickup), ('dropoff', dropoff)):
            if not name:
                errors.append(f'{role} kosong')
            elif name not in st:
                errors.append(f'{role} "{name}" tidak ada '
                              f'(tersedia: {", ".join(sorted(st)) or "-"})')
            else:
                try:
                    s = st[name]
                    x, y, yaw = float(s['x']), float(s['y']), float(s['yaw'])
                except Exception:
                    errors.append(f'{role} "{name}": data stasiun rusak')
                    continue
                if not all(math.isfinite(v) for v in (x, y, yaw)):
                    errors.append(f'{role} "{name}": nilai tidak valid')
                    continue
                pts[role] = (x, y, yaw, name)
        if pickup and pickup == dropoff:
            errors.append('pickup dan dropoff sama')
        if pts:
            m = self._map
            if m is None:
                errors.append('peta /map belum diterima')
            else:
                min_cl = float(self.get_parameter('min_clearance').value)
                radius = max(1.5, min_cl + 0.5)
                for role, (x, y, _yaw, name) in pts.items():
                    val = cell_value(m, x, y)
                    if val is None:
                        errors.append(f'{role} "{name}" di luar peta')
                    elif val != 0:
                        errors.append(f'{role} "{name}": sel tidak bebas (nilai {val})')
                    else:
                        cl = clearance(m, x, y, radius)
                        if cl is not None and cl[0] < min_cl:
                            errors.append(
                                f'{role} "{name}": terlalu dekat rintangan '
                                f'({cl[0]:.2f} m < {min_cl:.2f} m)')
        t0 = time.monotonic()
        while (not self._tc.server_is_ready()
               and time.monotonic() - t0 < SERVER_WAIT_SEC):
            time.sleep(POLL_SEC)
        if not self._tc.server_is_ready():
            errors.append('/transport_task tidak tersedia (task_manager berjalan?)')
        return pts, errors

    # ---------- satu perjalanan ----------
    def _run_leg(self, goal_handle, fb, stage, pt, timeout, t0):
        x, y, yaw, name = pt
        goal = TransportTask.Goal(
            x=float(x), y=float(y), yaw=float(yaw), timeout_sec=float(timeout))
        nav = {'dist': float('nan')}

        def on_fb(msg):
            f = msg.feedback
            if f.state == 'NAVIGATING':
                nav['dist'] = float(f.distance_remaining)

        t_leg = time.monotonic()
        send = self._tc.send_goal_async(goal, feedback_callback=on_fb)
        while not send.done():
            if time.monotonic() - t_leg > SEND_RESPONSE_TIMEOUT_SEC:
                send.cancel()
                return 'FAILED', 'task_manager tidak merespons goal', -1.0
            time.sleep(POLL_SEC)
        handle = send.result()
        if not handle.accepted:
            return 'REJECTED', f'task_manager menolak goal ke {name}', -1.0
        res_future = handle.get_result_async()
        reason = None
        cancel_t = 0.0
        last_fb = -FEEDBACK_SEC
        limit = timeout + LEG_EXTRA_SEC
        while not res_future.done():
            now = time.monotonic()
            if reason is None:
                if goal_handle.is_cancel_requested:
                    reason = 'cancel'
                elif self._stopping.is_set():
                    reason = 'stop'
                elif now - t_leg > limit:
                    reason = 'limit'
                if reason is not None:
                    handle.cancel_goal_async()
                    cancel_t = now
                    self.get_logger().info(
                        f'membatalkan perjalanan ke {name} (alasan: {reason})')
            elif now - cancel_t > CANCEL_CONFIRM_TIMEOUT_SEC:
                return ('FAILED',
                        f'pembatalan perjalanan ke {name} tidak dikonfirmasi; '
                        f'robot mungkin masih bergerak', -1.0)
            if now - last_fb >= FEEDBACK_SEC:
                last_fb = now
                fb.stage = stage
                fb.distance_remaining = nav['dist']
                fb.elapsed_sec = float(now - t0)
                goal_handle.publish_feedback(fb)
                self.get_logger().info(
                    f'{stage} -> {name}: sisa={nav["dist"]:.3f} m t={now - t0:.1f} s')
            time.sleep(POLL_SEC)
        res = res_future.result().result
        dist = float(res.final_distance)
        if reason == 'cancel':
            return 'CANCELED', 'dibatalkan', dist
        if reason == 'stop':
            return 'STOPPED', 'delivery_manager berhenti', dist
        if reason == 'limit':
            return 'FAILED', f'tidak ada hasil dari task_manager dalam {limit:.0f} s', dist
        if res.outcome == 'SUCCEEDED':
            return 'OK', res.message, dist
        if res.outcome == 'CANCELED':
            return 'FAILED', 'perjalanan dibatalkan tak terduga', dist
        if res.outcome == 'REJECTED':
            return 'REJECTED', f'pra-cek task_manager gagal: {res.message}', dist
        return 'FAILED', f'{res.outcome}: {res.message}', dist

    # ---------- eksekusi ----------
    def _execute(self, goal_handle):
        t0 = time.monotonic()
        try:
            goal = goal_handle.request
            fb = DeliveryTask.Feedback()
            fb.stage = 'VALIDATE'
            goal_handle.publish_feedback(fb)
            pts, errors = self._validate(goal.pickup, goal.dropoff)
            if errors:
                return self._finish(
                    goal_handle, 'REJECTED', 'VALIDATE',
                    'validasi gagal -> ' + '; '.join(errors), -1.0)
            if goal_handle.is_cancel_requested:
                return self._finish(goal_handle, 'CANCELED', 'VALIDATE',
                                    'dibatalkan oleh klien', -1.0)
            timeout = (goal.leg_timeout_sec if goal.leg_timeout_sec > 0.0 else
                       float(self.get_parameter('default_leg_timeout_sec').value))
            dwell = float(self.get_parameter('pickup_dwell_sec').value)

            kind, msg, dist = self._run_leg(
                goal_handle, fb, 'TO_PICKUP', pts['pickup'], timeout, t0)
            if kind != 'OK':
                return self._leg_end(goal_handle, 'TO_PICKUP', kind, msg, dist)

            fb.stage = 'AT_PICKUP'
            fb.distance_remaining = 0.0
            t_d = time.monotonic()
            last_fb = -FEEDBACK_SEC
            while time.monotonic() - t_d < dwell:
                if goal_handle.is_cancel_requested:
                    return self._finish(goal_handle, 'CANCELED', 'AT_PICKUP',
                                        'dibatalkan oleh klien saat di pickup', dist)
                if self._stopping.is_set():
                    return self._finish(
                        goal_handle, 'FAILED', 'AT_PICKUP',
                        'delivery_manager berhenti saat di pickup', dist)
                now = time.monotonic()
                if now - last_fb >= FEEDBACK_SEC:
                    last_fb = now
                    fb.elapsed_sec = float(now - t0)
                    goal_handle.publish_feedback(fb)
                    self.get_logger().info(
                        f'AT_PICKUP: jeda {now - t_d:.1f}/{dwell:.1f} s')
                time.sleep(POLL_SEC)

            kind, msg, dist = self._run_leg(
                goal_handle, fb, 'TO_DROPOFF', pts['dropoff'], timeout, t0)
            if kind != 'OK':
                return self._leg_end(goal_handle, 'TO_DROPOFF', kind, msg, dist)
            return self._finish(
                goal_handle, 'SUCCEEDED', '',
                f'perjalanan {goal.pickup} -> {goal.dropoff} selesai', dist)
        except Exception as exc:  # jangan sampai exception mematikan node
            self.get_logger().error(f'error internal: {type(exc).__name__}: {exc}')
            try:
                goal_handle.abort()
            except Exception:
                pass
            return DeliveryTask.Result(
                success=False, outcome='FAILED', failed_stage='',
                message=f'error internal: {exc}', final_distance=-1.0)
        finally:
            with self._lock:
                self._busy = False


def main(args=None):
    rclpy.init(args=args, signal_handler_options=SignalHandlerOptions.NO)
    node = DeliveryManager()
    executor = MultiThreadedExecutor(num_threads=4)
    executor.add_node(node)
    stop = threading.Event()

    def on_signal(signum, _frame):
        node.get_logger().info(
            f'sinyal {signal.Signals(signum).name} diterima, berhenti')
        stop.set()

    signal.signal(signal.SIGINT, on_signal)
    signal.signal(signal.SIGTERM, on_signal)

    def spin():
        try:
            executor.spin()
        except Exception as exc:
            if not stop.is_set():
                node.get_logger().error(f'executor berhenti: {type(exc).__name__}: {exc}')
            stop.set()

    spin_thread = threading.Thread(target=spin, daemon=True)
    spin_thread.start()
    try:
        while not stop.wait(0.2):
            pass
    finally:
        node.begin_stop()
        t_wait = time.monotonic()
        while node.is_busy() and time.monotonic() - t_wait < 20.0:
            time.sleep(0.1)
        if node.is_busy():
            node.get_logger().error(
                'shutdown: pengantaran aktif belum berhenti setelah 20 s; '
                'robot mungkin masih bergerak')
        else:
            node.get_logger().info(
                f'shutdown: tidak ada pengantaran aktif ({time.monotonic() - t_wait:.2f} s)')
        t0 = time.monotonic()
        node.get_logger().info('shutdown: menghentikan executor')
        try:
            executor.shutdown(timeout_sec=3.0)
        except TypeError:
            executor.shutdown()
        spin_thread.join(timeout=3.0)
        node.get_logger().info(
            f'shutdown: executor berhenti ({time.monotonic() - t0:.2f} s)')
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
