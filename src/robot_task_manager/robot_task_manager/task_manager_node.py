import math
import signal
import threading
import time

import rclpy
from action_msgs.msg import GoalStatus
from nav2_msgs.action import NavigateToPose
from rclpy.action import ActionClient, ActionServer, CancelResponse, GoalResponse
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.signals import SignalHandlerOptions

from robot_interfaces.action import TransportTask
from robot_task_manager.precheck import PreCheck

POLL_SEC = 0.1
FEEDBACK_SEC = 1.0
NAV_RESPONSE_TIMEOUT_SEC = 10.0
CANCEL_CONFIRM_TIMEOUT_SEC = 5.0


class TaskManager(Node):
    """Action server /transport_task: pra-cek, kirim goal ke Nav2, pantau, batalkan."""

    def __init__(self):
        super().__init__(
            'task_manager',
            parameter_overrides=[
                Parameter('use_sim_time', Parameter.Type.BOOL, True)])
        self.declare_parameter('default_timeout_sec', 120.0)
        self._lock = threading.Lock()
        self._busy = False
        self._stopping = threading.Event()
        cb_group = ReentrantCallbackGroup()
        self._nav_client = ActionClient(
            self, NavigateToPose, 'navigate_to_pose', callback_group=cb_group)
        self._precheck = PreCheck(self, self._nav_client)
        self._server = ActionServer(
            self,
            TransportTask,
            'transport_task',
            execute_callback=self._execute,
            goal_callback=self._on_goal,
            cancel_callback=self._on_cancel,
            callback_group=cb_group,
        )
        self.get_logger().info('task_manager siap (pra-cek + navigasi Nav2)')

    # ---------- callback action server ----------
    def _on_goal(self, goal):
        if not all(math.isfinite(v) for v in (goal.x, goal.y, goal.yaw)):
            self.get_logger().warning('goal ditolak: nilai tidak valid')
            return GoalResponse.REJECT
        if self._stopping.is_set():
            self.get_logger().warning('goal ditolak: task_manager sedang berhenti')
            return GoalResponse.REJECT
        with self._lock:
            if self._busy:
                self.get_logger().warning('goal ditolak: masih ada tugas aktif')
                return GoalResponse.REJECT
            self._busy = True
        self.get_logger().info(
            f'goal diterima: x={goal.x:.2f} y={goal.y:.2f} yaw={goal.yaw:.2f} '
            f'timeout={goal.timeout_sec:.1f}')
        return GoalResponse.ACCEPT

    def _on_cancel(self, goal_handle):
        self.get_logger().info('permintaan cancel diterima')
        return CancelResponse.ACCEPT

    def begin_stop(self):
        self.get_logger().info('shutdown: membatalkan tugas aktif (jika ada)')
        self._stopping.set()

    def is_busy(self):
        with self._lock:
            return self._busy

    # ---------- helper hasil ----------
    @staticmethod
    def _result(success, outcome, message):
        return TransportTask.Result(
            success=success, outcome=outcome, nav2_error_code=0,
            message=message, final_distance=0.0)

    def _canceled(self, goal_handle):
        goal_handle.canceled()
        dist = self._final_distance(goal_handle.request)
        self.get_logger().info(
            f'tugas dibatalkan sebelum navigasi (jarak_ke_goal={dist:.3f} m)')
        return TransportTask.Result(
            success=False, outcome='CANCELED', nav2_error_code=0,
            message='dibatalkan oleh klien sebelum navigasi dimulai',
            final_distance=float(dist))

    def _safe_abort(self, goal_handle):
        try:
            goal_handle.abort()
        except Exception as exc:
            self.get_logger().error(f'abort gagal: {type(exc).__name__}: {exc}')

    def _final_distance(self, goal):
        xy = self._precheck.robot_xy()
        if xy is None:
            return -1.0
        return math.hypot(goal.x - xy[0], goal.y - xy[1])

    def _finish(self, goal_handle, outcome, code, message, goal):
        dist = self._final_distance(goal)
        if outcome == 'SUCCEEDED':
            goal_handle.succeed()
        elif outcome == 'CANCELED':
            goal_handle.canceled()
        else:
            goal_handle.abort()
        self.get_logger().info(
            f'tugas selesai: {outcome} nav2_error_code={code} '
            f'jarak_ke_goal={dist:.3f} m | {message}')
        return TransportTask.Result(
            success=(outcome == 'SUCCEEDED'), outcome=outcome,
            nav2_error_code=int(code), message=message,
            final_distance=float(dist))

    # ---------- eksekusi tugas ----------
    def _execute(self, goal_handle):
        try:
            goal = goal_handle.request
            feedback = TransportTask.Feedback()
            feedback.state = 'PRECHECK'
            goal_handle.publish_feedback(feedback)
            if goal_handle.is_cancel_requested:
                return self._canceled(goal_handle)

            results = self._precheck.run(goal.x, goal.y)
            for name, ok, detail in results:
                self.get_logger().info(
                    f'pra-cek [{"OK" if ok else "GAGAL"}] {name}: {detail}')
            if goal_handle.is_cancel_requested:
                return self._canceled(goal_handle)

            failed = [f'{n}: {d}' for n, ok, d in results if not ok]
            if failed:
                return self._finish(
                    goal_handle, 'REJECTED', 0,
                    'pra-cek gagal -> ' + '; '.join(failed), goal)

            if self._stopping.is_set():
                return self._finish(
                    goal_handle, 'FAILED', 0,
                    'task_manager berhenti sebelum navigasi dimulai', goal)
            return self._navigate(goal_handle, goal, feedback)
        except Exception as exc:  # jangan sampai exception mematikan node
            self.get_logger().error(f'error internal: {type(exc).__name__}: {exc}')
            self._safe_abort(goal_handle)
            return self._result(False, 'FAILED', f'error internal: {exc}')
        finally:
            with self._lock:
                self._busy = False

    def _navigate(self, goal_handle, goal, feedback):
        timeout = (goal.timeout_sec if goal.timeout_sec > 0.0
                   else float(self.get_parameter('default_timeout_sec').value))

        nav_goal = NavigateToPose.Goal()
        nav_goal.pose.header.frame_id = 'map'
        nav_goal.pose.header.stamp = self.get_clock().now().to_msg()
        nav_goal.pose.pose.position.x = goal.x
        nav_goal.pose.pose.position.y = goal.y
        nav_goal.pose.pose.orientation.z = math.sin(goal.yaw / 2.0)
        nav_goal.pose.pose.orientation.w = math.cos(goal.yaw / 2.0)

        nav = {'dist': float('nan'), 'rec': 0}

        def on_feedback(msg):
            nav['dist'] = float(msg.feedback.distance_remaining)
            nav['rec'] = int(msg.feedback.number_of_recoveries)

        t0 = time.monotonic()
        send_future = self._nav_client.send_goal_async(
            nav_goal, feedback_callback=on_feedback)
        while not send_future.done():
            if time.monotonic() - t0 > NAV_RESPONSE_TIMEOUT_SEC:
                send_future.cancel()
                return self._finish(
                    goal_handle, 'FAILED', 2,
                    f'Nav2 tidak merespons goal dalam {NAV_RESPONSE_TIMEOUT_SEC:.0f} s',
                    goal)
            time.sleep(POLL_SEC)
        nav_handle = send_future.result()
        if not nav_handle.accepted:
            return self._finish(goal_handle, 'REJECTED', 1, 'Nav2 menolak goal', goal)

        result_future = nav_handle.get_result_async()
        reason = None  # 'cancel' | 'timeout'
        cancel_t = 0.0
        last_fb = -FEEDBACK_SEC
        while not result_future.done():
            now = time.monotonic()
            elapsed = now - t0
            if reason is None:
                if goal_handle.is_cancel_requested:
                    reason = 'cancel'
                elif self._stopping.is_set():
                    reason = 'shutdown'
                elif elapsed > timeout:
                    reason = 'timeout'
                if reason is not None:
                    nav_handle.cancel_goal_async()
                    cancel_t = now
                    self.get_logger().info(
                        f'membatalkan goal Nav2 (alasan: {reason}, t={elapsed:.1f} s)')
            elif now - cancel_t > CANCEL_CONFIRM_TIMEOUT_SEC:
                self.get_logger().error(
                    'Nav2 tidak mengonfirmasi cancel; robot mungkin masih bergerak')
                return self._finish(
                    goal_handle, 'FAILED', 0,
                    f'cancel tidak dikonfirmasi Nav2 dalam '
                    f'{CANCEL_CONFIRM_TIMEOUT_SEC:.0f} s; robot mungkin masih bergerak',
                    goal)
            if elapsed - last_fb >= FEEDBACK_SEC:
                feedback.state = 'CANCELING' if reason else 'NAVIGATING'
                feedback.distance_remaining = nav['dist']
                feedback.elapsed_sec = float(elapsed)
                feedback.recoveries = nav['rec']
                goal_handle.publish_feedback(feedback)
                self.get_logger().info(
                    f'nav: {feedback.state} sisa={nav["dist"]:.3f} m '
                    f't={elapsed:.1f} s recoveries={nav["rec"]}')
                last_fb = elapsed
            time.sleep(POLL_SEC)

        res = result_future.result()
        status = res.status
        code = int(res.result.error_code)
        msg = res.result.error_msg
        self.get_logger().info(
            f'hasil Nav2: status={status} error_code={code} error_msg="{msg}"')
        if status == GoalStatus.STATUS_SUCCEEDED:
            return self._finish(goal_handle, 'SUCCEEDED', code, 'tujuan tercapai', goal)
        if status == GoalStatus.STATUS_CANCELED:
            if reason == 'cancel':
                return self._finish(
                    goal_handle, 'CANCELED', code, 'dibatalkan oleh klien', goal)
            if reason == 'timeout':
                return self._finish(
                    goal_handle, 'FAILED', code, f'timeout {timeout:.1f} s', goal)
            if reason == 'shutdown':
                return self._finish(
                    goal_handle, 'FAILED', code,
                    'task_manager berhenti; goal Nav2 dibatalkan', goal)
            return self._finish(
                goal_handle, 'FAILED', code,
                'Nav2 membatalkan goal tanpa permintaan', goal)
        if status == GoalStatus.STATUS_ABORTED:
            return self._finish(
                goal_handle, 'FAILED', code, f'Nav2 ABORTED: {msg}', goal)
        return self._finish(
            goal_handle, 'FAILED', code, f'status Nav2 tak terduga: {status}', goal)


def main(args=None):
    # Sinyal ditangani sendiri agar shutdown deterministik (juga di bawah ros2 launch).
    rclpy.init(args=args, signal_handler_options=SignalHandlerOptions.NO)
    node = TaskManager()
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
        except Exception as exc:  # shutdown bersamaan dapat melempar error context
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
        while node.is_busy() and time.monotonic() - t_wait < 8.0:
            time.sleep(0.1)
        if node.is_busy():
            node.get_logger().error(
                'shutdown: tugas aktif belum berhenti setelah 8 s; '
                'Nav2 mungkin masih menjalankan goal')
        else:
            node.get_logger().info(
                f'shutdown: tidak ada tugas aktif ({time.monotonic() - t_wait:.2f} s)')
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
