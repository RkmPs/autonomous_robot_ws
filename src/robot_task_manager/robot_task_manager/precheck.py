"""Pra-cek status robot sebelum tugas dijalankan."""
import time

from nav_msgs.msg import OccupancyGrid, Odometry
from rclpy.qos import (DurabilityPolicy, QoSProfile, ReliabilityPolicy,
                       qos_profile_sensor_data)
from rclpy.time import Time
from sensor_msgs.msg import LaserScan
from std_srvs.srv import Trigger
from tf2_ros import Buffer, TransformListener

NAV_ACTIVE_SRV = '/lifecycle_manager_navigation/is_active'
LOC_ACTIVE_SRV = '/lifecycle_manager_localization/is_active'


class PreCheck:
    """Kumpulkan hasil semua cek: daftar (nama, lulus, detail)."""

    def __init__(self, node, nav_client):
        self._node = node
        self._nav_client = nav_client
        self._scan_t = None
        self._odom_t = None
        self._map = None
        node.declare_parameter('tf_max_age_sec', 2.0)
        node.declare_parameter('sensor_max_age_sec', 1.0)
        node.declare_parameter('service_timeout_sec', 2.0)

        self._tf_buffer = Buffer()
        self._tf_listener = TransformListener(self._tf_buffer, node)
        node.create_subscription(
            LaserScan, '/scan', self._on_scan, qos_profile_sensor_data)
        node.create_subscription(
            Odometry, '/omni_base_controller/odom', self._on_odom,
            qos_profile_sensor_data)
        map_qos = QoSProfile(
            depth=1, reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.TRANSIENT_LOCAL)
        node.create_subscription(OccupancyGrid, '/map', self._on_map, map_qos)
        self._clients = {
            name: node.create_client(Trigger, name)
            for name in (NAV_ACTIVE_SRV, LOC_ACTIVE_SRV)
        }

    def _on_scan(self, _msg):
        self._scan_t = time.monotonic()

    def _on_odom(self, _msg):
        self._odom_t = time.monotonic()

    def _on_map(self, msg):
        self._map = msg

    def robot_xy(self):
        """Posisi robot (x, y) di frame map dari TF terbaru, atau None."""
        try:
            tf = self._tf_buffer.lookup_transform(
                'map', 'base_footprint', Time())
        except Exception:
            return None
        t = tf.transform.translation
        return t.x, t.y

    def _param(self, name):
        return self._node.get_parameter(name).value

    @staticmethod
    def _safe(fn, *args):
        try:
            return fn(*args)
        except Exception as exc:  # satu cek gagal tidak boleh menghentikan yang lain
            return False, f'error: {type(exc).__name__}: {exc}'

    def run(self, x, y):
        checks = [
            ('nav2_action', self._check_nav_action, ()),
            ('nav2_lifecycle', self._check_active, (NAV_ACTIVE_SRV,)),
            ('lokalisasi', self._check_active, (LOC_ACTIVE_SRV,)),
            ('tf_map_base', self._check_tf, ()),
            ('scan', self._check_age, ('scan', 'scan')),
            ('odom', self._check_age, ('odom', 'odom')),
            ('goal_dalam_peta', self._check_goal, (x, y)),
        ]
        return [(name,) + self._safe(fn, *args) for name, fn, args in checks]

    def _check_nav_action(self):
        ready = self._nav_client.server_is_ready()
        return ready, ('server siap' if ready
                       else 'server /navigate_to_pose tidak tersedia')

    def _check_active(self, name):
        client = self._clients[name]
        timeout = self._param('service_timeout_sec')
        if not client.service_is_ready():
            return False, f'service {name} tidak tersedia'
        future = client.call_async(Trigger.Request())
        t0 = time.monotonic()
        while not future.done():
            if time.monotonic() - t0 > timeout:
                future.cancel()
                return False, f'service {name} tidak menjawab dalam {timeout:.1f} s'
            time.sleep(0.02)
        res = future.result()
        if res.success:
            return True, 'active'
        return False, f'tidak aktif ({res.message})'

    def _check_tf(self):
        max_age = self._param('tf_max_age_sec')
        try:
            tf = self._tf_buffer.lookup_transform(
                'map', 'base_footprint', Time())
        except Exception as exc:
            return False, (f'TF map->base_footprint tidak tersedia '
                           f'({type(exc).__name__})')
        stamp = Time.from_msg(tf.header.stamp)
        age = (self._node.get_clock().now() - stamp).nanoseconds / 1e9
        return age <= max_age, f'umur {age:.2f} s (maks {max_age:.1f} s)'

    def _check_age(self, label, which):
        t = self._scan_t if which == 'scan' else self._odom_t
        max_age = self._param('sensor_max_age_sec')
        if t is None:
            return False, f'belum ada pesan {label}'
        age = time.monotonic() - t
        return age <= max_age, f'umur {age:.2f} s (maks {max_age:.1f} s)'

    def _check_goal(self, x, y):
        m = self._map
        if m is None:
            return False, 'peta /map belum diterima'
        info = m.info
        x0, y0 = info.origin.position.x, info.origin.position.y
        res = info.resolution
        x1, y1 = x0 + info.width * res, y0 + info.height * res
        box = f'x[{x0:.2f},{x1:.2f}] y[{y0:.2f},{y1:.2f}]'
        # Catatan: asumsi origin peta tidak diputar (yaw 0), sesuai indoor_map.yaml.
        if not (x0 <= x <= x1 and y0 <= y <= y1):
            return False, f'goal ({x:.2f},{y:.2f}) di luar peta {box}'
        col = min(int((x - x0) / res), info.width - 1)
        row = min(int((y - y0) / res), info.height - 1)
        val = m.data[row * info.width + col]
        return True, (f'dalam peta {box}; sel={val} '
                      f'(0=bebas, 100=terisi, -1=tak diketahui)')
