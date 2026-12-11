"""Rekam pose robot (frame map) sebagai stasiun bernama di stations.yaml."""
import argparse
import math
import os
import re
import sys
import time

import rclpy
import yaml
from nav_msgs.msg import OccupancyGrid
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from rclpy.time import Time
from tf2_ros import Buffer, TransformListener

DEFAULT_FILE = '~/autonomous_robot_ws/src/robot_task_manager/config/stations.yaml'
NAME_RE = re.compile(r'^[a-z][a-z0-9_]{0,31}$')
MIN_SEARCH_RADIUS_M = 1.5


def yaw_of(q):
    return math.atan2(2.0 * (q.w * q.z + q.x * q.y),
                      1.0 - 2.0 * (q.y * q.y + q.z * q.z))


class Reader(Node):
    def __init__(self):
        super().__init__(
            'station_record',
            parameter_overrides=[
                Parameter('use_sim_time', Parameter.Type.BOOL, True)])
        self.buf = Buffer()
        self.tfl = TransformListener(self.buf, self)
        self.map = None
        qos = QoSProfile(
            depth=1, reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.create_subscription(OccupancyGrid, '/map', self._on_map, qos)

    def _on_map(self, msg):
        self.map = msg

    def pose(self):
        tf = self.buf.lookup_transform('map', 'base_footprint', Time())
        t = tf.transform.translation
        age = (self.get_clock().now()
               - Time.from_msg(tf.header.stamp)).nanoseconds / 1e9
        return t.x, t.y, yaw_of(tf.transform.rotation), age


def cell_value(m, x, y):
    """Nilai sel di (x, y), atau None bila di luar peta. Asumsi origin tidak diputar."""
    info = m.info
    col = int(math.floor((x - info.origin.position.x) / info.resolution))
    row = int(math.floor((y - info.origin.position.y) / info.resolution))
    if not (0 <= col < info.width and 0 <= row < info.height):
        return None
    return m.data[row * info.width + col]


def clearance(m, x, y, radius):
    """(jarak, nilai) ke sel non-bebas (nilai != 0) terdekat dalam radius, atau None."""
    info = m.info
    res = info.resolution
    ox, oy = info.origin.position.x, info.origin.position.y
    cc = int((x - ox) / res)
    rr = int((y - oy) / res)
    n = int(radius / res) + 1
    best = None
    for r in range(max(0, rr - n), min(info.height, rr + n + 1)):
        base = r * info.width
        for c in range(max(0, cc - n), min(info.width, cc + n + 1)):
            v = m.data[base + c]
            if v != 0:
                d = math.hypot(ox + (c + 0.5) * res - x, oy + (r + 0.5) * res - y)
                if d <= radius and (best is None or d < best[0]):
                    best = (d, v)
    return best


def load(path):
    if not os.path.exists(path):
        return {}
    with open(path) as f:
        data = yaml.safe_load(f) or {}
    st = data.get('stations', {}) if isinstance(data, dict) else {}
    return st if isinstance(st, dict) else {}


def save(path, stations):
    os.makedirs(os.path.dirname(path), exist_ok=True)
    tmp = path + '.tmp'
    with open(tmp, 'w') as f:
        yaml.safe_dump({'stations': stations}, f, sort_keys=False,
                       default_flow_style=False)
    os.replace(tmp, path)


def main(args=None):
    ap = argparse.ArgumentParser(description='Rekam stasiun (pose di frame map)')
    ap.add_argument('name', nargs='?', help='nama stasiun: huruf kecil, angka, underscore')
    ap.add_argument('--file', default=DEFAULT_FILE)
    ap.add_argument('--list', action='store_true')
    ap.add_argument('--remove', metavar='NAMA')
    ap.add_argument('--check', action='store_true',
                    help='tampilkan pose dan jarak ke rintangan, tanpa menyimpan')
    ap.add_argument('--overwrite', action='store_true')
    ap.add_argument('--min-clearance', type=float, default=0.35)
    ap.add_argument('--ignore-clearance', action='store_true')
    ap.add_argument('--at', nargs=3, type=float, metavar=('X', 'Y', 'YAW'),
                    help='koordinat eksplisit (meter, meter, radian); tanpa membaca TF')
    a = ap.parse_args(args)
    path = os.path.expanduser(a.file)

    if a.list:
        st = load(path)
        print(f'file: {path} ({len(st)} stasiun)')
        for k, v in st.items():
            print(f"  {k}: x={v['x']} y={v['y']} yaw={v['yaw']} rad "
                  f"({math.degrees(v['yaw']):.1f} deg)")
        return 0
    if a.remove:
        st = load(path)
        if a.remove not in st:
            print(f'GAGAL: stasiun "{a.remove}" tidak ada di {path}')
            return 9
        del st[a.remove]
        save(path, st)
        print(f'OK | stasiun "{a.remove}" dihapus')
        return 0
    if a.at is not None and not all(math.isfinite(v) for v in a.at):
        print('GAGAL: nilai --at tidak valid (harus angka berhingga)')
        return 8
    if not a.check and not (a.name and NAME_RE.match(a.name)):
        print('GAGAL: nama tidak valid (huruf kecil, angka, underscore; diawali huruf; '
              'maks 32 karakter)')
        return 8
    if not a.check and not a.overwrite and a.name in load(path):
        print(f'GAGAL: stasiun "{a.name}" sudah ada (pakai --overwrite untuk menimpa)')
        return 7

    rclpy.init()
    node = Reader()
    try:
        need_tf = a.at is None
        pose = None
        t0 = time.monotonic()
        while time.monotonic() - t0 < 8.0 and ((need_tf and pose is None) or node.map is None):
            rclpy.spin_once(node, timeout_sec=0.1)
            if need_tf:
                try:
                    pose = node.pose()
                except Exception:
                    pass
        if not need_tf:
            pose = (a.at[0], a.at[1], a.at[2], 0.0)
        if pose is None:
            print('GAGAL: TF map->base_footprint tidak tersedia (lokalisasi hidup? initial pose?)')
            return 2
        if node.map is None:
            print('GAGAL: peta /map tidak diterima')
            return 3
        x, y, yaw, age = pose
        if not (-5.0 <= age <= 2.0):
            print(f'GAGAL: TF map->base_footprint basi (umur {age:.2f} s)')
            return 4
        m = node.map
        val = cell_value(m, x, y)
        radius = max(MIN_SEARCH_RADIUS_M, a.min_clearance + 0.5)
        cl = clearance(m, x, y, radius)
        cl_txt = (f'{cl[0]:.2f} m (sel={cl[1]})' if cl else f'>= {radius:.1f} m')
        sumber = 'eksplisit' if a.at is not None else 'TF'
        info = (f'[{sumber}] x={x:.3f} y={y:.3f} yaw={math.degrees(yaw):.1f}deg | sel={val} '
                f'| jarak_ke_sel_non_bebas={cl_txt}')
        if a.check:
            print(f'CHECK | {info}')
            return 0
        if val is None:
            print(f'GAGAL: titik di luar peta | {info}')
            return 5
        if val != 0:
            print(f'GAGAL: sel tidak bebas (nilai {val}; 0=bebas) | {info}')
            return 5
        if not a.ignore_clearance and cl is not None and cl[0] < a.min_clearance:
            print(f'GAGAL: terlalu dekat rintangan (< {a.min_clearance:.2f} m) | {info}')
            return 6
        st = load(path)
        st[a.name] = {'x': round(x, 3), 'y': round(y, 3), 'yaw': round(yaw, 4)}
        save(path, st)
        print(f'OK | stasiun={a.name} | {info} | file={path}')
        return 0
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    sys.exit(main())
