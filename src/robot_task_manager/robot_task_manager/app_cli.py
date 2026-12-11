"""transporter_app: pilih ruang lewat keyboard.

Robot berjalan lewat action /transport_task (satu tujuan) dan /delivery_task
(pickup lalu dropoff). Aplikasi ini hanya klien: task_manager dan delivery_manager
harus sudah berjalan (ros2 launch robot_task_manager autonomy.launch.py).
"""
import argparse
import math
import os
import select
import sys
import threading
import time

import yaml

DEFAULT_STATIONS = '~/autonomous_robot_ws/src/robot_task_manager/config/stations.yaml'
CANCEL_WORDS = ('c', 'batal', 'cancel')
YES_WORDS = ('y', 'ya', 'yes')
BACK_WORDS = ('', 'b', 'back', 'kembali')
QUIT_WORDS = ('q', 'quit', 'exit', 'keluar')
SERVER_WAIT_SEC = 3.0
SEND_TIMEOUT_SEC = 10.0
CANCEL_CONFIRM_SEC = 25.0
FEEDBACK_PERIOD_SEC = 2.0


# ---------------------------------------------------------------- logika murni
def load_stations(path):
    """Kembalikan ([(nama, x, y, yaw), ...], pesan). Daftar kosong bila gagal."""
    path = os.path.expanduser(path)
    try:
        with open(path) as f:
            data = yaml.safe_load(f) or {}
    except FileNotFoundError:
        return [], f'file stasiun tidak ada: {path}'
    except Exception as exc:
        return [], f'file stasiun tidak bisa dibaca ({type(exc).__name__}): {path}'
    st = data.get('stations') if isinstance(data, dict) else None
    if not isinstance(st, dict) or not st:
        return [], f'tidak ada stasiun di {path}'
    out, bad = [], []
    for name, v in st.items():
        try:
            x, y, yaw = float(v['x']), float(v['y']), float(v['yaw'])
            if not all(math.isfinite(t) for t in (x, y, yaw)):
                raise ValueError('tidak berhingga')
            out.append((str(name), x, y, yaw))
        except Exception:
            bad.append(str(name))
    msg = ('stasiun dilewati karena data rusak: ' + ', '.join(bad)) if bad else ''
    if not out:
        return [], msg or f'tidak ada stasiun valid di {path}'
    return out, msg


def resolve_choice(text, stations):
    """Nomor (1..N), nama persis, atau awalan nama yang unik -> (indeks, pesan_error)."""
    t = text.strip().lower()
    if not t:
        return None, 'kosong'
    names = [s[0] for s in stations]
    if t.isascii() and t.isdigit():
        i = int(t)
        if 1 <= i <= len(names):
            return i - 1, ''
        return None, f'nomor {i} tidak ada (pilih 1-{len(names)})'
    exact = [i for i, n in enumerate(names) if n.lower() == t]
    if exact:
        return exact[0], ''
    pref = [i for i, n in enumerate(names) if n.lower().startswith(t)]
    if len(pref) == 1:
        return pref[0], ''
    if len(pref) > 1:
        return None, 'ambigu: ' + ', '.join(names[i] for i in pref)
    return None, f'stasiun "{text.strip()}" tidak ada'


def fmt_dist(v):
    return 'tidak tersedia' if (v is None or v < 0 or math.isnan(v)) else f'{v:.2f} m'


def fb_text_transport(f):
    d = f.distance_remaining
    sisa = '-' if math.isnan(d) else f'{d:.2f} m'
    return f'[{f.state}] sisa {sisa} | {f.elapsed_sec:.0f} s'


def fb_text_delivery(f):
    d = f.distance_remaining
    sisa = '-' if math.isnan(d) else f'{d:.2f} m'
    return f'[{f.stage}] sisa {sisa} | {f.elapsed_sec:.0f} s'


def show_result(res, tujuan, delivery):
    o = res.outcome
    print('')
    if o == 'SUCCEEDED':
        print(f'  SELESAI: {tujuan} (jarak ke tujuan terakhir {fmt_dist(res.final_distance)})')
    elif o == 'CANCELED':
        extra = f' pada tahap {res.failed_stage}' if delivery and res.failed_stage else ''
        print(f'  DIBATALKAN{extra} (jarak ke tujuan terakhir {fmt_dist(res.final_distance)})')
    elif o == 'REJECTED':
        print(f'  DITOLAK: {res.message}')
    else:
        extra = f' pada tahap {res.failed_stage}' if delivery and res.failed_stage else ''
        print(f'  GAGAL{extra}: {res.message}')
    code = '' if delivery else f' nav2_error_code={res.nav2_error_code}'
    print(f'  (outcome={o}{code} final_distance={fmt_dist(res.final_distance)})')


# ---------------------------------------------------------------- input keyboard
class LineReader:
    """Baca baris dari stdin lewat fd (tanpa buffer Python) agar bisa dipoll."""

    def __init__(self, fd=None):
        self.fd = sys.stdin.fileno() if fd is None else fd
        self.buf = b''
        self.eof = False

    def poll_line(self, timeout):
        """Satu baris bila tersedia; None bila belum; EOFError bila stdin tertutup."""
        while True:
            if b'\n' in self.buf:
                line, self.buf = self.buf.split(b'\n', 1)
                return line.decode('utf-8', 'replace').strip()
            if self.eof:
                if self.buf:
                    line, self.buf = self.buf, b''
                    return line.decode('utf-8', 'replace').strip()
                raise EOFError
            r, _, _ = select.select([self.fd], [], [], timeout)
            if not r:
                return None
            data = os.read(self.fd, 4096)
            if data == b'':
                self.eof = True
            else:
                self.buf += data
                if b'\n' not in self.buf:
                    return None


def read_line(reader, prompt):
    sys.stdout.write(prompt)
    sys.stdout.flush()
    while True:
        line = reader.poll_line(0.5)
        if line is not None:
            return line


def confirm(reader, text):
    return read_line(reader, f'{text} [y/N]: ').lower() in YES_WORDS


def pick_station(reader, prompt, stations, exclude=None):
    while True:
        text = read_line(reader, prompt)
        if text.lower() in BACK_WORDS:
            return None
        idx, err = resolve_choice(text, stations)
        if idx is None:
            print(f'  {err}')
            continue
        if exclude is not None and idx == exclude:
            print('  harus berbeda dari pickup')
            continue
        return idx


def print_stations(stations):
    print('Stasiun:')
    for i, (n, x, y, _yaw) in enumerate(stations, 1):
        print(f'  {i:2d}) {n:<10s} x={x:6.2f}  y={y:6.2f}')


# ---------------------------------------------------------------- sisi ROS
class Robot:
    def __init__(self):
        import rclpy
        from rclpy.action import ActionClient
        from rclpy.executors import SingleThreadedExecutor
        from rclpy.node import Node
        from rclpy.signals import SignalHandlerOptions
        from robot_interfaces.action import DeliveryTask, TransportTask
        self.rclpy = rclpy
        self.TT, self.DT = TransportTask, DeliveryTask
        # Sinyal tidak diambil alih rclpy: Ctrl+C jadi KeyboardInterrupt biasa.
        rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
        self.node = Node('transporter_app')
        self.tc = ActionClient(self.node, TransportTask, 'transport_task')
        self.dc = ActionClient(self.node, DeliveryTask, 'delivery_task')
        self.executor = SingleThreadedExecutor()
        self.executor.add_node(self.node)
        self.thread = threading.Thread(target=self._spin, daemon=True)
        self.thread.start()

    def _spin(self):
        try:
            self.executor.spin()
        except Exception:
            pass

    def close(self):
        try:
            try:
                self.executor.shutdown(timeout_sec=2.0)
            except TypeError:
                self.executor.shutdown()
        except Exception:
            pass
        try:
            self.thread.join(timeout=2.0)
        except Exception:
            pass
        try:
            self.node.destroy_node()
        except Exception:
            pass
        try:
            if self.rclpy.ok():
                self.rclpy.shutdown()
        except Exception:
            pass

    @staticmethod
    def _cancel(handle, alasan):
        print(f'  membatalkan tugas ({alasan}) ...', flush=True)
        handle.cancel_goal_async()
        return time.monotonic()

    def run(self, client, goal, fb_text, reader):
        """Kirim goal dan tunggu hasil. Kembalikan (hasil | None, catatan)."""
        t0 = time.monotonic()
        while not client.server_is_ready() and time.monotonic() - t0 < SERVER_WAIT_SEC:
            time.sleep(0.1)
        if not client.server_is_ready():
            return None, ('server belum tersedia (jalankan: '
                          'ros2 launch robot_task_manager autonomy.launch.py)')
        box = {'fb': None}
        send = client.send_goal_async(
            goal, feedback_callback=lambda m: box.__setitem__('fb', m.feedback))
        want_cancel = False
        t1 = time.monotonic()
        while not send.done():
            if time.monotonic() - t1 > SEND_TIMEOUT_SEC:
                send.cancel()
                return None, f'server tidak merespons dalam {SEND_TIMEOUT_SEC:.0f} detik'
            try:
                time.sleep(0.05)
            except KeyboardInterrupt:
                want_cancel = True
        handle = send.result()
        if not handle.accepted:
            return None, 'goal ditolak server (mungkin masih ada tugas aktif)'
        result_future = handle.get_result_async()
        print("  tugas dimulai. Ketik 'c' lalu Enter untuk membatalkan (atau Ctrl+C).",
              flush=True)
        cancel_at = self._cancel(handle, 'Ctrl+C saat mengirim') if want_cancel else None
        stdin_open = True
        last_fb = 0.0
        note = ''
        while not result_future.done():
            try:
                if stdin_open:
                    try:
                        line = reader.poll_line(0.2)
                    except EOFError:
                        stdin_open = False
                        line = None
                        if cancel_at is None:
                            cancel_at = self._cancel(handle, 'input ditutup')
                    if line is not None:
                        if line.lower() in CANCEL_WORDS:
                            if cancel_at is None:
                                cancel_at = self._cancel(handle, 'permintaan pengguna')
                        elif line:
                            print("  ketik 'c' lalu Enter untuk membatalkan", flush=True)
                else:
                    time.sleep(0.2)
            except KeyboardInterrupt:
                if cancel_at is None:
                    cancel_at = self._cancel(handle, 'Ctrl+C')
                elif time.monotonic() - cancel_at > 1.0:
                    # Ctrl+C kedua (di atas 1 detik): berhenti menunggu. Sinyal ganda
                    # dalam 1 detik (mis. diteruskan oleh ros2 run) diabaikan.
                    note = 'menunggu dihentikan pengguna; robot mungkin masih bergerak'
                    break
            now = time.monotonic()
            if cancel_at is not None and now - cancel_at > CANCEL_CONFIRM_SEC:
                note = (f'pembatalan belum dikonfirmasi dalam {CANCEL_CONFIRM_SEC:.0f} detik; '
                        'robot mungkin masih bergerak')
                break
            if box['fb'] is not None and now - last_fb >= FEEDBACK_PERIOD_SEC:
                last_fb = now
                print('  ' + fb_text(box['fb']), flush=True)
        if not result_future.done():
            return None, note
        return result_future.result().result, note


# ---------------------------------------------------------------- alur menu
def do_go(robot, reader, stations, timeout, no_confirm):
    idx = pick_station(reader, 'Tujuan (nomor/nama, Enter=kembali): ', stations)
    if idx is None:
        return
    name, x, y, yaw = stations[idx]
    if not no_confirm and not confirm(
            reader, f'Robot akan bergerak ke {name} (x={x:.2f}, y={y:.2f}). Lanjutkan?'):
        print('  dibatalkan sebelum mulai')
        return
    goal = robot.TT.Goal(x=x, y=y, yaw=yaw, timeout_sec=float(timeout))
    res, note = robot.run(robot.tc, goal, fb_text_transport, reader)
    if res is None:
        print(f'  TIDAK ADA HASIL: {note}')
        return
    show_result(res, f'robot tiba di {name}', False)
    if note:
        print(f'  catatan: {note}')


def do_deliver(robot, reader, stations, timeout, no_confirm):
    ip = pick_station(reader, 'Pickup (nomor/nama, Enter=kembali): ', stations)
    if ip is None:
        return
    idr = pick_station(reader, 'Dropoff (nomor/nama, Enter=kembali): ', stations, exclude=ip)
    if idr is None:
        return
    p, d = stations[ip][0], stations[idr][0]
    if not no_confirm and not confirm(reader, f'Robot akan mengambil di {p} lalu mengantar ke {d}. Lanjutkan?'):
        print('  dibatalkan sebelum mulai')
        return
    goal = robot.DT.Goal(pickup=p, dropoff=d, leg_timeout_sec=float(timeout))
    res, note = robot.run(robot.dc, goal, fb_text_delivery, reader)
    if res is None:
        print(f'  TIDAK ADA HASIL: {note}')
        return
    show_result(res, f'pengantaran {p} -> {d} selesai', True)
    if note:
        print(f'  catatan: {note}')


def print_status(robot):
    # discovery action butuh beberapa detik setelah aplikasi mulai: tunggu sebentar
    t0 = time.monotonic()
    while (time.monotonic() - t0 < 2.0
           and not (robot.tc.server_is_ready() and robot.dc.server_is_ready())):
        time.sleep(0.1)
    print('Status server:')
    print(f'  /transport_task (task_manager)    : {"siap" if robot.tc.server_is_ready() else "TIDAK tersedia"}')
    print(f'  /delivery_task  (delivery_manager): {"siap" if robot.dc.server_is_ready() else "TIDAK tersedia"}')
    print('  (menjalankan keduanya: ros2 launch robot_task_manager autonomy.launch.py)')


def main(args=None):
    ap = argparse.ArgumentParser(description='Pilih ruangan lewat keyboard')
    ap.add_argument('--stations', default=DEFAULT_STATIONS)
    ap.add_argument('--timeout', type=float, default=240.0,
                    help='batas waktu per perjalanan, detik jam dinding (default 240)')
    ap.add_argument('--no-confirm', action='store_true', help='jangan minta konfirmasi sebelum bergerak')
    a = ap.parse_args(args)
    try:
        robot = Robot()
    except ImportError as exc:
        print(f'GAGAL: modul ROS tidak ditemukan ({exc}). Jalankan: '
              'source /opt/ros/lyrical/setup.bash && source ~/autonomous_robot_ws/install/setup.bash')
        return 1
    reader = LineReader()
    code = 0
    try:
        while True:
            stations, msg = load_stations(a.stations)
            print('\n=== Transporter Robot ===')
            if msg:
                print(f'peringatan: {msg}')
            if stations:
                print_stations(stations)
            else:
                print('Belum ada stasiun. Rekam dulu dengan: ros2 run robot_task_manager station_record NAMA --at X Y YAW')
            print('Menu:  [1] Pergi ke satu ruang   [2] Antar (pickup -> dropoff)   '
                  '[s] Status   [r] Muat ulang   [q] Keluar')
            choice = read_line(reader, 'Pilih menu: ').lower()
            if choice in QUIT_WORDS:
                break
            if choice == '1' and stations:
                do_go(robot, reader, stations, a.timeout, a.no_confirm)
            elif choice == '2' and stations:
                do_deliver(robot, reader, stations, a.timeout, a.no_confirm)
            elif choice in ('1', '2'):
                print('  tidak ada stasiun untuk dipilih')
            elif choice == 's':
                print_status(robot)
            elif choice in ('r', ''):
                continue
            else:
                print(f'  menu "{choice}" tidak dikenal')
    except (KeyboardInterrupt, EOFError):
        print('\nkeluar')
    finally:
        robot.close()
    return code


if __name__ == '__main__':
    sys.exit(main())
