# robot_task_manager

Sistem pengatur tugas transporter di atas Nav2 (ROS 2 Lyrical, Gazebo Sim 10.5.0).
Menerima koordinat tujuan, memeriksa status robot, mengirim goal ke Nav2,
memantau hasil, dan menangani pembatalan.

Status: berfungsi di simulasi. Belum diuji di robot fisik.

> Pembatalan lewat perangkat lunak di sini BUKAN emergency stop. Untuk robot fisik,
> penghentian darurat harus independen di jalur hardware (power-enable driver motor),
> tidak bergantung pada ROS, Nav2, atau komputer.

## Isi

- `robot_interfaces` (paket terpisah): action `TransportTask`.
- `robot_task_manager`:
  - node `task_manager` (action server `/transport_task`),
  - klien CLI `task_client`,
  - `launch/task_manager.launch.py`,
  - penjaga urutan start: `wait_for_map_odom` dan `launch/bringup_navigation.launch.py`.

## Build

~~~bash
cd ~/autonomous_robot_ws
colcon build --packages-select robot_interfaces robot_task_manager
source install/setup.bash
~~~

Build ulang setelah mengubah kode (instalasi ini tidak memakai symlink-install).

## Urutan menjalankan (wajib berurutan)

Setiap langkah di terminal terpisah. Di setiap terminal:

~~~bash
source /opt/ros/lyrical/setup.bash
source ~/autonomous_robot_ws/install/setup.bash
~~~

1. Simulasi:
   `ros2 launch robot_gazebo simulation.launch.py`
2. Lokalisasi (map_server + AMCL):
   `ros2 launch robot_bringup localization.launch.py`
3. Initial pose AMCL, lalu pastikan `map -> odom` ada. Perintah ini mengasumsikan
   robot masih di titik spawn (0, 0) menghadap sumbu x positif. Jika tidak, pakai
   posisi sebenarnya.

~~~bash
ros2 topic pub --once -w 1 /initialpose geometry_msgs/msg/PoseWithCovarianceStamped \
'{header: {frame_id: map}, pose: {pose: {position: {x: 0.0, y: 0.0, z: 0.0}, orientation: {x: 0.0, y: 0.0, z: 0.0, w: 1.0}}, covariance: [0.25,0,0,0,0,0, 0,0.25,0,0,0,0, 0,0,0,0,0,0, 0,0,0,0,0,0, 0,0,0,0,0,0, 0,0,0,0,0,0.0685]}}'
ros2 run tf2_ros tf2_echo map odom      # harus menampilkan Translation
~~~

4. Nav2 lewat penjaga urutan (menunggu `map -> odom`, lalu meluncurkan Nav2):
   `ros2 launch robot_task_manager bringup_navigation.launch.py`
   Opsi `wait_timeout:=DETIK` (default 60). Jika `map -> odom` tidak muncul sampai batas
   waktu, Nav2 TIDAK diluncurkan: beri initial pose lalu ulangi. Penjaga tidak mengirim
   initial pose sendiri. Alternatif manual (tanpa penjaga):
   `ros2 launch robot_bringup navigation.launch.py`, hanya setelah langkah 3.
   Setelah sekitar 10 detik, semua node harus `active [3]`:

~~~bash
for n in controller_server planner_server behavior_server velocity_smoother \
  collision_monitor bt_navigator waypoint_follower; do
  echo -n "$n: "; ros2 lifecycle get /$n; done
~~~

5. Task manager:
   `ros2 launch robot_task_manager task_manager.launch.py`
6. Kirim tugas (lihat bagian berikut).

RViz (opsional) harus memakai `use_sim_time=true`. RViz dengan wall time pernah
gagal menampilkan LaserScan dan RobotModel.

## Mengirim tugas: task_client

~~~bash
ros2 run robot_task_manager task_client --x 0.8 --y 0.0 --label maju
ros2 run robot_task_manager task_client --x 0.8 --y 0.8 --yaw 1.5708 --verify-stop
ros2 run robot_task_manager task_client --x 0.8 --y 0.8 --cancel-after 1.5
~~~

Opsi:

- `--x`, `--y` (meter, frame `map`), `--yaw` (radian, default 0)
- `--timeout DETIK` (0 = default server, 120 s)
- `--cancel-after DETIK`: batalkan N detik setelah goal diterima
- `--server-wait DETIK`: batas menunggu server (default 10)
- `--verify-stop`: ukur kecepatan odom setelah tugas selesai
- `--quiet`: tanpa feedback per detik; `--label`: nama pada baris hasil

`Ctrl+C` pada klien membatalkan tugas.

Kode keluar klien: 0 SUCCEEDED, 10 CANCELED, 11 REJECTED, 12 FAILED,
2 server tidak tersedia, 3 server tidak merespons, 4 goal ditolak server
(sedang sibuk atau nilai tidak valid), 130 dibatalkan lewat Ctrl+C.

Hasil tugas dibaca dari field `outcome`, BUKAN dari status action. Tugas yang
ditolak pra-cek tetap berstatus ABORTED di sisi klien.

## Antarmuka (`robot_interfaces/action/TransportTask`)

- Goal: `x`, `y`, `yaw` (radian), `timeout_sec`.
- Result: `success`, `outcome` (`SUCCEEDED`, `FAILED`, `CANCELED`, `REJECTED`),
  `nav2_error_code` (kode mentah dari NavigateToPose), `message`,
  `final_distance` (meter ke goal; -1.0 bila TF tidak tersedia).
- Feedback: `state` (`PRECHECK`, `NAVIGATING`, `CANCELING`), `distance_remaining`,
  `elapsed_sec`, `recoveries`.

## Perilaku

- Satu tugas aktif sekaligus. Goal kedua dan goal dengan nilai NaN/inf ditolak.
- Pra-cek (semua dijalankan, semua alasan gagal dikumpulkan di `message`):
  server `/navigate_to_pose`, lifecycle Nav2 dan lokalisasi (service `is_active`),
  TF `map -> base_footprint` segar, `/scan` segar, odom segar, goal di dalam peta.
  Hasil gagal: `outcome=REJECTED`. Hasil lulus: nilai terukur tiap cek dicatat di log.
- Navigasi: goal dikirim ke `navigate_to_pose`, feedback ke klien tiap 1 detik.
  Hasil Nav2 dipetakan ke `outcome`. Kode error dan `error_msg` Nav2 disimpan apa adanya.
- Timeout: `timeout_sec`, atau parameter `default_timeout_sec`. Saat habis, goal Nav2
  dibatalkan dan hasilnya `FAILED` ("timeout").
- Pembatalan: dari klien action, diteruskan lewat `cancel_goal_async()` pada goal
  handle Nav2. Jika Nav2 tidak mengonfirmasi dalam 5 detik, hasilnya `FAILED` dengan
  peringatan bahwa robot mungkin masih bergerak.
- Shutdown (SIGINT/SIGTERM) saat tugas berjalan: goal Nav2 dibatalkan, hasil `FAILED`
  ("task_manager berhenti; goal Nav2 dibatalkan"). Node menunggu tugas selesai
  maksimal 8 detik. Tidak tertangani: `kill -9` atau crash proses.

Parameter (`task_manager`): `default_timeout_sec` (120.0), `tf_max_age_sec` (2.0),
`sensor_max_age_sec` (1.0), `service_timeout_sec` (2.0).

## Jebakan yang sudah ditemukan

1. Nav2 diluncurkan sebelum `map -> odom` ada: `global_costmap` gagal aktif,
   `lifecycle_manager_navigation` membatalkan seluruh bringup, dan `bt_navigator`
   menolak semua goal ("Action server is inactive. Rejecting the goal"). Nav2 tidak
   mencoba ulang sendiri.
2. Goal dalam radius 0,15 m dari robot (`xy_goal_tolerance`) langsung SUCCEEDED
   tanpa gerak.
3. `ros2 launch` dihentikan dengan `kill -INT` pada proses launch saja: node baru
   berhenti setelah sekitar 5,5 detik (launch mengeskalasi ke SIGTERM). Ctrl+C di
   terminal (sinyal ke seluruh grup proses) berhenti dalam sekitar 0,6 detik.
4. `SUCCEEDED` dinyatakan saat robot masuk toleransi goal, sebelum benar-benar diam
   (kecepatan 0,07 sampai 0,18 m/s saat hasil tiba, diam dalam 0,05 sampai 0,15 detik).
   `final_distance` terukur 0,131 sampai 0,142 m, dekat batas toleransi 0,15 m.
5. Ada peringatan nama node ganda (`/ros_gz_bridge`) di `ros2 node list`. Belum
   diselidiki.
6. Kegagalan penjaga (timeout `map -> odom`) membuat launch keluar dengan kode 0. Jangan
   mengandalkan kode keluar; baca log ("Nav2 TIDAK diluncurkan") atau cek node Nav2.
7. AMCL memajukan stempel `map -> odom` sampai `transform_tolerance` (1,0 s di
   `amcl_params.yaml`), jadi umur yang terukur bisa negatif (teramati -0,98 dan -0,99 s).
   Penjaga menerima umur dari -5,0 s sampai 2,0 s.

## Hasil uji (simulasi)

Terbukti dengan output terminal:

| Uji | Hasil |
|---|---|
| Goal normal 0,8 m (8 percobaan: maju dan kembali) | SUCCEEDED, final_distance 0,131 sampai 0,142 m, odom akhir 0,0000 |
| Goal di luar peta (x=6,1; y=-4,1; x=50) | REJECTED, alasan "di luar peta" dengan batas yang benar. x=50: final_distance 49,886 m |
| Pra-cek pada sistem sehat | 7 cek OK. Umur TF 0,01 s, scan 0,02 sampai 0,10 s, odom kurang dari 0,01 s |
| Cancel saat robot bergerak (1,5 s, 2,5 s, Ctrl+C) | CANCELED, robot diam dalam 0,11 sampai 0,22 s, odom akhir 0,0000 |
| Cancel sangat awal (0,0 s, 0,1 s, 0,25 s) | CANCELED, robot belum bergerak |
| Shutdown saat tugas berjalan (langsung dan lewat launch) | goal Nav2 dibatalkan, FAILED, robot diam, node berhenti dalam 0,8 sampai 0,9 s |
| Shutdown tanpa tugas (Ctrl+C grup launch) | selesai dalam 0,6 s, tanpa traceback |
| Klien tanpa server | gagal dengan pesan jelas, exit 2 |
| Penjaga urutan start, `map -> odom` ada (2 kali) | Nav2 menyala otomatis, tujuh node active dalam 8,9 dan 9,7 s, launch berhenti dalam 0,7 s |
| Penjaga, `map -> odom` tidak ada, `wait_timeout:=8` | timeout 9,9 s, Nav2 tidak diluncurkan, node Nav2 0 |
| Penjaga, lokalisasi dinyalakan tanpa initial pose, lalu initial pose dikirim | Nav2 menunggu (0 node), setelah initial pose tujuh node active, launch berhenti dalam 1,5 s |
| Goal NaN dan goal kedua saat tugas berjalan (versi final) | ditolak server (dari log node); goal pertama tetap SUCCEEDED (0,133 m) |
| Timeout 1,5 s pada goal 1,13 m (versi final) | goal Nav2 dibatalkan, FAILED "timeout 1.5 s", jarak ke goal 0,836 m |
| Pra-cek gagal karena Nav2 dimatikan (versi final) | REJECTED, alasan terkumpul sekaligus (nav2_action dan nav2_lifecycle) |
| Goal normal setelah Nav2 dinyalakan lagi, tanpa restart task_manager | SUCCEEDED, final_distance 0,131 m |
| Cancel tanpa tugas aktif | tidak error (diuji pada versi awal; belum diuji ulang pada versi final) |

Dilaporkan, belum saya verifikasi dengan output mentah: goal lateral, diagonal dengan
rotasi 90 derajat, timeout 1,5 s, dan cancel dari luar (N0 sampai N7), serta
hasil di dokumentasi progres Nav2 (obstacle avoidance berhasil di Gazebo).

## Belum diuji (jangan dianggap lulus)

- Pra-cek gagal karena lokalisasi mati (map_server/AMCL). Yang pernah diuji: goal di luar
  peta dan Nav2 mati.
- Cancel saat rotasi murni, saat Nav2 dalam recovery, dan saat ada rintangan.
- Sinyal berhenti saat pra-cek berjalan atau sebelum Nav2 menjawab goal.
- Obstacle avoidance berulang, recovery, robustness AMCL, dan performa `/scan`.
- Robot fisik.

## Masalah terbuka

- Satu kali goal tidak sampai ke server pada proses yang baru dinyalakan (sebelum
  pra-cek ada). Tidak muncul lagi pada puluhan goal berikutnya. Penyebab belum diketahui.
- Beberapa beam `/scan` bernilai 0.0 (penyebab belum diketahui). `/scan` terukur
  5,8 sampai 8,7 Hz (nominal sekitar 10 Hz).
- `error_code` 208 pada satu goal ABORTED lama tidak tercantum di daftar kode
  NavigateToPose yang terverifikasi di instalasi ini. Asalnya belum diketahui.
- Feedback `distance_remaining` pernah bernilai 0.00 saat robot masih jauh dari
  goal (di skrip uji lama, sumber Nav2 langsung). Pada klien ini, nilai
  NAVIGATING menurun wajar.

## Langkah berikutnya

1. Uji regresi versi final: selesai untuk goal NaN, goal saat sibuk, timeout kecil, dan
   Nav2 mati. Sisa: pra-cek gagal karena lokalisasi mati, dan cancel tanpa tugas aktif
   pada versi final.
2. Selesai: penjaga urutan start (`bringup_navigation.launch.py`, tanpa mengubah
   `navigation.launch.py`). Initial pose otomatis sengaja tidak dibuat (berisiko bila
   robot sudah dipindah dari titik spawn).
3. Stasiun bernama (YAML) dan tugas dua titik ambil-antar.
4. Retry terbatas dan laporan penyebab kegagalan.
5. Obstacle avoidance berulang, recovery, dan clearing costmap.
6. Selidiki masalah terbuka di atas.
7. Pertimbangkan `StoppedGoalChecker` (ada di plugin Nav2 Lyrical) bila robot harus
   diam saat tiba.
8. Emergency stop independen di jalur hardware untuk robot fisik.
