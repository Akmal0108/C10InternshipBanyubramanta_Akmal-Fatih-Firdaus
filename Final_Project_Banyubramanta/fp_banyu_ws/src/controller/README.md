# Controller (Joystick PS3)

Node ROS 2 (Jazzy) yang membaca input dari **joystick PS3 (DualShock 3)** melalui driver `game_controller_node` (package `joy`), lalu menerjemahkannya menjadi perintah gerak ROV (`geometry_msgs/Twist` ke `/cmd_vel`), status arming & mode kendali, lampu depan, lengan manipulator 3-DOF, dan gripper.

## Build

```bash
sudo apt install ros-jazzy-joy
cd ~/C10InternshipBanyubramanta_Akmal-Fatih-Firdaus/Final_Project_Banyubramanta/fp_banyu_ws
source /opt/ros/jazzy/setup.bash
colcon build --symlink-install --packages-select controller
source install/setup.bash
```

## Jalankan

```bash
ros2 launch controller controller.launch.py          # joy driver + joy_controller
ros2 topic echo /cmd_vel                             # verifikasi keluaran
```

Ganti perangkat joystick: `ros2 launch controller controller.launch.py device_id:=1`  
(cek daftar perangkat: `ros2 run joy joy_enumerate_devices`).

## Pemetaan Tombol Joystick PS3 (Default — `game_controller_node`)

| Input Joystick PS3 | Indeks `/joy` | Fungsi & Topic Output |
|---|---|---|
| **Analog Kiri (Atas / Bawah)** | `axes[1]` | `linear.x` — Surge (maju `+`, mundur `-`) → `/cmd_vel` |
| **Analog Kiri (Kiri / Kanan)** | `axes[0]` | `linear.y` — Sway (geser kiri `+`, kanan `-`) → `/cmd_vel` |
| **Analog Kanan (Atas / Bawah)** | `axes[3]` | `linear.z` — Heave / Depth (naik `+`, turun `-`) → `/cmd_vel` |
| **Analog Kanan (Kiri / Kanan)** | `axes[2]` | `angular.z` — Yaw (putar kiri/CCW `+`, kanan/CW `-`) → `/cmd_vel` |
| **D-pad Atas** | `buttons[11]` | Panjangkan lengan manipulator (capitan dijaga tetap lurus horizontal) → `/model/vaquita/arm_joint_{1,2}_cmd`, `/model/vaquita/servo_cmd`, `/arm_extension` |
| **D-pad Bawah** | `buttons[12]` | Lipat lengan manipulator → `/model/vaquita/arm_joint_{1,2}_cmd`, `/model/vaquita/servo_cmd`, `/arm_extension` |
| **D-pad Kiri / Kanan** | `buttons[13]` / `buttons[14]` | `angular.x` — Roll kiri (`-`) / kanan (`+`) → `/cmd_vel` |
| **R2** | `axes[5]` | Toggle buka ↔ tutup gripper & aktifkan/lepaskan cengkeraman → `/model/vaquita/gripper_{left,right}_cmd`, `/model/vaquita/suction_{attach,detach}`, `/gripper_open` |
| **R1 / L1** | `buttons[10]` / `buttons[9]` | Naikkan / turunkan *speed gain* (`0.1` – `1.0`, step `0.1`, awal `0.5`) |
| **START** | `buttons[6]` | Toggle **ARM ↔ DISARM** → `/armed` |
| **SELECT** | `buttons[4]` | Toggle kedua lampu depan ROV **ON ↔ OFF** → `/model/vaquita/lights_cmd` |
| **`✕` (Silang / Cross)** | `buttons[0]` | Mode **MANUAL** → `/control_mode` |
| **`□` (Kotak / Square)** | `buttons[2]` | Mode **STABILIZE** → `/control_mode` |
| **`△` (Segitiga / Triangle)** | `buttons[3]` | Mode **DEPTH_HOLD** → `/control_mode` |

## Fitur Keselamatan
- `/cmd_vel` otomatis bernilai nol selama status **DISARMED**.
- Permintaan **ARM** (`START`) ditolak bila semua stick analog belum berada di posisi netral.
- Jika pesan `/joy` terhenti lebih dari `0.5` detik (*timeout*), keluaran langsung di-nol-kan dan ROV otomatis **DISARM**.

## Konfigurasi
Seluruh indeks *axes*/*buttons*, skala, *deadzone*, *timeout*, dan batas sudut manipulator/gripper dapat diubah melalui `config/joy_controller.yaml`.  
Layout default mengikuti standar SDL2 `game_controller_node` untuk joystick PS3; jika menggunakan `joy_node` atau *controller* lain dengan indeks berbeda, periksa indeks tombolnya menggunakan:

```bash
ros2 topic echo /joy
```

## Cara Kerja Program (`src/joy_controller.cpp`)

Node utama `joy_controller` di-build oleh `CMakeLists.txt` dan dijalankan bersama `game_controller_node` lewat `launch/controller.launch.py`.

1. **Inisialisasi Parameter & Komunikasi ROS 2**
   - Membaca seluruh konfigurasi dari `config/joy_controller.yaml` (nama topik, frekuensi publikasi `20 Hz`, `joy_timeout`, `deadzone`, skala per sumbu, batas sudut lengan/gripper, indeks tombol/sumbu, dan rentang *speed gain*).
   - Membuat subscriber ke `/joy` (`sensor_msgs/msg/Joy`), publisher periodik (`/cmd_vel`, joint lengan, dan rahang gripper), publisher *event* (`suction_attach` / `suction_detach`), serta publisher ber-QoS *latched* (`reliable` + `transient_local`) untuk status `armed`, `control_mode`, `lights_cmd`, `arm_extension`, dan `gripper_open` agar node lain langsung sinkron.
2. **Pemrosesan Input Joystick (`joyCallback`)**
   - **Deadzone & Rescale (`shape()`):** input analog di dalam batas `deadzone` (`<= 0.10`) diubah menjadi `0.0`, sedangkan input di atas *deadzone* diskalakan ulang secara mulus dari `0.0` hingga `1.0` agar gerak ROV tidak tersentak.
   - **Pemetaan Gerak 5-DOF:** menghitung `linear.x` (surge), `linear.y` (sway), `linear.z` (depth/heave dengan opsi `invert_depth`), `angular.z` (yaw), serta `angular.x` (roll dari D-pad kiri/kanan), lalu mengalikannya dengan faktor skala dan *speed gain* (`gain_`). Sumbu `angular.y` (pitch) diset `0.0` karena D-pad atas/bawah dialihkan ke kontrol lengan manipulator.
   - **Deteksi Tepi Naik (*Rising Edge*):** tombol `START`, `SELECT`, `✕`/`□`/`△`, dan `L1`/`R1` membandingkan status tombol saat ini dengan `prev_buttons_` sehingga aksi hanya dieksekusi sekali saat tombol baru ditekan (tidak berulang saat ditahan).
   - **Kalibrasi Otomatis & Histeresis Trigger `R2`:** nilai istirahat `R2` dikalibrasi otomatis pada pesan pertama (agar kompatibel dengan `game_controller_node`, `joy_node`, maupun raw `js0`), lalu memakai dua ambang (`gripper_trigger_threshold = 0.50` untuk memicu toggle dan `gripper_trigger_release = 0.20` untuk reset) guna mencegah *double-trigger*.
3. **Loop Publikasi Periodik 20 Hz (`publishCommand`)**
   - **Keamanan & Watchdog Timeout:** mengecek selisih waktu sejak pesan `/joy` terakhir. Jika melebihi `joy_timeout` (`0.5 s`), keluaran `/cmd_vel` di-nol-kan, gerak lengan dihentikan, dan ROV otomatis di-**DISARM**. Selama `DISARMED`, `/cmd_vel` selalu bernilai nol; permintaan **ARM** ditolak bila stick analog belum netral (`sticksNeutral()`).
   - **Kinematika Lengan Manipulator (`publishArmCommands`):** mengubah nilai bukaan lengan `arm_extension_` (`0.0` terlipat penuh s.d. `1.0` memanjang penuh) sesuai input D-pad atas/bawah, kemudian menghitung sudut bahu `q1 = -arm_fold_angle_1 * fold`, sudut siku `q2 = +arm_fold_angle_2 * fold`, dan sudut pergelangan kompensasi `q3 = -(q1 + q2)` sehingga `q1 + q2 + q3 = 0` dan capitan selalu terjaga lurus horizontal ke depan.
   - **Kontrol Gripper (`setGripperOpen` & `publishGripperCommands`):** membuka/menutup kedua rahang secara simetris (`+gripper_open_angle` kiri dan `-gripper_open_angle` kanan saat terbuka; `0.0` saat tertutup) sekaligus mengirim sinyal `suction_attach` saat menutup atau `suction_detach` saat membuka untuk mencapit/melepas payload di simulasi Gazebo.
