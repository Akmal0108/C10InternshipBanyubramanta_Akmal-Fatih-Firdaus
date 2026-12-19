# Final Project Magang Banyubramanta 2026 — Divisi Programming (Crew 10)

Integrasi seluruh materi magang Divisi Programming (**Arsitektur Sistem**, **ROS 2**, **ArduSub SITL & MAVROS**, **Gazebo Harmonic + 3D Assets KKI 2026**, serta **Computer Vision OpenCV**) ke dalam **satu workspace ROS 2 terpadu** (`Final_Project_Banyubramanta/fp_banyu_ws`) sehingga seluruh wahana virtual ROV/AUV dapat di-build dalam satu perintah dan dikendalikan menggunakan joystick PS3.

---

## 1. Identitas Diri

| Field | Keterangan |
|---|---|
| **Nama** | Akmal Fatih Firdaus |
| **NRP / NIM** | 5024261044 |
| **Divisi** | Programming |
| **Angkatan** | Peserta Magang Crew 10 — Tim Riset Banyubramanta |
| **Kelompok** | 3 |

---

## 2. Gambaran Arsitektur & Struktur Workspace

<p align="center">
  <img src="./Final_Project_Banyubramanta/docs/Arsi_task_diagram_flow.png" alt="Diagram Arsitektur Sistem ROV ROS 2" width="760" />
</p>

Penjelasan dokumen arsitektur tersedia di [Final_Project_Banyubramanta/docs/dokumentasi-arsitektur-sistem-rov-ros-2.md](./Final_Project_Banyubramanta/docs/dokumentasi-arsitektur-sistem-rov-ros-2.md).

### Struktur Folder Repository
```text
C10InternshipBanyubramanta_Akmal-Fatih-Firdaus/
├── README.md
├── .gitignore
└── Final_Project_Banyubramanta/
    ├── docs/                                  # Diagram & dokumentasi arsitektur sistem
    └── fp_banyu_ws/                           # Satu workspace ROS 2 terpadu (5 packages)
        └── src/
            ├── banyu_description/             # Simulasi Gazebo Harmonic, ROV custom 3D, arena KKI 2026, param SITL
            ├── controller/                    # Teleop joystick PS3, manipulator, gripper, dan lampu depan
            ├── mavlink_bridge/                # Bridge ROS 2 (/cmd_vel, /armed, /control_mode) <-> MAVROS/ArduSub
            ├── rov_vision/                    # Computer Vision OpenCV (multi-kamera QR ArUco + ROI + pipa/dinding)
            └── banyu_bringup/                 # Launch terpadu seluruh stack ROS 2 dalam 1 terminal
```

### Alur Pipeline Terintegrasi
```text
Joystick PS3 ─► game_controller_node ─► joy_controller ─┬─► /cmd_vel, /armed, /control_mode ─► mavlink_bridge_node ─► MAVROS ◄─► ArduSub SITL
                                                        └─► Manipulator 3-DOF, Gripper, Lampu ──────────────────────────────►       ▲
                                                                                                                                    │ FDM JSON
Kamera Gazebo (Front & Gripper) ─► ros_gz_bridge ─┬─► rov_vision_node (OpenCV QR & Pipe) ─► /vision/qr_code & /vision/debug_image   ▼
                                                  └─► rov_camera_viewer (HUD Side-by-Side + Live Badge QR) ◄──────────────── Gazebo Harmonic (KKI 2026)
```

---

## 3. Dependensi

- **Sistem Operasi & ROS 2:** Ubuntu 24.04 + **ROS 2 Jazzy**
- **Simulator & Flight Controller Virtual:**
  - **Gazebo Harmonic** (`ros-jazzy-ros-gz`, `gz-sim8`)
  - **ArduPilot Gazebo Plugin** (`ardupilot_gazebo` di `~/ardupilot_gazebo/build`)
  - **ArduSub SITL** (`~/ardupilot/Tools/autotest/sim_vehicle.py`)
- **ROS 2 Packages:**
  - `ros-jazzy-joy`, `ros-jazzy-mavros`, `ros-jazzy-mavros-msgs`, `ros-jazzy-mavros-extras`
  - `ros-jazzy-xacro`, `ros-jazzy-robot-state-publisher`
  - `ros-jazzy-image-transport`, `ros-jazzy-image-transport-plugins`
  - `ros-jazzy-vision-msgs`
- **Library Sistem & Python:** `colcon`, `g++` (C++17), `libgz-sim8-dev`, `python3-opencv`, `python3-numpy`

---

## 4. Langkah Instalasi & Build

### A. Instalasi Paket Dependensi
```bash
sudo apt update
sudo apt install -y \
  ros-jazzy-ros-gz \
  ros-jazzy-xacro \
  ros-jazzy-robot-state-publisher \
  ros-jazzy-image-transport \
  ros-jazzy-image-transport-plugins \
  ros-jazzy-joy \
  ros-jazzy-mavros \
  ros-jazzy-mavros-msgs \
  ros-jazzy-mavros-extras \
  ros-jazzy-vision-msgs \
  libgz-sim8-dev \
  rapidjson-dev \
  python3-opencv \
  python3-numpy \
  python3-colcon-common-extensions
```

### B. Build Seluruh Package dalam Satu Perintah (`fp_banyu_ws`)
```bash
source /opt/ros/jazzy/setup.bash
cd ~/C10InternshipBanyubramanta_Akmal-Fatih-Firdaus/Final_Project_Banyubramanta/fp_banyu_ws
colcon build --symlink-install
source install/setup.bash
```

---

## 5. How to Run

### Cara Cepat (Disarankan) — Hanya 4 Terminal via `banyu_bringup`
Jalankan berurutan *(Terminal 1 Gazebo wajib lebih dulu sebelum Terminal 2 SITL)*:

1. **Terminal 1 — Gazebo Harmonic (Kolam KKI, Pipa Oranye, Huruf A–D, Payload QR, ROV, Kamera Viewer):**
   ```bash
   source /opt/ros/jazzy/setup.bash
   source ~/C10InternshipBanyubramanta_Akmal-Fatih-Firdaus/Final_Project_Banyubramanta/fp_banyu_ws/install/setup.bash
   ros2 launch banyu_description sim.launch.py
   ```
2. **Terminal 2 — ArduSub SITL (dengan tuning kolam KKI `banyu_ardusub.parm`):**
   ```bash
   cd ~/ardupilot/ArduSub
   ~/ardupilot/Tools/autotest/sim_vehicle.py -v ArduSub -f vectored --model JSON -L RATBeach \
     --add-param-file=$HOME/C10InternshipBanyubramanta_Akmal-Fatih-Firdaus/Final_Project_Banyubramanta/fp_banyu_ws/src/banyu_description/config/banyu_ardusub.parm \
     --out=127.0.0.1:14550 --out=127.0.0.1:14551
   ```
3. **Terminal 3 — MAVROS:**
   ```bash
   source /opt/ros/jazzy/setup.bash
   ros2 launch mavros apm.launch fcu_url:=udp://127.0.0.1:14551@
   ```
4. **Terminal 4 — Seluruh Stack ROS 2 (`controller` + `mavlink_bridge` + `rov_vision`):**
   ```bash
   source /opt/ros/jazzy/setup.bash
   source ~/C10InternshipBanyubramanta_Akmal-Fatih-Firdaus/Final_Project_Banyubramanta/fp_banyu_ws/install/setup.bash
   ros2 launch banyu_bringup rov_stack.launch.py
   ```

*(Opsional)* Melihat overlay deteksi OpenCV (poligon QR hijau, pipa oranye, papan huruf):
```bash
source /opt/ros/jazzy/setup.bash
ros2 run rqt_image_view rqt_image_view /vision/debug_image
```

### Ringkasan Kontrol Joystick PS3
- `START`: Toggle **ARM ↔ DISARM** *(stick harus netral)* | `SELECT`: Toggle lampu depan ON ↔ OFF
- `✕` / `□` / `△`: Mode `MANUAL` / `STABILIZE` / `DEPTH_HOLD`
- Analog Kiri: Surge & Sway | Analog Kanan: Depth & Yaw | `L1` / `R1`: Turunkan / Naikkan *speed gain*
- D-pad Atas / Bawah: Panjangkan / Lipat lengan manipulator | D-pad Kiri / Kanan: Roll | `R2`: Toggle buka ↔ tutup gripper

### Menjalankan Package Secara Terpisah (Untuk Debugging)
Setelah `source ~/C10InternshipBanyubramanta_Akmal-Fatih-Firdaus/Final_Project_Banyubramanta/fp_banyu_ws/install/setup.bash`:
- `ros2 launch controller controller.launch.py`
- `ros2 launch mavlink_bridge rov_control.launch.py launch_joy:=false`
- `ros2 launch rov_vision vision.launch.py`

---

## 6. Penjelasan Tiap Package di `fp_banyu_ws/src/`

| Package | Peran & Ringkasan | Dokumentasi Detail |
|---|---|---|
| **`banyu_description`** | Simulasi Gazebo Harmonic: ROV custom 3D (6 thruster T200 vectored seimbang, apung hampir netral, kamera depan `960×720` miring 30°, manipulator 3-DOF + gripper hitbox 3D realistis, plugin C++ 2 lampu Lumen), arena KKI 2026 (4 pipa oranye kapsul analitik, huruf dinding A–D kontras, payload QR), viewer kamera ber-HUD QR, dan `banyu_ardusub.parm`. | [banyu_description/README.md](./Final_Project_Banyubramanta/fp_banyu_ws/src/banyu_description/README.md) |
| **`controller`** | Node `joy_controller` (C++) pemetaan joystick PS3 ke `/cmd_vel` (5-DOF), `/armed`, `/control_mode`, lampu, kinematika lengan manipulator 3-DOF, dan gripper + *watchdog safety*. | [controller/README.md](./Final_Project_Banyubramanta/fp_banyu_ws/src/controller/README.md) |
| **`mavlink_bridge`** | Node `mavlink_bridge_node` (C++) mengonversi `/cmd_vel` (atau *fallback* `/joy`) ke `/mavros/rc/override` CH1–CH6 serta mengelola service `/mavros/cmd/arming` & `/mavros/set_mode`. | [mavlink_bridge/README.md](./Final_Project_Banyubramanta/fp_banyu_ws/src/mavlink_bridge/README.md) |
| **`rov_vision`** | Node `rov_vision_node.py` (murni OpenCV 5.1, independen dari Gazebo, ~`7,9 ms`/frame): multi-kamera QR `QRCodeDetectorAruco` + ROI pelat putih HSV (`/vision/qr_code` *real-time* `VOLATILE`), deteksi pipa oranye & papan huruf (`/vision/detections`), serta `/vision/debug_image`. | [rov_vision/README.md](./Final_Project_Banyubramanta/fp_banyu_ws/src/rov_vision/README.md) |
| **`banyu_bringup`** | Launch file terpadu (`rov_stack.launch.py`) untuk menjalankan `controller`, `mavlink_bridge`, dan `rov_vision` sekaligus dalam 1 terminal. | [banyu_bringup/README.md](./Final_Project_Banyubramanta/fp_banyu_ws/src/banyu_bringup/README.md) |
