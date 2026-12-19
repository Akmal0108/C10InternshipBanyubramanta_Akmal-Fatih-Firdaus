# Dokumentasi Arsitektur Sistem ROV ROS 2 — Final Project Banyubramanta 2026

<img src="./Arsi_task_diagram_flow.png" alt="Diagram Arsitektur Sistem ROV ROS 2" width="760" />

---

## Legenda Alur Koneksi

Diagram menggunakan tiga kode warna garis untuk membedakan jenis aliran data dan orkestrasi:

* 🔵 **Garis Biru (Kendali & Aktuator / *Downlink*):** Alur perintah kendali gerak (`/cmd_vel`, `/armed`, `/control_mode`, `/mavros/rc/override`, MAVLink) dan perintah aktuator simulasi (manipulator 3-DOF, gripper, lampu Lumen).
* 🔴 **Garis Merah (Sensor, Kamera, Vision & State / *Uplink*):** Alur umpan gambar kamera, hasil deteksi Computer Vision (`/vision/qr_code`, `/vision/detections`, `/vision/debug_image`), dan status FCU (`/mavros/state`).
* 🟢 **Garis Hijau (Orkestrasi Bringup & Simulasi):** Pembungkus package `banyu_bringup`, jalur bridge dua arah Gazebo ↔ ROS 2 (`ros_gz_bridge`), serta komunikasi FDM JSON (`UDP 9002/9003`) antara ArduSub SITL dan `ArduPilotPlugin`.

---

## 1. Operator & Monitor (Kiri Atas)

* **Joystick PS3 (DualShock 3):** Perangkat input kendali operator (USB/Bluetooth) yang dibaca oleh `game_controller_node`.
* **`rqt_image_view`:** Antarmuka monitoring opsional untuk menampilkan overlay Computer Vision (`/vision/debug_image`: poligon hijau QR, bounding box pipa oranye, dan papan huruf dinding).

---

## 2. Mini PC / Laptop — ROS 2 Jazzy Environment (`fp_banyu_ws`)

Seluruh perangkat lunak tingkat tinggi disatukan dalam satu workspace ROS 2 **`Final_Project_Banyubramanta/fp_banyu_ws`** yang terdiri atas **5 package modular**:

### A. Package `controller` (Kendali Joystick PS3)
* **`game_controller_node` (package `joy`):** Membaca hardware joystick PS3 sesuai layout SDL2 dan menerbitkan `/joy` (`sensor_msgs/msg/Joy`).
* **`joy_controller`:**
  * Memetakan stick analog & D-pad kiri/kanan menjadi perintah 5-DOF `/cmd_vel` (`geometry_msgs/msg/Twist`, dengan *deadzone + rescale*, *speed gain* `L1`/`R1`, dan *watchdog timeout* `0.5 s`).
  * Mengirim status `/armed` (`START`), `/control_mode` (`✕` `MANUAL`, `□` `STABILIZE`, `△` `DEPTH_HOLD`), lampu Lumen (`SELECT`), kinematika lipat lengan manipulator 3-DOF (`D-pad Atas/Bawah`, kompensasi otomatis `q3 = -(q1 + q2)`), serta buka/tutup gripper & pencapitan (`R2`).

### B. Package `rov_vision` (Computer Vision OpenCV — Independen dari Gazebo)
* **`rov_vision_node`:**
  * Murni OpenCV 5.1 (tanpa GPU/deep learning, berjalan bergantian antara kamera depan `960×720` dan kamera gripper `640×480` pada `4 Hz`, beban ~`7,9 ms`/frame ≈ `3,2%` dari 1 core CPU).
  * **Deteksi QR 2-Tahap (`QRCodeDetectorAruco`):** Tahap 1 *full-frame grayscale*, Tahap 2 segmentasi pelat putih/netral HSV (`S < 95, V > 110`) → CLAHE → *bicubic upscale* → *unsharp/Otsu*. Menerbitkan `/vision/qr_code` (`std_msgs/msg/String`, QoS `VOLATILE` real-time).
  * **Deteksi Warna HSV:** Mendeteksi pipa kait oranye (`orange_pipe`) dan papan huruf dinding kuning (`wall_label`) ke `/vision/detections` (`vision_msgs/msg/Detection2DArray`), serta visualisasi ber-overlay ke `/vision/debug_image`.

### C. Package `mavlink_bridge` & `MAVROS`
* **`mavlink_bridge_node`:** Menerima `/cmd_vel`, `/armed`, dan `/control_mode` (dilengkapi *fallback* langsung `/joy`), lalu mengonversi `Twist` (REP-103) ke sinyal PWM ArduSub (`1100–1900 µs`, netral `1500 µs`) pada `/mavros/rc/override` (**CH1–CH6**) serta memanggil service `/mavros/cmd/arming` dan `/mavros/set_mode` (`DEPTH_HOLD` → `ALT_HOLD`).
* **`MAVROS Node`:** Antarmuka dua arah MAVLink (UDP `127.0.0.1:14551`) antara ROS 2 dan ArduSub SITL, sekaligus menerbitkan `/mavros/state` (`connected`, `armed`, `mode`) ke `mavlink_bridge_node`.

### D. Package `banyu_description` (Antarmuka Simulasi Gazebo)
* **`ros_gz_bridge`:** Jembatan dua arah ROS 2 ↔ Gazebo Transport untuk kamera depan & gripper, `/clock`, pose ROV & payload, joint manipulator/gripper, lampu Lumen, dan perintah *suction/detachable joint*.
* **`rov_camera_viewer`:** Menampilkan *live feed* kamera depan dan kamera gripper secara berdampingan lengkap dengan FPS, *crosshair*, dan badge hijau **`QR: <teks>`** *live* (auto-hide setelah 1,5 detik jika QR tidak terlihat).
* **`sim_suction_manager`:** Menghitung posisi ruang celah rahang capit (menggunakan pose/orientasi ROV + `/arm_extension`) dan hanya mengizinkan pencapitan (`DetachableJoint`) ketika payload berada di dalam **hitbox 3D realistis** (`dx ∈ [-4.5, +5.5] cm`, `|dy| ≤ 5.0 cm`, `|dz| ≤ 6.5 cm`).

### E. Package `banyu_bringup` (Orkestrasi 1-Terminal)
* **`rov_stack.launch.py`:** Menjalankan seluruh stack aplikasi ROS 2 (`controller`, `mavlink_bridge` dengan `launch_joy:=false`, dan `rov_vision`) dalam satu perintah launch.

---

## 3. Simulation & Virtual Flight Controller Layer (Bawah)

### A. ArduSub SITL (Virtual Pixhawk)
* Menjalankan `sim_vehicle.py -v ArduSub -f vectored --model JSON` dengan file tuning `banyu_description/config/banyu_ardusub.parm` (kecepatan vertikal halus & PID `ALT_HOLD`/`DEPTH_HOLD` khusus kolam dangkal 0,9 m).
* Menerima perintah MAVLink dari MAVROS (UDP `14551`, serta menyediakan port `14550` untuk QGroundControl) dan bertukar data fisika/motor dengan Gazebo melalui protokol **FDM JSON** (UDP `9002`/`9003`).

### B. Gazebo Harmonic (`worlds/world.sdf` — Kolam KKI 2026)
* **ROV Vaquita Custom 3D:** Model CAD mekanik dengan 6 thruster BlueRobotics T200 (*vectored*, sejajar di `z = 0.000` agar datar saat maju/mundur), apung hampir netral (`+0.08 kgf`, `BG = 0.08 m`), IMU 250 Hz, kamera depan `960×720` (miring 30° ke bawah), kamera gripper `640×480`, lengan manipulator 3-DOF + gripper mekanis, dan plugin C++ 2 lampu depan `LumenLightController`.
* **Arena Fisik Kolam KKI (`5 × 5 × 0.9 m`):** *Graded buoyancy* (permukaan air di `Z = 0`), *hydrodynamics* linear + kuadratik, 4 pipa kait oranye terang dengan 7 collision kapsul analitik, 4 papan huruf kontras **A, B, C, D** (`0.75 × 0.75 m`), serta payload akrilik ber-QR (`"A"`) dengan lubang gantung 30 mm di atas `backdrop_hitam`.

---

## Ringkasan Alur Kerja Sistem

1. **Alur Data Naik (🔴):** Kamera depan & gripper dari Gazebo dijembatani oleh `ros_gz_bridge` ke `rov_vision_node` (menghasilkan `/vision/qr_code`, `/vision/detections`, `/vision/debug_image`) dan `rov_camera_viewer`. Secara paralel, data IMU & pose dari Gazebo dikirim ke ArduSub SITL lalu diterbitkan MAVROS sebagai `/mavros/state`.
2. **Alur Data Turun (🔵):** Operator menggerakkan joystick PS3 → `game_controller_node` → `joy_controller` mengirim `/cmd_vel`, `/armed`, `/control_mode` ke `mavlink_bridge_node` (dikonversi ke PWM CH1–CH6 → MAVROS → ArduSub SITL → 6 thruster di Gazebo) sekaligus mengirim perintah manipulator 3-DOF, gripper, dan lampu Lumen ke Gazebo melalui `ros_gz_bridge` dan `sim_suction_manager`.
