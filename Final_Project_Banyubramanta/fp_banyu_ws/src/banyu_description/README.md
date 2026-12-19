# `banyu_description` — Simulasi Gazebo Harmonic & Arena KKI 2026

Package simulasi Gazebo Harmonic yang berisi model 3D ROV custom mekanik (6 thruster T200 vectored, manipulator 3-DOF + gripper, 2 kamera, plugin C++ 2 lampu Lumen), arena **Kolam KKI 2026** (4 pipa kait oranye kapsul analitik, papan huruf dinding A–D kontras, payload QR), file tuning SITL `config/banyu_ardusub.parm`, `sim_suction_manager.py`, dan `rov_camera_viewer.py`.

## Fitur Utama
- **Model ROV (`urdf/vaquita.xacro` + `urdf/manipulator.xacro`):** bidang dorong 4 thruster horizontal sejajar di `z = 0.000`, apung hampir netral (`+0.08 kgf`), kamera depan `960×720 @ 15 Hz` miring 30° ke bawah, kamera gripper `640×480`, plugin `ArduPilotPlugin` (UDP 9002/9003), dan plugin lampu `liblumen_light_controller.so`.
- **Arena KKI (`urdf/kolam_kki.sdf`, `comp_pipe.sdf`, `wall_label_{A,B,C,D}.sdf`, `payload.sdf`, `backdrop_hitam.sdf`):** collision primitif analitik (0 warning, bebas *chatter*), payload QR menghadap ke atas, dan hitbox pencapitan 3D realistis pada `sim_suction_manager.py`.
- **Viewer Kamera (`scripts/rov_camera_viewer.py`):** tampilan *side-by-side* kamera depan & gripper lengkap dengan FPS, *crosshair*, dan badge hijau **`QR: <teks>`** *live* (auto-hide 1,5 detik) dari package `rov_vision`.

## Cara Menjalankan
```bash
source /opt/ros/jazzy/setup.bash
source ~/C10InternshipBanyubramanta_Akmal-Fatih-Firdaus/Final_Project_Banyubramanta/fp_banyu_ws/install/setup.bash
ros2 launch banyu_description sim.launch.py
```

### Argumen Opsional (`sim.launch.py`)
- `show_camera:=true|false` (default `true`): tampilkan jendela viewer kamera OpenCV.
- `enable_vision:=false|true` (default `false` karena dijalankan oleh `banyu_bringup`; set `true` bila menjalankan Gazebo secara mandiri tanpa `banyu_bringup`).
- `compressed:=true|false` (default `true`).
- `mission:=1|5|autonomous` (default `1`), `target_wall:=A|B|C|D` (default `D`).
