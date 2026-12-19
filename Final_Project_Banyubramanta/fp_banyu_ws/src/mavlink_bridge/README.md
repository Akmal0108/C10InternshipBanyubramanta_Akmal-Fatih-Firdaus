# `mavlink_bridge` — Jembatan ROS 2 ↔ MAVROS / ArduSub

Package ROS 2 **`mavlink_bridge`** menjembatani perintah tingkat tinggi (`/cmd_vel`, `/armed`, `/control_mode`, atau *fallback* langsung `/joy`) ke **ArduSub / Pixhawk** melalui **MAVROS** (protokol MAVLink).

## Cara Kerja (`src/mavlink_bridge_node.cpp`)
- Berjalan pada frekuensi **20 Hz** dengan parameter `input_mode` (`auto` | `cmd_vel` | `joy`).
- Mengonversi `geometry_msgs/msg/Twist` (REP-103) ke sinyal PWM ArduSub (`1100–1900 µs`, netral `1500 µs`) pada `/mavros/rc/override`:
  - **CH1**: Pitch (`angular.y`) | **CH2**: Roll (`angular.x`) | **CH3**: Vertical (`linear.z`)
  - **CH4**: Yaw (`angular.z`, invert `+CW`) | **CH5**: Forward (`linear.x`) | **CH6**: Lateral (`linear.y`, invert `+kanan`)
- Meneruskan `/armed` → `/mavros/cmd/arming` dan `/control_mode` → `/mavros/set_mode` (otomatis memetakan `DEPTH_HOLD` → `ALT_HOLD`).
- Melepas RC override (`CHAN_RELEASE`) saat `DISARMED` atau *timeout* input > `0.5 s`.

## Cara Menjalankan
- **Bersama `controller` (disarankan, tanpa menggandakan driver `joy`):**
  ```bash
  source /opt/ros/jazzy/setup.bash
  source ~/C10InternshipBanyubramanta_Akmal-Fatih-Firdaus/Final_Project_Banyubramanta/fp_banyu_ws/install/setup.bash
  ros2 launch mavlink_bridge rov_control.launch.py launch_joy:=false
  ```
- **Mandiri (langsung joystick PS3 → `mavlink_bridge`):**
  ```bash
  ros2 launch mavlink_bridge rov_control.launch.py device_id:=0
  ```
