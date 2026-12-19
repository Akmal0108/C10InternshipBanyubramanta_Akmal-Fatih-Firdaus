# `banyu_bringup` — Unified Launch Stack ROS 2

Package bringup untuk menyalakan seluruh stack aplikasi ROS 2 ROV sekaligus dalam **1 terminal**:
- `controller` (`game_controller_node` + `joy_controller` PS3)
- `mavlink_bridge` (`mavlink_bridge_node` dengan `launch_joy:=false`)
- `rov_vision` (`rov_vision_node.py` OpenCV QR + pipa oranye + papan huruf)

## Cara Menjalankan
Jalankan setelah Gazebo (`banyu_description`), ArduSub SITL, dan MAVROS aktif:
```bash
source /opt/ros/jazzy/setup.bash
source ~/C10InternshipBanyubramanta_Akmal-Fatih-Firdaus/Final_Project_Banyubramanta/fp_banyu_ws/install/setup.bash
ros2 launch banyu_bringup rov_stack.launch.py
```

### Argumen Opsional
- `device_id:=0` — indeks perangkat joystick PS3.
- `enable_vision:=true|false` (default `true`).
- `use_sim_time:=true|false` (default `true`).
