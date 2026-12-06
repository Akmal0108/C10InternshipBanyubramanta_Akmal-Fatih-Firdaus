# Controller

Node ROS 2 (Jazzy) menerima input dari joystick.
Membaca `/joy` (package `joy`) dan mengirim `geometry_msgs/Twist` ke `/cmd_vel`.

## Build

```bash
sudo apt install ros-jazzy-joy
cd ~/ros2_ws/src && cp -r /path/ke/controller .
cd ~/ros2_ws
colcon build --packages-select controller
source install/setup.bash
```

## Jalankan

```bash
ros2 launch controller controller.launch.py          # joy driver + joy_controller
ros2 topic echo /cmd_vel                             # verifikasi keluaran
```

Ganti joystick: `ros2 launch controller controller.launch.py device_id:=1`
(daftar perangkat: `ros2 run joy joy_enumerate_devices`).

## Pemetaan kontrol (default)

| Input Xbox            | Output                                   |
|-----------------------|------------------------------------------|
| Stick kiri vertikal   | `linear.x`  surge (maju +)               |
| Stick kiri horizontal | `linear.y`  sway (kiri +)                |
| Stick kanan vertikal  | `linear.z`  depth (naik +, turun -)      |
| Stick kanan horizontal| `angular.z` yaw (putar kiri +)           |
| D-pad atas / bawah    | `angular.y` pitch +/-                    |
| D-pad kanan / kiri    | `angular.x` roll +/-                     |
| START / BACK          | ARM / DISARM  -> topic `/armed`          |
| A / X / Y             | mode MANUAL / STABILIZE / DEPTH_HOLD -> `/control_mode` |
| RB / LB               | speed gain naik / turun (0.1 - 1.0)      |

Keselamatan:
- `/cmd_vel` bernilai nol selama DISARMED.
- Arming ditolak bila stick tidak netral.
- Jika `/joy` berhenti > 0.5 s, keluaran di-nol-kan dan otomatis DISARM.

Semua indeks axes/buttons, skala, deadzone, dan timeout dapat diubah di
`config/joy_controller.yaml`. Layout default mengikuti `game_controller_node`;
jika memakai `joy_node` atau controller lain, cek indeks dengan `ros2 topic echo /joy`.
