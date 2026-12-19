# `rov_vision` — Computer Vision OpenCV Multi-Kamera

Package ROS 2 independen (tidak bergantung pada Gazebo — siap dipakai di simulasi maupun kamera fisik ROV) untuk deteksi kode QR payload dan objek arena KKI secara ringan di CPU.

## Fitur Utama (`scripts/rov_vision_node.py`)
- **Multi-Kamera Hemat CPU (`4 Hz` bergantian):** memantau `/front_camera/image_raw` (`960×720`) dan `/gripper_camera/image_raw` (`640×480`) secara bergantian (~`7,9 ms`/frame ≈ `3,2%` dari 1 core CPU).
- **Pipeline QR 2-Tahap Murni OpenCV (`QRCodeDetectorAruco`):**
  1. Tahap 1: *full-frame grayscale*.
  2. Tahap 2: segmentasi pelat putih/netral HSV (`S < 95, V > 110`, mengabaikan papan kuning, pipa oranye, & air biru) → CLAHE → *bicubic upscale* → *unsharp mask* / *Otsu*.
- **Output Real-Time (`VOLATILE`):**
  - `/vision/qr_code` (`std_msgs/String`): hanya terbit saat QR aktif terlihat di kamera.
  - `/vision/detections` (`vision_msgs/Detection2DArray`): `qr:<teks>`, `orange_pipe`, `wall_label`.
  - `/vision/debug_image` (`sensor_msgs/Image`): overlay poligon hijau QR & bounding box objek.

## Jalankan Mandiri
```bash
source /opt/ros/jazzy/setup.bash
source ~/C10InternshipBanyubramanta_Akmal-Fatih-Firdaus/Final_Project_Banyubramanta/fp_banyu_ws/install/setup.bash
ros2 launch rov_vision vision.launch.py
```
Visualisasi overlay:
```bash
ros2 run rqt_image_view rqt_image_view /vision/debug_image
```
