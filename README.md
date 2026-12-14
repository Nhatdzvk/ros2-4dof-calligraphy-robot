# Cánh Tay Robot 4-DOF (`AutoCAD 2D` + `Fusion 360 3D` → `STL & URDF` → `RViz2` → `MJCF & MuJoCo`)

Dự án mô hình hóa và mô phỏng cánh tay Cobot 4 bậc tự do (`4R` dáng UR5) theo quy trình chuẩn hóa 2 giai đoạn từ bản vẽ cơ khí:

1. **Giai đoạn 1 (`CAD 2D/3D → STL & URDF → RViz2`):** Xuất 5 file lưới `.STL` gốc tọa độ khâu và file `URDF`, kiểm chứng hệ trục `TF` và chuyển động khớp trên **`ROS 2 Humble` + `RViz2`**.
2. **Giai đoạn 2 (`URDF → MJCF → MuJoCo`):** Chuyển đổi trực tiếp từ `URDF` sang `MJCF` (`assets/mjcf/arm_4dof_calligraphy.xml`), kiểm chứng trùng khớp 100% khối lượng/quán tính/mô-men trọng lực/đỉnh ngòi cọ trên 50 tư thế và mô phỏng tương tác trong **`MuJoCo 3.3+`**.

## Cấu trúc Thư mục

- `assets/cad_2d/` – Bản vẽ kỹ thuật 2D AutoCAD (`.dxf`, `.png`).
- `assets/cad_3d/` – Mô hình lắp ghép 3D Fusion 360 (`.f3d`, `.step`, `.png`).
- `assets/meshes/` – 5 file lưới `.STL` gốc tọa độ khâu (`base_link`, `link1_shoulder`, `link2_upper_arm`, `link3_forearm`, `link4_wrist_brush`).
- `configs/robot_4dof_dh.yaml` – Bảng tham số D-H, giới hạn khớp, khối lượng/quán tính CAD và `SHA-256` của 5 file `.STL`.
- `assets/urdf/arm_4dof_calligraphy.urdf` – Mô hình `URDF` cho `ROS 2 Humble` & `RViz2`.
- `assets/mjcf/arm_4dof_calligraphy.xml` – Mô hình vật lý `MJCF` cho `MuJoCo`.
- `scripts/export_and_verify_urdf.py` – Sinh & kiểm chứng `STL → URDF`.
- `scripts/convert_urdf_to_mjcf.py` – Chuyển đổi `URDF → MJCF` & kiểm chứng chéo 50 tư thế với `MuJoCo`.
- `scripts/open_mujoco_viewer.py` – Khởi chạy `MuJoCo 3D Interactive Viewer` ở tư thế chuẩn `Home`.
- `ros2_ws/src/robo_artist_ros2/` – Gói ROS 2 Humble hiển thị & điều khiển thử khớp trên `RViz2`.

## 1. Giai đoạn 1 – Chạy trên `ROS 2 Humble` + `RViz2`

```bash
python3 scripts/export_and_verify_urdf.py
source /opt/ros/humble/setup.bash
cd ros2_ws && colcon build --packages-select robo_artist_ros2
source install/setup.bash
QT_QPA_PLATFORM=xcb ros2 launch robo_artist_ros2 view_urdf_rviz2.launch.py mode:=gui
```

## 2. Giai đoạn 2 – Chuyển sang `MJCF` & Mở trong `MuJoCo` (`~/mujoco-env`)

```bash
# 1. Chuyển đổi từ URDF sang MJCF và kiểm chứng 50 tư thế vật lý
~/mujoco-env/bin/python scripts/convert_urdf_to_mjcf.py

# 2. Mở trong MuJoCo 3D Viewer (kéo thanh trượt khớp trong mục Control bên phải)
~/mujoco-env/bin/python scripts/open_mujoco_viewer.py

# Hoặc mở chế độ tự động quét mượt 4 khớp trên mặt giấy A4:
~/mujoco-env/bin/python scripts/open_mujoco_viewer.py --demo
```
