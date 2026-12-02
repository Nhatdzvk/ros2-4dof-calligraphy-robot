# Cánh Tay Robot 4-DOF Viết Thư Pháp & Vẽ Chân Dung (`robo-artist`)

Dự án môn **Lập trình Robot** thiết kế và điều khiển cánh tay Cobot **4-DOF (`4R` kiểu UR5)** thực hiện hai tác vụ nghệ thuật: **Viết Thư Pháp** (điều biến độ nhấn cọ $\Delta z$ tạo nét thanh – nét đậm 4 pha) và **Vẽ Chân Dung** (trích xuất biên + đánh bóng đa lớp Cross-hatching + tối ưu đường đi TSP/2-Opt).

## Kiến trúc Triển khai 3 Chặng

1. **Chặng 1 – Trên Windows (`AutoCAD 2D` + `Fusion 360 3D` + `Python/uv` + `Blender 5.3`):**
   - Hồ sơ bản vẽ kỹ thuật 2D (`assets/cad_2d/`), mô hình 3D không va chạm (`assets/cad_3d/`) và 5 file lưới `.STL` chuẩn gốc tọa độ khâu (`assets/meshes/`).
   - Lõi toán học Robot 4-DOF (`src/robo_artist/`): Bảng D-H, Động học thuận (FK), Động học nghịch (Giải tích 4R + DLS Jacobian), Hiệu chuẩn mặt phẳng giấy 3 điểm $SE(3)$, Quy hoạch quỹ đạo `250 Hz` & Nội suy `Quintic Hermite`.
   - Kiểm chứng lắp ghép, chóp cọ `.STL` và diễn họa nét mực trực quan trong **Blender 5.3** trước khi đẩy lên GitHub.
2. **Chặng 2 – GitHub Repository:**
   - Đồng bộ mã nguồn chuẩn `Python >= 3.10`, bộ `.STL`, `URDF/MJCF` và các gói quỹ đạo chuẩn `assets/bundles_verified/` (`.npz` + `.json`).
3. **Chặng 3 – Trên Linux Ubuntu 22.04 (`ROS2 Humble` + `MuJoCo` + `RViz2`):**
   - `git clone` repo, cài đặt `pip install -e . --no-deps`, biên dịch `ros2_ws/` bằng `colcon build` và chạy mô phỏng động lực học vòng kín PD + bù trọng trường ở `500 Hz` (`dt_sim = 2 ms`).

## Chạy nhanh trên Windows (với `uv`)

```powershell
uv sync
uv run pytest
uv run python scripts/pre_push_check.py
```

## Tài liệu Kỹ thuật & Hướng dẫn Triển khai trên Ubuntu 22.04

- **Hướng dẫn cài đặt, build & chạy trên Ubuntu 22.04 + ROS 2 Humble + MuJoCo:** [`ros2_ws/src/robo_artist_ros2/README_LINUX_ROS2.md`](ros2_ws/src/robo_artist_ros2/README_LINUX_ROS2.md)
- **Cơ sở Toán học & Thuật toán hệ thống (báo cáo đồ án):** [`docs/MATH_FORMULATION.md`](docs/MATH_FORMULATION.md)
- **Cẩm nang Câu hỏi & Trả lời Bảo vệ Vấn đáp (Viva Q&A):** [`docs/VIVA_QA_GUIDE.md`](docs/VIVA_QA_GUIDE.md)
