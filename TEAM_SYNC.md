# TEAM SYNC – LỘ TRÌNH 2 GIAI ĐOẠN: CAD 2D/3D -> STL & URDF (RVIZ2) -> MJCF (MUJOCO)

> **Giao thức:** `GLOBAL AI TEAM PROTOCOL` (`TEAM_SYNC.md`)
> - **Agent 1 (Gemini / Antigravity):** Tech Lead & Architect
> - **Agent 2 (Claude Code):** Principal Engineer & Critic
> - **Agent 3 (Codex / Kilo / Roo):** QA & Integration Lead

---

# 1. Mục tiêu

Xây dựng chuẩn hóa mô hình cánh tay Cobot 4-DOF (`4R` dáng UR5) từ bản vẽ cơ khí sang hai môi trường mô phỏng theo trình tự:

1. **Giai đoạn 1 (`[DONE]` – Đã nghiệm thu trên `RViz2`):**
   - Từ hồ sơ **AutoCAD 2D** (`assets/cad_2d/`), **Fusion 360 3D** (`assets/cad_3d/`), **5 file `.STL`** (`assets/meshes/`) và bảng thông số `configs/robot_4dof_dh.yaml` -> xuất `assets/urdf/arm_4dof_calligraphy.urdf` và chạy kiểm chứng ổn định trên **`ROS 2 Humble` + `RViz2`**.
2. **Giai đoạn 2 (Hiện tại – Thực thi ngay):**
   - Chuyển đổi trực tiếp và chuẩn hóa từ `assets/urdf/arm_4dof_calligraphy.urdf` sang file **`MJCF`** (`assets/mjcf/arm_4dof_calligraphy.xml`) cho **`MuJoCo 3.3.7`** (`~/mujoco-env`).
   - Tuân thủ chuẩn tài sản vật lý MuJoCo: đơn vị SI (`angle="radian"`), tách rõ lớp hiển thị `class="visual"` (`group="2"`, `density="0" mass="0"`) và lớp va chạm `class="collision"` (`group="3"`, bán trong suốt để bật phím `3` kiểm tra trực quan), đồng bộ 100% khối lượng/tâm khối/tensor quán tính từ `URDF`, tích hợp cơ cấu chấp hành servo vị trí (`<position>`) kèm `<keyframe name="home"/>` và bàn vẽ giấy A4.
   - Kiểm chứng toán học tự động 50 tư thế ngẫu nhiên giữa `URDF` và `MJCF` biên dịch trong MuJoCo (`mass`, `CoM`, `inertia tensor`, vị trí/hướng `brush_tip`, mô-men trọng lực tĩnh `qfrc_bias`), sau đó mở trực tiếp mô hình trong cửa sổ **`MuJoCo 3D Interactive Viewer`**.

---

# 2. Đề xuất kiến trúc & Chia việc sơ bộ

## 2.1. Cấu trúc Thư mục Giai đoạn 1 + Giai đoạn 2

```text
ros2-4dof-calligraphy-robot-main/
├── TEAM_SYNC.md
├── README.md
├── .gitignore
├── configs/
│   └── robot_4dof_dh.yaml                  # Thông số D-H, giới hạn khớp, quán tính CAD & SHA-256 5 file .STL
├── assets/
│   ├── cad_2d/                             # Bản vẽ kỹ thuật 2D AutoCAD (.dxf, .png)
│   ├── cad_3d/                             # Mô hình lắp ghép 3D Fusion 360 (.f3d, .step, .png)
│   ├── meshes/                             # 5 file lưới .STL gốc tọa độ khâu (base_link, link1..link4)
│   ├── urdf/
│   │   └── arm_4dof_calligraphy.urdf       # [Giai đoạn 1] File URDF chuẩn cho ROS 2 & RViz2
│   └── mjcf/
│       └── arm_4dof_calligraphy.xml        # [Giai đoạn 2] File MJCF chuẩn cho MuJoCo 3.3.7
├── scripts/
│   ├── export_and_verify_urdf.py           # [Giai đoạn 1] CAD STL + YAML -> URDF & kiểm chứng FK
│   ├── convert_urdf_to_mjcf.py             # [Giai đoạn 2] URDF -> MJCF & kiểm chứng 50 tư thế trong MuJoCo
│   └── open_mujoco_viewer.py               # [Giai đoạn 2] Mở MJCF ở tư thế Home (kéo slider hoặc --demo)
└── ros2_ws/
    └── src/robo_artist_ros2/               # Gói ROS 2 Humble cho RViz2
```

---

# 3. Phòng tranh biện (Debate)

- **Quyết định từ User:** Sau khi kiểm tra mô hình URDF + STL trên `RViz2` và cài đặt `MuJoCo 3.3.7` tại `/home/nhatnguyen/mujoco-env`, yêu cầu thực hiện bước tiếp theo: **chuyển sang file `MJCF` rồi mở trong `MuJoCo`**.
- **Lưu ý kỹ thuật đã giải quyết trong thiết kế Giai đoạn 2:**
  1. `~/mujoco-env` chỉ cài thuần `mujoco==3.3.7` + `numpy` + `glfw` (không có `PyYAML`), do đó `scripts/convert_urdf_to_mjcf.py` đọc trực tiếp từ `assets/urdf/arm_4dof_calligraphy.urdf` bằng thư viện chuẩn `xml.etree.ElementTree` + `numpy` + `mujoco` để không phát sinh phụ thuộc ngoài.
  2. Dùng `<option timestep="0.002" integrator="implicitfast"/>` kết hợp actuator `<position>` có `inheritrange="1"` và `<key name="home"/>` để khi mở trong `MuJoCo Viewer`, cánh tay giữ vững tư thế chuẩn Cobot `[0°, +45°, -90°, -45°]` chống trọng lực và cho phép người dùng kéo mượt từng thanh trượt khớp trong mục `Control` giống như trên `RViz2`.

---

# 4. Chốt phương án & Phân quyền File (File Ownership)

## 4.1. Bảng Phân quyền File Độc quyền (`@lock`)

| Thành viên | Trạng thái | Danh sách File / Thư mục được phân quyền |
| :--- | :---: | :--- |
| **Agent 1 (Gemini / Antigravity)** | `[DONE]` | **1. Giữ nguyên từ Giai đoạn 1:** `assets/cad_2d/*`, `assets/cad_3d/*`, `assets/meshes/*.stl`, `configs/robot_4dof_dh.yaml`, `assets/urdf/arm_4dof_calligraphy.urdf`, `scripts/export_and_verify_urdf.py`, `ros2_ws/src/robo_artist_ros2/*`<br/>**2. Đã hoàn thiện & nghiệm thu Giai đoạn 2 (`50/50` tư thế khớp URDF vs MJCF: sai số TCP `2.44e-13 mm`, sai số mô-men trọng lực `8.88e-16 N·m`, `ncon=0` ở tư thế Home):** `assets/mjcf/arm_4dof_calligraphy.xml`, `scripts/convert_urdf_to_mjcf.py`, `scripts/open_mujoco_viewer.py`, `README.md` |
| **Agent 2 (Claude Code)** | `[STANDBY]` | Chờ giai đoạn điều khiển nâng cao hoặc `@review`. |
| **Agent 3 (Codex / Kilo / Roo)** | `[DONE]` | Người dùng trực tiếp giao bổ sung `scripts/brush_demo.py` và `tests/test_brush_demo.py` cho ba bài thử chống sệ, tiếp xúc cọ–giấy và mực. Được cập nhật phân quyền và trạng thái trong `TEAM_SYNC.md`. |

### Phạm vi bổ sung do người dùng duyệt

- `scripts/brush_demo.py` đọc MJCF hiện có và STL của Agent 1, bổ sung tiếp xúc và texture trong bộ nhớ. Giữ nguyên file gốc, tư thế Home, khối lượng và các servo vị trí. Đơn vị SI, trục cọ hướng xuống, lấy lực pháp tuyến của đúng cặp đầu cọ và giấy để tạo mực.
- Chạy bằng `~/mujoco-env/bin/python scripts/brush_demo.py` để xem mô phỏng, thêm `--headless` để in kết quả JSON. Kiểm thử độc lập bằng `~/mujoco-env/bin/python -m unittest discover -s tests -p test_brush_demo.py`.
- Đã chạy bằng MuJoCo 3.3.7 ở cả hai chế độ, đạt 6/6 kiểm thử và kiểm chứng lại 50 tư thế URDF–MJCF. Độ sệ Home trong 3 giây là 0,000 mm. Ba nét liên tục có lực trong 100% mẫu đang viết, RMSE XY lần lượt 0,063 / 0,122 / 0,082 mm. Không có va chạm ngoài cặp cọ–giấy. Cửa sổ giữ kết quả đến khi người dùng đóng.
- Bù `qfrc_bias` và vận tốc đặt qua góc lệnh servo để giữ giới hạn mô-men. Mô hình dùng đầu cầu bán kính 1,5 mm với tiếp xúc mềm và đường cong lực–độ rộng minh họa. Chưa hiệu chuẩn với cọ thật. Trình xem gốc và MJCF trên đĩa không thay đổi.

## 4.2. Chuẩn Giao tiếp (Interfaces & Contracts Giai đoạn 2)

1. **`assets/urdf/arm_4dof_calligraphy.urdf` -> `scripts/convert_urdf_to_mjcf.py` -> `assets/mjcf/arm_4dof_calligraphy.xml`:**
   - Chuyển đổi tự động toàn bộ chuỗi `<link>` (`inertial`, `visual`, `collision`, `material`) và `<joint>` (`origin`, `axis`, `limit`) từ `URDF` sang `MJCF`, ánh xạ `package://robo_artist_ros2/meshes/<file>.stl` sang đường dẫn tương đối `../meshes/<file>.stl`.
   - Biến khớp cố định `fixed_tcp` (`brush_tip` tại `+0.11 m`) thành `<site name="brush_tip" pos="0.11 0 0"/>`.
   - Cổng nghiệm thu tự động trong `convert_urdf_to_mjcf.py`: sai số khối lượng `< 1e-8 kg`, tâm khối `< 1e-8 m`, tensor quán tính `< 1e-8 kg·m²`, vị trí TCP `brush_tip` `< 1e-5 m`, mô-men trọng lực tĩnh `qfrc_bias` `< 1e-6 N·m` trên 50 tư thế ngẫu nhiên.
2. **Mở tương tác trên MuJoCo (`scripts/open_mujoco_viewer.py` hoặc `python -m mujoco.viewer`):**
   - Mặc định nạp `assets/mjcf/arm_4dof_calligraphy.xml`, đặt trạng thái ban đầu về `keyframe "home"` (`[0°, +45°, -90°, -45°]`) và mở cửa sổ 3D tương tác (hỗ trợ cờ `--demo` để tự động quét mượt 4 khớp theo quỹ đạo hình số 8 trên mặt giấy A4).
