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

### Giai đoạn 5.5 — Viết chữ theo văn bản nhập

- Agent 3 (Codex) [DONE] dùng `assets/calligraphy/letters.json`, `scripts/calligraphy.py`, `tests/test_calligraphy.py`, hai gói ROS 2, `ROS2_STAGE5.md` và thư mục kết quả đã giao. Giữ giao diện `--word` và action `WriteWord`. Nhận tối đa 24 ký tự Việt, Latin cơ bản và số trên một dòng, kèm khoảng trắng, gạch ngang và nháy đơn. Mẫu viết tay gốc áp dụng cho đúng `Tâm` và `An`. Các cách viết khác giữ nguyên dấu và kiểu chữ đã gõ.
- Đạt 29/29 kiểm thử độc lập và 3/3 kiểm thử ROS 2. Đã kiểm tra tạo quỹ đạo và giải mã cho 196 ký tự đơn. ROS 2 viết “Nhật Nguyễn” trong 17 nét với RMSE XY 0,110 mm. Xem [dữ liệu bổ sung cho Windows](outputs/ros2/Viet_chu_5_5_Windows.zip).

### Giai đoạn 5 — Tích hợp ROS 2 Humble, MuJoCo và RViz2

Phân quyền người dùng duyệt ngày 14/12/2026 thay thế quyền của Agent 1 trong gói ROS 2 cho phạm vi này.

| Thành viên | Trạng thái | File và thư mục được giao |
|---|---|---|
| Agent 3 (Codex) | [DONE] | `ros2_ws/src/robo_artist_ros2/*`, `ros2_ws/src/robo_artist_interfaces/*` gồm toàn bộ thư mục con, các script đã giao cho Codex, `outputs/ros2/*`, `ROS2_STAGE5.md`, `TEAM_SYNC.md` |

- Gửi tên chữ qua action WriteWord, thực thi quỹ đạo qua FollowJointTrajectory, chỉ bridge phát trạng thái khớp đo được. Dùng đồng hồ mô phỏng cho TF, vị trí cọ, lực và đường vẽ. Giữ lại chế độ độc lập và các kiểm thử của giai đoạn trước.
- Ngày 14/12/2026 đã build hai gói, chạy MuJoCo và RViz2, đạt 26/26 kiểm thử độc lập và 3/3 kiểm thử ROS 2. Đã thử tạm dừng, tiếp tục, hủy khi cọ chạm giấy, Home, xóa mực, reset và phát lại rosbag2. RMSE XY đạt 0,162 mm với Tâm và 0,168 mm với An. Cả hai chữ tiếp xúc 100% mẫu viết. Xem [hướng dẫn chạy và dữ liệu nghiệm thu](ROS2_STAGE5.md).

- [DONE] Đã bổ sung bốn ảnh chụp MuJoCo, RViz2, cây TF và rqt_graph vào `outputs/ros2/figures/`. Tài liệu `ROS2_STAGE5.md` có chú thích và ảnh mực hai chữ. Gói `outputs/ros2/Bao_cao_Windows.zip` gồm ảnh, cây TF dạng vector và dữ liệu MATLAB.

### Giai đoạn 4 — Thư pháp tiếng Việt trên giấy A4

| Thành viên | Trạng thái | Phạm vi do người dùng duyệt |
|---|---|---|
| Agent 3 (Codex) | [DONE] | `scripts/calligraphy.py`, `tests/test_calligraphy.py`, `assets/calligraphy/*`, `outputs/calligraphy/*`, các file Codex đã được giao ở giai đoạn 3 và `TEAM_SYNC.md` |

- Mẫu Tâm và An dùng SVG đường tâm, giữ thứ tự và chiều từng nét. Tọa độ trên giấy theo mm, truyền kế hoạch đến bộ điều khiển 4R và mô phỏng tiếp xúc hiện có. Đo quỹ đạo, lực tiếp xúc và xuất ảnh mực từ MuJoCo.
- Dùng [Tâm](assets/calligraphy/tam.svg) và [An](assets/calligraphy/an.svg) làm mẫu cho chữ mới. SVG cần có `viewBox`. Mỗi đường bắt đầu bằng `M` là một nét. Hỗ trợ `M L H V Q C Z` và dạng tương đối viết thường, gộp nhóm `g` không biến đổi. Dùng đường tâm đã xác định thứ tự, chuyển các phép biến đổi về tọa độ trước khi nhập. Trình đọc chưa tách nét từ font, ảnh hoặc đường bao. Căn giữa theo viewBox, giữ tỷ lệ, đảo trục Y để đưa về hệ giấy. Lề mặc định 10 mm.
- Khởi tăng dần độ nhấn, Hành nhấn mạnh hơn khi kéo xuống, Chuyển giảm độ nhấn tại đoạn cong gắt, Thu giảm dần trước khi nhấc cọ. Độ sâu đặt 0,11–0,545 mm. Nét mực được tạo từ điểm tiếp xúc và lực pháp tuyến đo trong MuJoCo. Điều khiển theo Z, chưa có vòng kín lực hoặc hiệu chuẩn cọ thật.
- Đạt 26/26 kiểm thử trong `tests/`. Tâm có 6 nét, vẽ trong 33,060 s, RMSE XY 0,162 mm. An có 4 nét, vẽ trong 21,298 s, RMSE XY 0,168 mm. Cả hai có lực tiếp xúc ở 100% mẫu pha vẽ. CSV bổ sung `stroke_id` và `brush_phase`. Xem [báo cáo nghiệm thu từng nét](outputs/calligraphy/index.html). HTML là bản chụp đợt nghiệm thu, tùy chọn `--output` xuất PNG, CSV và JSON.

```bash
~/mujoco-env/bin/python scripts/calligraphy.py --word Tâm
~/mujoco-env/bin/python scripts/calligraphy.py --word An
~/mujoco-env/bin/python scripts/calligraphy.py --svg assets/calligraphy/tam.svg --headless --output outputs/calligraphy
~/mujoco-env/bin/python -m unittest discover -s tests -v
```

### 3.7 — Nối nét và điều chỉnh vận tốc

| Thành viên | Trạng thái | Phạm vi tiếp tục trong các file đã được giao ở 3.5–3.6 |
|---|---|---|
| Agent 3 (Codex) | [DONE] | `scripts/trajectory.py`, `scripts/geometry_demo.py`, `tests/test_trajectory.py`, `outputs/geometry/continuous.*`, `TEAM_SYNC.md` |

- Giữ đơn vị mm trên giấy, m/rad trong mô phỏng và giao diện `Plan`. Nối các đoạn trong cùng một lần hạ cọ, điều chỉnh vận tốc theo chiều dài cung và độ cong, kiểm chứng trên MuJoCo cùng các hình cũ.
- Dùng `move_to` và `pen_down` một lần, gọi liên tiếp `line_to` hoặc `bezier_to(p1, p2, p3)` rồi `pen_up()`. Điểm đầu của mỗi đoạn là điểm cuối của đoạn trước. Đợi đến lúc nhấc cọ để tính vận tốc trên toàn nét. `bezier(p0, p1, p2, p3)` vẫn dành cho một nét riêng.
- Đoạn thẳng giữ nội suy bậc năm. Đường cong dùng xấp xỉ chiều dài cung, nội suy Hermite và giới hạn vận tốc theo độ cong với hai lượt tính tăng tốc và giảm tốc. Mặc định khi hướng thay đổi đột ngột từ 25° trở lên, vận tốc đặt về 0 ở đỉnh và cọ vẫn hạ. Tham số mô phỏng cho đường cong là 55 mm/s, gia tốc tiếp tuyến 70 mm/s² và gia tốc pháp tuyến 40 mm/s².
- Đạt 21/21 kiểm thử trong `tests/` với 11 bài vẽ MuJoCo. Đường thẳng 100 mm chia 1, 10, 100 và 1.000 đoạn đều mất 3,410 s trong pha vẽ. Bài `continuous` nối ba đoạn Bézier trong 11,146 s, tiếp xúc 100%, RMSE XY 0,205 mm, sai số XY lớn nhất 0,300 mm. Vận tốc XY mô phỏng qua hai điểm nối là 29,62 và 29,26 mm/s.
- Xem [ảnh mực và biểu đồ vận tốc lần nghiệm thu 3.7](outputs/geometry/continuous.html). CSV bổ sung `speed_xy_ref_mm_s` và `speed_xy_actual_mm_s`. Lệnh xuất ghi lại CSV, PNG và JSON. HTML là bản chụp lần nghiệm thu. Kết quả 3.6 bên dưới được giữ để đối chiếu.

```bash
~/mujoco-env/bin/python scripts/geometry_demo.py --shape continuous
~/mujoco-env/bin/python scripts/geometry_demo.py --shape continuous --headless --output outputs/geometry
~/mujoco-env/bin/python -m unittest discover -s tests -v
```

### 3.5 và 3.6 — Phân quyền được người dùng duyệt ngày 14/12/2026

| Thành viên | Trạng thái | File được giao độc quyền |
|---|---|---|
| Agent 3 (Codex) | [DONE] | `scripts/kinematics.py`, `scripts/trajectory.py`, `scripts/geometry_demo.py`, `scripts/brush_demo.py`, `tests/test_kinematics.py`, `tests/test_trajectory.py`, `tests/test_brush_demo.py`, `outputs/geometry/*` và cập nhật `TEAM_SYNC.md` |

- 3.5 dùng hình học và giới hạn góc của MJCF đã đối chiếu với YAML và URDF. Tác vụ gồm x, y, z (m) và phi (rad). Gốc giấy ở góc dưới trái trên mặt giấy, tọa độ giấy theo mm.
- 3.6 sinh quỹ đạo Cartesian theo bước thời gian MuJoCo, kiểm tra giới hạn khớp, chạy qua bộ điều khiển và tiếp xúc trong `Brush`. Xuất CSV đồng bộ theo thời gian mô phỏng. Giữ nguyên các file của Agent 1.
- Kết quả ngày 14/12/2026 gồm 15/15 kiểm thử, đối chiếu FK và Jacobian trên 1.000 tư thế, kiểm tra IK trên 2.623 điểm A4 ở mỗi độ cao 0, +10 và −0,55 mm. Cả 10 bài hình học đều đạt. RMSE XY lớn nhất giữa các bài là 0,184 mm, sai số XY lớn nhất 0,304 mm. Lực tiếp xúc dương ở toàn bộ mẫu thuộc pha `draw`. Vận tốc và gia tốc khớp cực đại đạt 0,930 rad/s và 5,676 rad/s².
- Xem [báo cáo nghiệm thu](outputs/geometry/index.html) và [số liệu tổng hợp](outputs/geometry/all.json). Báo cáo HTML là bản chụp lần chạy ngày 14/12. Lệnh xuất bên dưới tạo lại PNG, CSV và JSON. Cột tọa độ trong CSV theo hệ base (m), sai số theo mm, góc theo radian. Sai số Z có dấu bằng Z thực trừ Z đặt, gồm độ lệch do tiếp xúc mềm.
- Để thêm nét, dùng `Drawing(brush.arm, brush.home, brush.model.opt.timestep)` rồi gọi `move_to(x, y)`, `pen_down(depth_mm)`, `line_to(x, y)`, `pen_up()`. Truyền kết quả `finish()` vào `execute(brush, plan)`. Mỗi hình bắt đầu từ một `Brush()` mới.

```bash
~/mujoco-env/bin/python scripts/geometry_demo.py --shape circle
~/mujoco-env/bin/python scripts/geometry_demo.py --shape all --headless --output outputs/geometry
~/mujoco-env/bin/python -m unittest discover -s tests -v
```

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
