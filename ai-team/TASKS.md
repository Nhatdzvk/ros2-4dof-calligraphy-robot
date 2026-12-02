# BẢNG PHÂN CÔNG CÔNG VIỆC DỰ ÁN (TASKS)

> **Căn cứ:** Mục `## Phương Án Chốt` (User đã xác nhận **Chốt Phương án A**) trong `ai-team/DEBATE.md` và quy tắc phân quyền tại `ai-team/TEAM_RULES.md`.  
> **Quy trình triển khai 3 chặng:**  
> 1. **Chặng 1 – Trên Windows (`T00` $\to$ `T06`, `T08`):** Thiết kế CAD 2D/3D (đã xong `T00`) $\to$ Xây dựng lõi Toán học 4-DOF, Thư pháp, Chân dung, Quy hoạch `250 Hz` $\to$ Mô phỏng & nghiệm thu trực quan trong **Blender 5.3** + kiểm tra tính khả chuyển (`pre_push_check.py`).  
> 2. **Chặng 2 – GitHub:** Push mã nguồn (`Python >= 3.10`), bộ 5 file `.STL`, `URDF/MJCF`, `bundles_verified/` và khung gói `ros2_ws/` lên GitHub.  
> 3. **Chặng 3 – Trên Linux Ubuntu 22.04 (`T07`):** `git clone` $\to$ Chạy kiểm chứng quán tính/tĩnh học & điều khiển vòng kín `500 Hz` trên **MuJoCo + ROS2 Humble + RViz2**.

---

## 1. Quy tắc Chống Xung đột File & Thứ tự Triển khai (Waves)

- **Nguyên tắc bất khả xâm phạm (`[Antigravity] ∩ [Codex] = ∅` và `T_i ∩ T_j = ∅`):** Mỗi file và thư mục con thuộc quyền ghi của **duy nhất 1 Task và 1 Owner**. (`[Codex]` chỉ đọc `assets/meshes/*.stl` do `[Antigravity]` tạo ở `T00` để lấy `SHA-256`, `bbox_mm` và tham chiếu vào `URDF/MJCF`, tuyệt đối không ghi đè).
- **Thứ tự phụ thuộc theo đợt (Execution Waves):**
  - **Wave 0 (`T00` [Done], `T01`):** `[Antigravity]` khởi tạo dự án `uv` (`Python >= 3.10`), `contracts.py`, `config_loader.py` và `bundle_io.py` (`allow_pickle=False`) để mở khóa toàn bộ interface.
  - **Wave 1 (`T02`, `T03`, `T04` – Chạy song song hoàn toàn trên Windows):** `[Codex]` xây lõi Toán học 4R + Kiểm tra khoảng hở `clearance.py` + Trình sinh/kiểm tra `URDF/MJCF` (`T02`); `[Antigravity]` xây Pipeline Thư pháp (`T03`) và Pipeline Chân dung (`T04`).
  - **Wave 2 (`T05` $\to$ `T06` – Hoàn tất & Nghiệm thu trên Windows + Blender 5.3):** `[Codex]` xây Quy hoạch `250 Hz` + Nội suy `Quintic Hermite` + `TSP/2-Opt` + `VirtualInkCanvas` (`T05`); `[Antigravity]` sinh `bundles_verified/`, xuất đồ thị báo cáo và chạy nghiệm thu mô phỏng trên **Blender 5.3** (`T06`).
  - **Wave 3 (`T08` trước `git push`, `T07` viết sẵn trên repo & nghiệm thu bên Linux):** `[Antigravity]` hoàn thiện tài liệu Toán học / Vấn đáp & cổng kiểm tra `pre_push_check.py` (`T08`); `[Codex]` hoàn thiện `mujoco_runner.py` và gói `ros2_ws/src/robo_artist_ros2/` cho Ubuntu 22.04 ROS2 Humble (`T07`).

```mermaid
flowchart LR
    T00["T00 [Antigravity] (Done)<br/>AutoCAD 2D + Fusion 3D + 5 .STL"] --> T02
    T01["T01 [Antigravity]<br/>Scaffold Py>=3.10, contracts & bundle_io"] --> T02["T02 [Codex]<br/>Robotics 4R, Clearance & URDF/MJCF"]
    T01 --> T03["T03 [Antigravity]<br/>Calligraphy Pipeline"]
    T01 --> T04["T04 [Antigravity]<br/>Portrait Pipeline"]
    T02 --> T05["T05 [Codex]<br/>TSP, 250Hz Planner, Hermite & VirtualInk"]
    T03 --> T06["T06 [Antigravity]<br/>Blender 5.3 Sim, Bundles & Report Plots"]
    T04 --> T06
    T05 --> T06
    T06 --> T08["T08 [Antigravity]<br/>Pre-Push Gate & Viva Docs"]
    T05 --> T07["T07 [Codex]<br/>MuJoCo 500Hz PD & Linux ROS2 Humble"]
    T08 --> T07
```

---

## 2. Bảng Tổng hợp Phân công & Danh sách File Độc quyền

| Mã Task | Wave | Môi trường | Owner | Hạng mục công việc | Danh sách File / Thư mục được phép tạo & sửa (Độc quyền) | Trạng thái |
| :--- | :---: | :---: | :---: | :--- | :--- | :---: |
| **T00** | 0 | Windows | `[Antigravity]` | Thiết kế AutoCAD 2D chuẩn TCVN 7285, Fusion 360 3D dáng Cobot UR5 (`0` va chạm) và xuất 5 file `.STL` chuẩn gốc khâu. | `assets/cad_2d/` *(gồm `.dxf`, `.png`)*, `assets/cad_3d/` *(gồm `.f3d`, `.step`, `.png`)*, `assets/meshes/` *(5 file `.stl`)* | `[x] Done` |
| **T01** | 0 | Windows | `[Antigravity]` | Khởi tạo dự án `uv` (`requires-python = ">=3.10"`), định nghĩa toàn bộ `contracts.py`, `config_loader.py` và `bundle_io.py` (`allow_pickle=False`). | `.python-version`, `pyproject.toml`, `uv.lock`, `.gitignore`, `README.md`, `src/robo_artist/__init__.py`, `src/robo_artist/contracts.py`, `src/robo_artist/config_loader.py`, `src/robo_artist/bundle_io.py`, `tests/__init__.py`, `tests/test_contracts_and_bundle_io.py` | `[x] Done` |
| **T02** | 1 | Windows | `[Codex]` | Lõi toán học 4-DOF `4R` (`a4=0.055m` + `TCP=+0.055m`), hiệu chuẩn giấy 3 điểm, quét khả thi A4, kiểm tra khoảng hở `clearance.py` dọc quỹ đạo, sinh đồng bộ `URDF/MJCF` từ 1 bảng quán tính và kiểm tra đường dẫn phân biệt hoa/thường. | `configs/robot_4dof_dh.yaml`, `configs/paper_workspace.yaml`, `assets/urdf/arm_4dof_calligraphy.urdf`, `assets/mjcf/arm_4dof_calligraphy.xml`, `src/robo_artist/portability.py`, `src/robo_artist/robotics/__init__.py`, `src/robo_artist/robotics/transforms.py`, `src/robo_artist/robotics/dh_model.py`, `src/robo_artist/robotics/jacobian.py`, `src/robo_artist/robotics/ik_solver.py`, `src/robo_artist/robotics/clearance.py`, `tests/test_robotics_and_portability.py` | `[x] Done` |
| **T03** | 1 | Windows | `[Antigravity]` | Pipeline Thư pháp: bộ chữ mẫu `.svg` tách nét chuẩn bút thuận (`t`, `đ`, bộ chữ demo), vẽ tay trực tiếp, fallback Font `.ttf` (`ESTIMATED_TTF`) và mô hình cọ 4 pha $w \leftrightarrow \Delta z$. | `configs/brush_and_pen.yaml`, `assets/calligraphy_svg/` *(toàn bộ file bên trong)*, `assets/fonts/` *(toàn bộ file bên trong)*, `src/robo_artist/calligraphy/__init__.py`, `src/robo_artist/calligraphy/glyph_extractor.py`, `src/robo_artist/calligraphy/brush_physics.py`, `tests/test_calligraphy_pipeline.py` | `[x] Done` |
| **T04** | 1 | Windows | `[Antigravity]` | Pipeline Chân dung: tiền xử lý khuôn mặt (`CLAHE + Bilateral`), tách biên `XDoG/Canny` làm mảnh, đánh bóng đa lớp `Cross-hatching` và dữ liệu ảnh mẫu. | `configs/portrait_pipeline.yaml`, `assets/samples/` *(toàn bộ file bên trong)*, `src/robo_artist/portrait/__init__.py`, `src/robo_artist/portrait/preprocess.py`, `src/robo_artist/portrait/edge_contour.py`, `src/robo_artist/portrait/hatching.py`, `src/robo_artist/portrait/pipeline.py`, `tests/test_portrait_pipeline.py` | `[x] Done` |
| **T05** | 2 | Windows | `[Codex]` | Rút gọn `RDP`, tối ưu `Bidirectional TSP + 2-Opt`, quy hoạch `250 Hz` (giới hạn cong $\kappa(s)$ + kéo giãn thời gian $\dot{q}, \ddot{q}$ + `IKPlanningError`), nội suy `Quintic Hermite` (`250 -> 500 Hz`), `VirtualInkCanvas` và xuất `CSV/G-Code`. | `src/robo_artist/planning/__init__.py`, `src/robo_artist/planning/profiles.py`, `src/robo_artist/planning/stroke_optimizer.py`, `src/robo_artist/planning/trajectory_gen.py`, `src/robo_artist/simulation/__init__.py`, `src/robo_artist/simulation/virtual_canvas.py`, `src/robo_artist/simulation/hardware_export.py`, `tests/test_planning_hermite_and_ink.py` | `[x] Done` |
| **T06** | 2 | Windows (Blender 5.3) | `[Antigravity]` | Sinh `bundles_verified/`, xuất bộ đồ thị báo cáo và tự động hóa mô phỏng **Blender 5.3** (kiểm chứng chóp cọ `argmax_x` trên mesh `link4` khớp `FK`, hiện dần Curve 3D cho Thư pháp & Texture `250 Hz` trên giấy A4 cho Chân dung). | `assets/bundles_verified/` *(toàn bộ file bên trong)*, `src/robo_artist/blender_sim/__init__.py`, `src/robo_artist/blender_sim/rig_builder.py`, `src/robo_artist/blender_sim/animate_and_ink.py`, `src/robo_artist/evaluation/__init__.py`, `src/robo_artist/evaluation/metrics.py`, `src/robo_artist/evaluation/report_plots.py`, `scripts/build_bundles_windows.py`, `scripts/run_blender_sim.py`, `tests/test_blender_and_evaluation.py` | `[x] Done` |
| **T07** | 3 | Win viết / Linux chạy | `[Codex]` | Động cơ vòng kín MuJoCo `500 Hz` (`verify_mjcf_kinematics_and_statics` đối chiếu quán tính & mô-men trọng lực + `MujocoClosedLoopRunner` PD `2 ms`) và trọn bộ gói **ROS2 Humble (`ros2_ws/src/robo_artist_ros2/`)** + `RViz2`. | `src/robo_artist/simulation/mujoco_runner.py`, `tests/test_linux_mujoco_dynamics.py`, `ros2_ws/src/robo_artist_ros2/` *(toàn bộ `package.xml`, `setup.py`, `robo_artist_ros2/*.py`, `launch/*.py`, `rviz/*.rviz`, `README_LINUX_ROS2.md`, `test/*.py`)* | `[~] Implemented (Windows) / Ubuntu acceptance pending` |
| **T08** | 3 | Windows $\to$ GitHub | `[Antigravity]` | Kịch bản kiểm tra cổng `pre_push_check.py` (xác nhận toàn bộ test, khoảng hở quỹ đạo demo, phân biệt chữ hoa/thường & dung lượng Git trước khi `git push`), tài liệu `MATH_FORMULATION.md` & cẩm nang `VIVA_QA_GUIDE.md`. | `scripts/pre_push_check.py`, `tests/test_pre_push_gate.py`, `docs/MATH_FORMULATION.md`, `docs/VIVA_QA_GUIDE.md` | `[x] Done` |

---

## 3. Tiêu chí Nghiệm thu Từng Cổng (Stage Gates)

1. **Cổng 1 – Toán học & Khoảng hở trên Windows (`T01` $\to$ `T05`):**
   - `T_base_flange` (`a_4 = 0.055 m`) và `T_base_tcp` (`+0.055 m`) không cộng đúp; lưới 4 góc A4 đạt 100% nghiệm liên tục ở cả $0^\circ$ và $20^\circ$.
   - `audit_trajectory_clearance` xác nhận `is_collision_free == True` và xuất bảng `min_clearance_mm` trên toàn bộ quỹ đạo demo Thư pháp & Chân dung (kể cả đoạn nhấc bút).
   - `validate_repo_portability` xác nhận `SHA-256` + `bbox_mm` của 5 file `.STL` và đúng chữ hoa/thường mọi đường dẫn cho Linux.
2. **Cổng 2 – Mô phỏng Blender 5.3 trước khi Push GitHub (`T06`, `T08`):**
   - Chạy bằng chính Python nhúng của Blender 5.3 từ thư mục ngoài repo (`allow_pickle=False` khi đọc `.npz`).
   - Đỉnh chóp cọ `argmax_x` trên mesh `link4_wrist_brush.stl` khớp với `forward_kinematics(q)` sai số $< 0.01\text{ mm}$ ở cả phép quay từng khớp cục bộ và tư thế phối hợp $q_1 \neq 0$.
   - Video/cảnh Thư pháp hiện dần bằng **Curve 3D đa spline**; Chân dung (~1.000 nét) hiện dần bằng **Texture tích lũy 250 Hz trên mặt giấy A4** (bắt đúng cả nét chấm ngắn nằm giữa 2 khung hình, không lộ nét chưa vẽ).
3. **Cổng 3 – Sau khi `git clone` sang Ubuntu 22.04 ROS2 Humble (`T07`):**
   - `verify_mjcf_kinematics_and_statics` xác nhận đồng nhất khối lượng, tâm khối, tensor quán tính giữa URDF và MJCF, khớp mô-men giữ tĩnh chống trọng lực `qfrc_bias` trước khi chạy điều khiển PD.
   - `MujocoClosedLoopRunner` nội suy `sample_quintic_hermite` ở `dt_sim = 2 ms` đạt $\text{RMSE} < 0.5\text{ mm}$, phát lại cùng bundle ở `1x` và `10x` cho cùng log bước vật lý và cùng ảnh mực cuối trên ROS2 Humble & RViz2.

## Kết quả kiểm tra T02 và T05 trên Windows

- **Động học.** Với mỗi cấu hình giấy 0° và 20°, toàn bộ 315 vị trí trên lưới A4 (gồm bốn góc) có nghiệm IK nhánh khuỷu trên ở cả ba cao độ −4, 0 và +15 mm. Năm STL khớp SHA-256 và kích thước bao trong YAML. Các tham số quán tính dùng giả định khối đặc đồng nhất 2.700 kg/m³.
- **Mốc TCP cho T06.** STL cổ tay kết thúc bằng mặt tròn bán kính 0,4 mm. Lấy tâm các đỉnh phân biệt trên mặt có X lớn nhất để so với TCP. Một đỉnh vành riêng lẻ lệch tâm 0,4 mm.
- **Pytest.** 16/16 bài thuộc T02 và T05 đạt trong môi trường dự án. Toàn bộ 27/27 bài đạt với Python 3.12 và bộ wheel kiểm thử tạm NumPy 2.2.6, SciPy 1.15.3, OpenCV 4.12.0.88. Trên máy này, Windows chặn DLL của SciPy 1.18.1 trong môi trường khóa khi pytest thu thập bài T03.

Cả hai quỹ đạo dưới đây chạy trên giấy ngang ở 250 Hz, gồm cả pha nhấc và chuyển bút. Khoảng hở là cận dưới bảo thủ cho các cặp vỏ không lắp trực tiếp và cho vỏ với bàn/giấy. Thời điểm ghi trong bảng là đầu khoảng có cận thấp nhất.

| Mẫu | Số nét | Thời gian mô phỏng | Cận dưới khoảng hở | Cặp chi tiết | Thời điểm |
| --- | ---: | ---: | ---: | --- | ---: |
| Thư pháp “Tâm” từ SVG | 9 | 39,516 s | ≥ 9,69 mm | Đế – cánh tay trên | 33,340 s |
| Chân dung `sample_portrait.png`, cấu hình `fast` | 240 | 399,728 s | ≥ 9,75 mm | Vỏ cổ tay – bàn | 387,624 s |

## Kết quả nghiệm thu T06 và T08 trên Windows + Blender 5.3.0

- **Gói quỹ đạo chuẩn & Đồ thị học thuật (`scripts/build_bundles_windows.py`):** Sinh `assets/bundles_verified/calligraphy_tam.{npz,json}` (`IoU = 0.929`, `min_clearance = 9.694 mm`) và `portrait_demo.{npz,json}` (`TSP + 2-Opt` giảm `90.72%` quãng đường chạy không, `min_clearance = 9.753 mm`), kèm `20` biểu đồ `.png`/`.pdf` trong `outputs/report_figures/`.
- **Kiểm chứng Cổng 2 trên Blender 5.3.0 (`D:\blender.exe`, chạy từ CWD ngoài repo):**
  - Không rò rỉ module ngoài (`leaked_external_modules = []`), nạp `.npz` bằng `allow_pickle=False`.
  - Tâm mặt đỉnh chóp cọ `argmax_x` trên `link4_wrist_brush.stl` qua `evaluated_get(depsgraph)` khớp `forward_kinematics(q)` trên 50 tư thế khớp ($q_1 \neq 0$) với sai số cực đại **`0.0000755 mm`** (`< 0.01 mm`).
  - `progressive_curve` (Thư pháp `"Tâm"`, 9 nét, `4,791` mẫu): dựng trong `0.030 s`, `0` đỉnh lộ trước ở frame 1 $\to$ `38,328` đỉnh ở frame cuối.
  - `progressive_texture` (Chân dung `240` nét & benchmark `1,200` nét): dựng `1,200` nét trong `0.090 s` với `4` đỉnh mặt giấy A4, bắt chính xác nét chấm ngắn nằm trọn giữa 2 khung hình `60 FPS` và không nối vệt khi nhấc bút.
- **Cổng Pre-Push & Pytest (`scripts/pre_push_check.py`):** `passed = true` (`0` lỗi AST Python 3.10, `0` lỗi phân biệt hoa/thường đường dẫn, `0` file rác `.blend`/`.mp4`); toàn bộ **`32/32` bài kiểm thử `pytest` đạt 100%**.

## T07 – kết quả trên Windows và phần nghiệm thu trên Ubuntu

Đã triển khai bộ điều khiển MuJoCo 500 Hz, hai node ROS 2, TF, log từng bước, cấu hình RViz2 và bài kiểm thử launch qua DDS. Colcon đã build và cài thành công gói trên Windows. Đã kiểm tra hai executable và tài nguyên đã cài, gồm năm mesh và hai bundle.

| Bundle | Số mẫu ở 2 ms, kể cả mẫu ban đầu | RMSE TCP | So sánh 1× với 10× |
| --- | ---: | ---: | --- |
| Thư pháp “Tâm” | 19.759 | 0,08674 mm | Trùng SHA-256 log từng bước và ảnh mực gốc |
| Chân dung | 199.865 | 0,19490 mm | Trùng SHA-256 log từng bước và ảnh mực gốc |

Pytest trên Windows đạt 35/35 bài trong môi trường kiểm thử tạm (Python 3.12, NumPy 2.2.6, SciPy 1.15.3, OpenCV 4.12.0.88, MuJoCo 3.3.7). Kiểm tra 51 tư thế với MuJoCo 3.3.7 cho sai số mô-men bù trọng lực cực đại 2,22 × 10⁻¹⁵ N·m và sai số tensor quán tính cực đại 3,22 × 10⁻¹⁰ kg·m². Trong lúc chạy, cẳng tay dùng nhiều bao lồi cắt theo STL, lông cọ có tiếp xúc mềm riêng để tránh va chạm giả của bao lồi nguyên khâu.

Còn chờ chạy bài kiểm thử hai node qua DDS/TF và mở cấu hình RViz2 trên Ubuntu 22.04 với ROS 2 Humble. Máy Windows dùng để kiểm tra chưa có WSL hoặc môi trường Humble. [Hướng dẫn build, launch và nghiệm thu trên Ubuntu](../ros2_ws/src/robo_artist_ros2/README_LINUX_ROS2.md)
