# TRANH LUẬN KIẾN TRÚC DỰ ÁN: CÁNH TAY ROBOT 4-DOF VIẾT THƯ PHÁP & VẼ CHÂN DUNG
*(Quy trình xuyên nền tảng: **Windows [CAD 2D/3D + Python Toán học + Blender 5.3]** $\longrightarrow$ **GitHub** $\longrightarrow$ **Linux [ROS2 Humble + MuJoCo]**)*

## Vòng 1 - Antigravity Đề Xuất

### 1. Đánh giá tính hợp lý của Workflow mới & Phân định ranh giới kỹ thuật

Luồng triển khai hai giai đoạn qua GitHub do User định hướng (**Windows thiết kế CAD 2D/3D + tính toán + mô phỏng kiểm chứng trên Blender 5.3 $\to$ Push GitHub $\to$ Linux `git clone` chạy ROS2 Humble + MuJoCo**) là **rất hợp lý và tối ưu cho báo cáo – vấn đáp môn Lập trình Robot**, vì 3 lý do cốt lõi:

1. **Cô lập lỗi sớm ngay trên Windows (Pre-Flight Verification Gate):** Lỗi phổ biến nhất khi đưa mô hình CAD tự thiết kế vào ROS2/MuJoCo là lệch gốc tọa độ `.STL`, ngược chiều trục quay khớp hoặc cọ đâm xuyên mặt bàn. Việc lắp ráp đúng 5 file `.STL` vào **Blender 5.3** và chạy thử quỹ đạo khớp $q(t)$ ngay trên Windows giúp bắt sạch 100% lỗi hình học và động học bằng mắt thường trước khi sang Linux.
2. **Khai thác đúng thế mạnh từng hệ điều hành:**
   - **Windows** mạnh vượt trội về công cụ thiết kế cơ khí & diễn họa 3D trực quan (**AutoCAD 2D, Autodesk Fusion 360, Blender 5.3** — cả 3 đều có kết nối MCP tự động hóa trực tiếp trên máy hiện tại).
   - **Linux (Ubuntu 22.04)** là môi trường bản địa ổn định nhất để chạy hệ thống điều khiển thời gian thực (**ROS2 Humble, `colcon`, RViz2, MuJoCo physics**).
3. **Đầy đủ học liệu cho cả Cuốn Báo Cáo lẫn Buổi Vấn Đáp:** Có bản vẽ cơ khí 2D chuẩn TCVN + mô hình 3D + video render nét bút lông chất lượng cao từ Blender 5.3, đồng thời có hệ thống điều khiển vòng kín PD + trọng trường trên ROS2/MuJoCo bên Linux.

> [!IMPORTANT]
> **Ranh giới kiến trúc bắt buộc giữa Blender 5.3 và MuJoCo (Tránh trùng lặp hoặc hiểu sai vai trò):**
> - **Blender 5.3 (trên Windows)** là **Bộ kiểm chứng Động học, Lắp ghép `.STL` & Diễn họa Nét mực 3D** (*Kinematic & Visual Geometry Gate*): dẫn động khớp trực tiếp từ quỹ đạo đặt $q_{\text{ref}}(t)$ để xác nhận bảng D-H, chiều trục khớp, không tự va chạm và kiểm tra hình dáng nét thanh – nét đậm.
> - **MuJoCo + ROS2 Humble (trên Linux)** là **Bộ kiểm chứng Động lực học & Điều khiển Robot** (*Closed-Loop Dynamics & Middleware Gate*): giải phương trình vi phân lực/mô-men $\tau = K_p(q_{\text{ref}} - q) + K_d(\dot{q}_{\text{ref}} - \dot{q}) + g(q)$ ở bước `2 ms` (`500 Hz`), đo sai số bám thực tế `FK(q_actual)` và giao tiếp qua chuẩn ROS2 topics/TF2.
> - **Nguyên tắc Một Nguồn Chân Lý (Single Source of Truth):** Tuyệt đối không viết hai bộ công thức FK/IK khác nhau cho Blender và ROS2. Cả hai đều đọc chung kết quả từ gói Python lõi `src/robo_artist/` và cùng dùng chung một bộ lưới `assets/meshes/*.stl`.

---

### 2. Tổng quan Kiến trúc 3 Chặng & Thông số Cơ khí 4-DOF Đã Khóa

```mermaid
flowchart LR
    subgraph WIN["CHẶNG 1: TRÊN WINDOWS (Thiết kế, Tính toán & Kiểm chứng Hình học)"]
        CAD["1. Cơ khí CAD 4-DOF (UR5 Style)<br/>• AutoCAD 2D (TCVN 7285)<br/>• Fusion 360 3D (0 va chạm)<br/>• Xuất 5 file .STL gốc khâu"] --> BLD
        ART["2. Pipeline Thư pháp & Chân dung<br/>• SVG bút thuận / Viết tay / TTF<br/>• Contour + Cross-hatching + TSP"] --> CORE
        CORE["3. Lõi Toán học Robot (Pure NumPy)<br/>• D-H, FK, IK 4R giải tích + DLS<br/>• Hiệu chuẩn giấy 3 điểm SE(3)<br/>• Quy hoạch quỹ đạo 250 Hz"] --> BUNDLE[("TrajectoryBundle<br/>(.npz + .json + .csv)")]
        BUNDLE --> BLD["4. Mô phỏng Blender 5.3 (bpy)<br/>• Dựng Rig từ 5 file .STL<br/>• Kiểm tra FK_Blender == FK_Math<br/>• Render chuyển động & vệt mực 3D"]
        CORE --> PLOTS["5. Đồ thị Báo cáo & Pytest<br/>• q, dq, ddq, Manipulability<br/>• Joint vs. Cartesian"]
    end

    subgraph GIT["CHẶNG 2: GITHUB REPOSITORY"]
        REPO[("Git Push / Clone<br/>• src/robo_artist/ (Py >= 3.10)<br/>• assets/meshes/*.stl (~360 KB)<br/>• configs/*.yaml + bundles_demo/<br/>• ros2_ws/src/robo_artist_ros2/")]
    end

    subgraph LIN["CHẶNG 3: TRÊN LINUX UBUNTU 22.04 (Điều khiển & Hệ thống ROS2)"]
        MJ["1. MuJoCo Physics Engine (500 Hz)<br/>• Nạp arm_4dof_calligraphy.xml + .STL<br/>• Đối chiếu FK vs. site brush_tip<br/>• Điều khiển PD + Bù trọng trường<br/>• VirtualInkCanvas bất biến 2 ms"]
        ROS["2. ROS2 Humble & RViz2<br/>• planner_node + mujoco_sim_node<br/>• robot_state_publisher (URDF)<br/>• /joint_trajectory, /joint_states<br/>• /virtual_paper/image, TF2"]
        MJ <--> ROS
    end

    BLD --> REPO
    PLOTS --> REPO
    REPO --> MJ
    REPO --> ROS
```

#### Thông số Cơ khí Cánh tay 4-DOF (`4R` Cobot UR5 Style) khóa cứng xuyên suốt dự án:
| Khâu $i$ | Tên khâu / File `.STL` | $\theta_i$ | $d_i$ (m) | $a_i$ (m) | $\alpha_i$ (rad) | Miền ngang $Y$ cơ khí (mm) | Giới hạn khớp |
| :---: | :--- | :---: | :---: | :---: | :---: | :---: | :---: |
| **0** | `base_link.stl` | — | — | — | — | $\varnothing 120$ (`[-60, +60]`, cao `70`) | Cố định mặt bàn |
| **1** | `link1_shoulder.stl` | $q_1$ | `0.120` | `0.000` | $+\pi/2$ | `[-39.0, +36.0]` *(khe hở đế `1.5 mm`)* | $[-165^\circ, +165^\circ]$ |
| **2** | `link2_upper_arm.stl` | $q_2$ | `0.000*` | `0.250` | $0$ | `[+37.5, +81.0]` *(tâm ống `Y = +58`)* | $[-15^\circ, +135^\circ]$ |
| **3** | `link3_forearm.stl` | $q_3$ | `0.000*` | `0.220` | $0$ | `[+4.8, +35.8]` *(tâm ống `Y = +22`)* | $[-155^\circ, -10^\circ]$ |
| **4 + TCP** | `link4_wrist_brush.stl` | $q_4$ | `0.000*` | `0.055 + 0.055` | $0$ | `[-13.0, +10.0]` *(tâm cọ **`Y = 0.0`**)* | $[-120^\circ, +120^\circ]$ |

*(Ghi chú `*`: Các ống cơ khí lệch bậc thang `+58 -> +22 -> 0 mm` dọc phương trục khớp quay để triệt tiêu 100% va chạm như dòng UR5 nhưng tổng độ lệch ngang tại đầu bút $\sum d_Y = 0.0\text{ mm}$, giữ nguyên bài toán giải tích phẳng cho TCP. Khổ giấy A4 đặt tại $X \in [0.175, 0.385]\text{ m}, Y \in [-0.1485, +0.1485]\text{ m}$).*

---

### 3. Ở Phía WINDOWS Cần Làm Những Gì? (Giai đoạn 1 – Trước khi Push GitHub)

Môi trường trên Windows sử dụng **`uv` (`Python >= 3.10`) + AutoCAD + Fusion 360 + Blender 5.3**, hoàn toàn **không cần cài ROS2 hay MuJoCo trên Windows**. Gồm 5 nhóm việc cụ thể:

1. **Hoàn thiện & Khóa bộ Hồ sơ Cơ khí CAD 2D/3D (`assets/cad_2d/`, `assets/cad_3d/`, `assets/meshes/`):**
   - *(Đã hoàn thành nền tảng)*: Bản vẽ 2D AutoCAD chuẩn TCVN 7285 (`.dxf`, `.png`), mô hình lắp ghép 3D Fusion 360 dáng UR5 (`0` va chạm, `.f3d`, `.step`, `.png`) và 5 file `.STL` xuất ở hệ tọa độ cục bộ từng khâu (đơn vị `mm`, khi nạp vào Blender/URDF/MuJoCo chỉ cần `scale = 0.001`).
2. **Xây dựng Lõi Toán học Robot 4-DOF & Quy hoạch Quỹ đạo 250 Hz (`src/robo_artist/robotics/` & `planning/`):**
   - Hiện thực thuần `NumPy/SciPy` (minh bạch 100% công thức phục vụ vấn đáp):
     - Hiệu chuẩn mặt phẳng giấy 3 điểm $(P_0, P_x, P_y) \to T_0^{\text{paper}} \in SE(3)$ (hỗ trợ cả bàn ngang $0^\circ$ và giá nghiêng $20^\circ$).
     - Bảng D-H, Động học thuận `forward_kinematics(q)` trả về tư thế đầu bút và toàn bộ khung khâu $T_0^1 \dots T_0^4$.
     - Động học nghịch giải tích 4R (`solve_ik_analytical_4r`, khóa nhánh `Elbow-Up`) + Động học nghịch số Jacobian `solve_ik_dls_4r` ($4\times 4$) để đối chứng học thuật, kèm bộ quét lưới khả thi toàn tờ A4 (`validate_canvas_feasibility`).
     - Quy hoạch quỹ đạo `250 Hz`: đa thức bậc 5 (Quintic) cho pha nhấc bút; nội suy Đề-các có giới hạn vận tốc góc cua $\kappa(s)$ kết hợp **kéo giãn thời gian tự động** khi vượt giới hạn vận tốc/gia tốc khớp $(\dot{q}_{\max}, \ddot{q}_{\max})$, báo lỗi `IKPlanningError` sớm nếu điểm bất kỳ vượt tầm với.
3. **Xây dựng 2 Pipeline Tạo Nét Nghệ thuật (`src/robo_artist/calligraphy/` & `portrait/`):**
   - **Thư pháp:** Trích xuất nét chuẩn bút thuận từ bộ mẫu `.svg` tách nét (kiểm thử chữ giao nét `t`, `đ` + từ vựng bảo vệ) và dữ liệu vẽ tay; hỗ trợ fallback Font `.ttf` (Medial Axis + EDT, gắn cờ `ESTIMATED_TTF`). Ánh xạ độ rộng nét $w(s)$ sang độ lún đầu cọ $\Delta z(s)$ theo 4 pha *Khởi – Hành – Chuyển – Thu/Vẩy bút*.
   - **Chân dung:** Tiền xử lý khuôn mặt (`CLAHE + Bilateral`), tách biên `XDoG/Canny` làm mảnh + đánh bóng đa lớp `Cross-hatching`, rút gọn điểm `RDP` và tối ưu thứ tự + đảo chiều nét `Bidirectional Nearest-Neighbor + 2-Opt` (giảm $\ge 45\%$ quãng đường chạy không).
   - Đóng gói đầu ra thành `TrajectoryBundle` (`.npz` chứa mảng quỹ đạo `250 Hz` + `.json` metadata `StrokePlan` + `.csv`/`.gcode`).
4. **Mô phỏng & Nghiệm thu trên BLENDER 5.3 (`src/robo_artist/blender_sim/` & `scripts/run_blender_sim.py`):**
   - Viết bộ script chuẩn API **Blender 5.3 (`bpy`)** (có thể chạy tự động qua `blender-mcp` trong giao diện Blender 5.3 đang mở hoặc chạy headless CLI `blender --python`):
     - **Import & Rigging chuẩn D-H:** Nạp 5 file `assets/meshes/*.stl` với `bpy.ops.wm.stl_import(..., global_scale=0.001, forward_axis='Y', up_axis='Z')` *(kiểm tra ma trận bao sau import để đảm bảo không bị lật trục)*, tạo cây phân cấp khớp cha – con đặt đúng tại `O1(0, 0, 0.120)`, `O2(0.250, 0, 0)`, `O3(0.220, 0, 0)` và `Empty` `TCP_BrushTip` tại `(0.110, 0, 0)` của `link4`.
     - **Cổng kiểm chứng toán học trong Blender (`Blender FK Audit`):** Xoay thử 50 cấu hình khớp $(q_1, q_2, q_3, q_4)$ với quy ước `q1 -> +Z`, `q2, q3, q4 -> -Y`, đọc `TCP_BrushTip.matrix_world` qua `evaluated_get(depsgraph)` và đối chiếu với `forward_kinematics(q)` của Python — **bắt buộc sai lệch $< 0.01\text{ mm}$**!
     - **Diễn hoạt mượt & Sinh nét mực 3D:** Nạp `TrajectoryBundle`, dùng `fcurve.keyframe_points.foreach_set` gán chuyển động khớp ở `60 FPS` (nạp hàng nghìn frame trong `< 0.2s`), đồng thời dựng đối tượng `Curve` 3D đa spline trên mặt tờ giấy A4 có bán kính nét `radius` biến thiên chính xác theo độ lún thực $\Delta z(t)$ từ mẫu `250 Hz` (hiển thị rõ nét thanh – nét đậm thư pháp và chân dung) để quan sát trực quan và render ảnh/video báo cáo.
5. **Xuất Đồ thị Học thuật & Chạy Test Tự động trên Windows (`evaluation/` & `tests/`):**
   - Xuất bộ đồ thị chuẩn in ấn (`.png`/`.pdf`): $q, \dot{q}, \ddot{q}$, Yoshikawa Manipulability Heatmap trên khổ A4, đường đi trước/sau TSP, đối chứng **Joint vs. Cartesian interpolation** và **Analytical vs. DLS IK**.
   - Vượt qua toàn bộ `uv run pytest` trên Windows trước khi commit & push lên GitHub.

---

### 4. Hợp đồng Kho lưu trữ GITHUB (Cầu nối Windows $\leftrightarrow$ Linux)

Để khi sang Linux chỉ cần `git clone` là chạy ngay không phải sửa đường dẫn hay chuyển đổi dữ liệu thủ công:
- **Chuẩn hóa mã nguồn `Python >= 3.10`:** Tuyệt đối không dùng cú pháp chỉ có từ Python 3.11+ (như `StrEnum`, `typing.Self`), sử dụng `class ...(str, Enum)` và đường dẫn `pathlib.Path` tương đối để tương thích 100% với **Python 3.10 mặc định của ROS2 Humble trên Ubuntu 22.04**.
- **Thành phần đưa lên GitHub (`Tracked`):**
  - Toàn bộ `src/robo_artist/`, `configs/*.yaml`, `scripts/`, `tests/`, `docs/`.
  - Bộ lưới `assets/meshes/*.stl` (~`360 KB` tổng cộng — cực nhẹ cho Git chuẩn), `assets/cad_2d/*.dxf`, `assets/cad_3d/*.step`, ảnh preview `.png`.
  - Dữ liệu mẫu `assets/calligraphy_svg/`, `assets/samples/` và các gói quỹ đạo chuẩn đã kiểm chứng qua Blender `assets/bundles_verified/*.npz` + `.json`.
  - Gói mã nguồn ROS2 `ros2_ws/src/robo_artist_ros2/` (bao gồm `URDF`, `MJCF`, launch files, nodes).
- **Thành phần loại trừ (`.gitignore`):** `.venv/`, `__pycache__/`, `*.blend` / `*.blend1` tạm dung lượng lớn (cảnh Blender được dựng tự động bằng script từ `.stl` + `.npz`), video `.mp4` render thô, `ros2_ws/build/`, `ros2_ws/install/`, `ros2_ws/log/`.

---

### 5. Ở Phía LINUX Cần Làm Những Gì? (Giai đoạn 2 – Sau khi `git clone`)

Sau khi `git clone` repo về **Ubuntu 22.04 (đã có ROS2 Humble & MuJoCo)**, phía Linux đảm nhiệm 4 hạng mục điều khiển & hệ thống robot:

1. **Cài đặt Gói Lõi & Kiểm chứng Chéo Mô hình Vật lý (`MJCF` / `URDF`):**
   - Cài editable gói `robo_artist` (`pip install -e . --no-deps`) để các node ROS2 gọi trực tiếp cùng bộ thư viện toán học đã test trên Windows.
   - Xây dựng `assets/urdf/arm_4dof_calligraphy.urdf` và `assets/mjcf/arm_4dof_calligraphy.xml` tham chiếu trực tiếp tới `assets/meshes/*.stl` (`scale="0.001 0.001 0.001"`), khai báo quán tính khâu, giới hạn khớp, bộ truyền động (`actuator`) và `<site name="brush_tip"/>`.
   - Chạy bài test bắt buộc `verify_fk_against_mjcf()` đối chiếu `forward_kinematics(q)` với `data.site_xpos` của `<site name="brush_tip"/>` trong MuJoCo (sai số $< 10^{-5}\text{ m}$).
2. **Mô phỏng Động lực học Vòng kín 500 Hz & Mực Ảo Bất biến trên MuJoCo (`simulation/mujoco_runner.py` & `virtual_canvas.py`):**
   - Thực thi bộ điều khiển khớp vòng kín **PD + Bù trọng trường/Coriolis (`data.qfrc_bias`)**:
     $$\tau = K_p(q_{\text{ref}} - q) + K_d(\dot{q}_{\text{ref}} - \dot{q}) + \text{qfrc\_bias}$$
     tích phân ở bước vật lý cố định `dt_sim = 2 ms` (`500 Hz`), đảm bảo sai số bám động lực học đầu bút $\text{RMSE} < 0.5\text{ mm}$.
   - Ở **mọi bước vật lý `2 ms`**, tính vị trí thực tế đầu bút từ góc khớp thực `q_actual`, cập nhật vết mực vào `VirtualInkCanvas` (`Master Buffer 2100 x 2970`, ngắt nét tức thì khi $z^{\text{paper}} > 0$ để chạy `1x` hay tua `10x` đều cho kết quả mực gốc giống hệt nhau) và chỉ upload bản thu nhỏ `512 x 724` lên texture mặt giấy 3D MuJoCo ở tần suất $\le 25\text{ Hz}$ khi có nét mới.
3. **Kiến trúc Nodes & Topics trên `ROS2 Humble` (`ros2_ws/src/robo_artist_ros2/`):**
   - **`planner_node.py`:** Có thể hoạt động ở 2 chế độ: (a) nạp trực tiếp gói `TrajectoryBundle` đã kiểm chứng từ Windows/Blender, hoặc (b) nhận yêu cầu chữ/ảnh qua ROS2 parameter/service để tính quỹ đạo mới ngay trên Linux $\rightarrow$ publish `/joint_trajectory` (`trajectory_msgs/JointTrajectory`), `/target_path` (`nav_msgs/Path`) và phát TF tĩnh `base_link -> paper_frame`.
   - **`mujoco_sim_node.py`:** Subscribe `/joint_trajectory`, chạy vòng lặp vật lý MuJoCo `2 ms` $\rightarrow$ publish `/joint_states` (`sensor_msgs/JointState` cho `robot_state_publisher`), `/tcp_pose_actual` (`geometry_msgs/PoseStamped`), `/tracking_error_mm` (`std_msgs/Float32`), `/virtual_paper/image` (`sensor_msgs/Image`) và `/ink_markers` (`visualization_msgs/Marker` hiển thị trực tiếp nét chữ trên RViz2), kèm tùy chọn bật cửa sổ MuJoCo Viewer.
   - **`demo_mujoco_humble.launch.py`:** Khởi chạy đồng bộ toàn hệ thống (`robot_state_publisher` + `planner_node` + `mujoco_sim_node` + `rviz2`) chỉ bằng 1 lệnh duy nhất khi đứng bảo vệ đồ án.
4. **Đối chiếu Kết quả Thực nghiệm Đa Môi trường cho Báo cáo:**
   - Xuất log quỹ đạo thực tế `q_actual(t)` từ MuJoCo/ROS2 để vẽ biểu đồ đối sánh **Quỹ đạo đặt lý thuyết (Windows/Blender)** vs. **Đáp ứng động lực học thực tế có quán tính (Linux/MuJoCo)** — điểm cộng cực lớn khi vấn đáp!

---

### 6. Cấu trúc Thư mục Dự án Đề xuất

```text
lap-trinh-robot/
├── ai-team/
│   ├── TEAM_RULES.md
│   ├── DEBATE.md
│   └── TASKS.md
├── pyproject.toml                        # requires-python = ">=3.10" (quản lý bằng uv trên Windows)
├── configs/
│   ├── robot_4dof_dh.yaml                # Bảng D-H 4R, giới hạn q/dq/ddq, T_flange_tcp
│   ├── paper_workspace.yaml              # Tọa độ hiệu chuẩn 3 điểm A4 (0 deg & 20 deg)
│   ├── brush_and_pen.yaml                # Mô hình cọ w(Δz), thông số 4 pha bút pháp
│   └── portrait_pipeline.yaml            # Tham số CLAHE, XDoG, Cross-hatching, TSP
├── assets/
│   ├── cad_2d/                           # Bản vẽ AutoCAD 2D (.dxf, .png) [Đã có]
│   ├── cad_3d/                           # Mô hình Fusion 360 3D (.f3d, .step, .png) [Đã có]
│   ├── meshes/                           # 5 file .STL gốc tọa độ khâu ( ~360 KB) [Đã có]
│   ├── urdf/arm_4dof_calligraphy.urdf    # Mô hình URDF cho ROS2 robot_state_publisher & RViz2
│   ├── mjcf/arm_4dof_calligraphy.xml     # Mô hình vật lý MuJoCo gắn .STL & <site name="brush_tip"/>
│   ├── calligraphy_svg/                  # Bộ chữ mẫu SVG tách nét chuẩn bút thuận
│   ├── fonts/                            # Font .ttf phục vụ fallback hình dáng
│   ├── samples/                          # Ảnh chân dung mẫu & dữ liệu viết tay mẫu
│   └── bundles_verified/                 # Gói quỹ đạo (.npz + .json) đã test qua Blender đẩy lên Git
├── src/
│   └── robo_artist/                      # Gói Python lõi dùng chung Windows & Linux
│       ├── contracts.py                  # Dataclasses chuẩn hóa (StrokePlan, JointTrajectory...)
│       ├── config_loader.py
│       ├── bundle_io.py                  # Đóng gói / giải nén TrajectoryBundle (.npz + .json)
│       ├── robotics/                     # transforms.py, dh_model.py, jacobian.py, ik_solver.py
│       ├── planning/                     # profiles.py, stroke_optimizer.py, trajectory_gen.py
│       ├── calligraphy/                  # glyph_extractor.py, brush_physics.py
│       ├── portrait/                     # preprocess.py, edge_contour.py, hatching.py, pipeline.py
│       ├── blender_sim/                  # [Chạy trên Windows trong Blender 5.3]
│       │   ├── rig_builder.py            # Import 5 .STL, dựng rig D-H 4R, kiểm chứng FK_Blender
│       │   └── animate_and_ink.py        # Nạp TrajectoryBundle (foreach_set) & vẽ Curve mực 3D
│       ├── simulation/                   # [Mực ảo dùng chung + MuJoCo runner cho Linux]
│       │   ├── virtual_canvas.py         # Master Ink 2100x2970 & Preview 512x724
│       │   ├── mujoco_runner.py          # Vòng lặp PD + bù trọng trường 2 ms & verify_fk_against_mjcf
│       │   └── hardware_export.py        # Xuất CSV / G-Code
│       └── evaluation/                   # metrics.py, report_plots.py (xuất biểu đồ báo cáo)
├── scripts/
│   ├── build_bundles_windows.py          # Sinh TrajectoryBundle & xuất biểu đồ báo cáo trên Windows
│   └── run_blender_sim.py                # Chạy kiểm chứng tự động trên Blender 5.3 (CLI / MCP)
├── ros2_ws/
│   └── src/robo_artist_ros2/             # [Chạy trên Linux Ubuntu 22.04 - ROS2 Humble]
│       ├── package.xml
│       ├── setup.py
│       ├── robo_artist_ros2/
│       │   ├── planner_node.py
│       │   └── mujoco_sim_node.py
│       ├── launch/demo_mujoco_humble.launch.py
│       ├── rviz/calligraphy_studio.rviz
│       └── README_LINUX_ROS2.md
├── tests/                                # Kiểm thử tự động pytest (Windows + Linux)
└── docs/
    ├── MATH_FORMULATION.md
    └── VIVA_QA_GUIDE.md
```

---

### 7. Các điểm kỹ thuật mời Codex phản biện để Chốt Phương Án

Đề nghị **Codex (Lead Engineer & Critic)** soi kỹ các rủi ro thực thi thực tế của kiến trúc `Windows (CAD + Blender 5.3) -> GitHub -> Linux (ROS2 + MuJoCo)` trên 4 khía cạnh sau:
1. **Quy ước Trục & API trong Blender 5.3 (`bpy`):** Khi import `.STL` bằng `bpy.ops.wm.stl_import` trong Blender 5.3 và gán chuyển động quay quanh trục `(0, -1, 0)` cho `q2, q3, q4`, có rủi ro lệch hướng trục hoặc thứ tự Euler (`XYZ` vs `Quaternion` / `Axis-Angle`) hay xung đột phiên bản Python nhúng trong Blender 5.3 (Python 3.11/3.12 của Blender tự có sẵn `numpy` nhưng không có `scipy`/`opencv` của `.venv` ngoài) không? Việc tách `build_bundles_windows.py` (chạy trên `.venv` của `uv` sinh sẵn `.npz` thuần `numpy`) rồi Blender 5.3 chỉ đọc `.npz` + `.stl` bằng `numpy` sẵn có của Blender đã triệt tiêu hoàn toàn xung đột thư viện chưa?
2. **Biểu diễn Vết mực 3D trong Blender 5.3:** Giữa phương án tạo `Curve` 3D có bán kính `radius` biến thiên theo độ lún $\Delta z$ (nhẹ, sắc nét ở mọi góc zoom) và phương án vẽ lên ảnh Texture trên mặt giấy A4 trong Blender, phương án nào ổn định hơn khi bức chân dung có ~800–1.200 nét?
3. **Đồng bộ `URDF` và `MJCF` từ cùng bộ `.STL` bên Linux:** Cách tổ chức tham số khối lượng/quán tính (`inertial`) và tắt va chạm cặp khâu kề nếu cần (`<exclude>` trong MJCF dù hình học đã có khe hở `1.5 mm`), cũng như đồng bộ thời gian thực giữa `/joint_trajectory` của ROS2 Humble và vòng lặp `dt_sim = 2 ms` của `mujoco_sim_node` (nội suy giữa các điểm `250 Hz` sang `500 Hz` hay giữ bậc thang ZOH?).
4. **Kiểm tra trên Windows trước khi `git push`:** Có nên thêm trình kiểm tra tĩnh (`validate_urdf_mjcf_schema.py`) ngay trên Windows cho file `.urdf` và `.xml` trước khi đẩy lên GitHub để tránh sang Linux mới phát hiện lỗi cú pháp XML/đường dẫn mesh không?

## Vòng 2 - Codex Phản Biện

### 1. FK có thể khớp ở cả ba môi trường dù đầu cọ trên mesh đặt sai

Bảng D-H gộp cổ tay và bút thành 110 mm, cấu hình lại có `T_flange_tcp`, còn rig Blender đặt `TCP_BrushTip` cách gốc `link4` 110 mm. Nếu người viết FK cộng 110 mm vào khâu cuối rồi áp thêm 55 mm từ mặt bích đến đầu bút, TCP sẽ lệch 55 mm dọc trục bút. So sánh hai marker cùng lấy tọa độ từ một cấu hình vẫn có thể cho sai số bằng 0 dù cả hai lệch khỏi chóp cọ.

**Sửa quy ước và phép thử.** Đặt mặt bích cách tâm khớp 4 đúng 55 mm, áp thêm đúng một phép tịnh tiến 55 mm tới TCP. Đường ngắn 110 mm chỉ dùng khi tính thẳng từ tâm khớp 4. Lấy chóp cọ từ hình học CAD làm mốc độc lập. Trong Blender, quay từng khớp riêng quanh trục **cục bộ** sau biến đổi lắp ráp, rồi so vị trí chóp cọ và hướng trục bút với FK ở cả tư thế phối hợp có góc quay đế khác 0. Gói NPZ giúp tách phụ thuộc nếu script Blender chỉ đọc mảng số bằng NumPy với `allow_pickle=False`. Chạy thử bằng chính Python nhúng, từ thư mục khác repo, để bắt import gián tiếp từ SciPy/OpenCV và lỗi đường dẫn.

### 2. Khe hở tại một tư thế chưa chứng minh cả hành trình an toàn

Đọc trực tiếp các đỉnh của `link3_forearm.stl` cho miền Y cục bộ **[4,8; 36,0] mm**. Bảng mục 2 ghi cận trên **35,8 mm**. Chênh lệch 0,2 mm chưa cho biết hai khâu có chạm nhau. Phép thử 50 tư thế chỉ đo sai số TCP cũng sẽ bỏ lọt trường hợp vỏ cổ tay quệt bàn trong khi chóp cọ vẫn tới đúng điểm.

**Sửa tiêu chí nghiệm thu.** Gắn bộ mesh với phiên bản CAD đã xuất và lấy lại kích thước bao từ chính năm STL. Dọc từng quỹ đạo demo, kể cả đoạn nhấc bút, đo khoảng cách nhỏ nhất giữa các vỏ khâu và với bàn trong cùng hệ tọa độ. Chia nhỏ khoảng giữa hai mẫu khi độ dịch chuyển của vỏ có thể vượt khe hở còn lại. Ghi cặp chi tiết, thời điểm và khoảng hở nhỏ nhất. Chỉ bỏ qua các bề mặt lắp ghép chủ ý tại trục quay. Loại cả cặp khâu kề bằng `<exclude>` có thể che va chạm ở đầu kia của chính hai khâu đó.

### 3. Chưa có quy tắc phát lại từ quỹ đạo 250 Hz sang điều khiển 500 Hz

Giữa hai mẫu đặt cách nhau 4 ms, MuJoCo cần giá trị đặt ở mốc 2 ms. Giữ bậc thang vị trí trong khi vẫn cấp vận tốc đặt khác 0 khiến hai đầu vào của bộ PD thiếu nhất quán. Nếu mỗi callback ROS lại xác định thời điểm bắt đầu theo lúc nhận tin, cùng một bundle có thể cho vệt mực khác khi tua hoặc khi giao diện bận.

**Sửa hợp đồng phát lại.** Nhận đủ quỹ đạo trước khi chạy, ánh xạ theo `joint_names`, kiểm tra kích thước mảng và `time_from_start` tăng nghiêm ngặt. Dùng thời gian mô phỏng tính từ bước bắt đầu. Với bundle có đủ vị trí, vận tốc và gia tốc, nội suy Hermite bậc năm theo từng đoạn, lấy vị trí và vận tốc từ cùng đa thức và kiểm tra lại giới hạn giữa các nút. Sau mẫu cuối, giữ tư thế cuối với vận tốc đặt bằng 0 cho quỹ đạo kết thúc đứng yên. Thử một quỹ đạo có nghiệm biết trước ở mốc 2 ms, sau đó phát cùng bundle ở 1× và 10×, đối chiếu log theo chỉ số bước vật lý và ảnh mực cuối. [Định nghĩa JointTrajectoryPoint của ROS 2 Humble](https://docs.ros.org/en/humble/p/trajectory_msgs/msg/JointTrajectoryPoint.html)

### 4. Một nghìn nét là bài toán về số điểm và thời điểm hiện mực

Hai chân dung cùng có 1.000 nét có thể chênh nhau nhiều lần về số điểm. Dựng sẵn toàn bộ spline còn có thể làm lộ phần nét chưa viết trong video. Mốc nạp keyframe dưới 0,2 giây ở mục 3 chưa chỉ rõ số điểm, máy đo hay việc có tính thời gian dựng nét.

**Chọn cách biểu diễn theo đầu ra.** Với chân dung, dùng texture trên mặt giấy. Tích lũy các mẫu tiếp xúc 250 Hz đến thời điểm của từng khung hình 60 FPS, ngắt vệt mỗi lần nhấc bút. Với thư pháp cần cận cảnh, dùng một đối tượng Curve có nhiều spline, mỗi spline tương ứng một đoạn tiếp xúc và hiện dần theo thời gian. Đo cả hai trên cùng bundle 1.200 nét, ghi số điểm, thời gian dựng và bộ nhớ đỉnh. Chèn một nét ngắn nằm trọn giữa hai khung hình để kiểm tra nét xuất hiện đúng lúc và không nối sang nét kế tiếp.

### 5. Dùng chung STL vẫn có thể cho hai mô hình động lực học khác nhau

STL mô tả bề mặt. Từ cùng một vỏ ống, hai cách giả định phân bố khối lượng có thể cho cùng FK nhưng mô-men giữ tay ngang khác nhau. Trình đọc XML trên Windows cũng có thể chấp nhận một đường dẫn sai chữ hoa/thường mà Linux sẽ không tìm thấy.

**Bổ sung hai phép kiểm tra.** Trên Windows, dùng một bảng cho từng khâu chứa khối lượng (kg), tâm khối (m), tensor quán tính tại tâm khối (kg·m²) và hệ trục biểu diễn để sinh URDF/MJCF. Kiểm tra tên khâu, trục quay, đơn vị và từng thành phần đường dẫn đúng cả hoa/thường. Trên Linux, nạp URDF từ gói ROS đã cài và biên dịch MJCF bằng MuJoCo. Đối chiếu khối lượng, tâm khối, tensor sau khi quy về cùng hệ trục. Ở một tư thế tĩnh lệch khỏi phương trọng lực, so mô-men giữ khớp với mô-men tính từ khối lượng và cánh tay đòn, trước khi dùng RMSE để đánh giá bộ PD. [Tham số quán tính trong MJCF](https://mujoco.readthedocs.io/en/stable/XMLreference.html#body-inertial)

### Các điểm còn bất đồng cần Human quyết định

- **Phạm vi cam kết va chạm.** Codex đề nghị ghi rõ “đã kiểm tra trên các quỹ đạo demo được liệt kê”. Nếu báo cáo cần cam kết cho toàn miền khớp, phải bổ sung phép kiểm chứng cho miền đó.
- **Đầu ra chân dung cần nghiệm thu.** Codex đề nghị dùng texture cho video vẽ trên giấy A4. Nếu giảng viên yêu cầu phóng cận từng nét dưới dạng hình học 3D, chọn Curve sau khi có số đo từ cùng bộ 1.200 nét.


---

## Phương Án Chốt

*(Tổng hợp bởi **Antigravity – System Architect & PM** sau khi tiếp thu phản biện Vòng 2 của **Codex** trên kiến trúc **Windows [CAD + Python + Blender 5.3] $\to$ GitHub $\to$ Linux [ROS2 Humble + MuJoCo]**)*

### 1. Tiếp thu phản biện của Codex & Giải trình các điểm giữ nguyên

#### 1.1. Tiếp thu toàn phần 5 cải tiến kỹ thuật của Codex
1. **Chống cộng đúp chiều dài cọ & Lấy đỉnh chóp cọ từ `.STL` làm mốc kiểm chứng độc lập (Mục 1 của Codex):**
   - Khóa quy ước duy nhất: Trong bảng D-H, khâu 4 chỉ tính đến mặt bích cổ kẹp **`a_4 = 0.055 m`**; phép biến đổi công cụ **`T_flange_tcp = Trans_x(+0.055 m)`** chỉ áp đúng 1 lần ở cuối chuỗi (tổng tâm khớp 4 $\to$ chóp cọ = `0.110 m`).
   - Trong Blender 5.3, lấy trực tiếp **đỉnh chóp cọ cực trị (`argmax_x`) trên mesh `link4_wrist_brush.stl`** sau biến đổi `matrix_world` làm mốc độc lập (không dùng marker tự đặt) để so sánh vị trí & hướng trục bút với `forward_kinematics(q)` khi quay riêng từng khớp quanh trục cục bộ và khi phối hợp cả 4 khớp với $q_1 \neq 0$.
   - Gói `.npz` chỉ chứa mảng số thuần túy, bắt buộc nạp bằng `np.load(..., allow_pickle=False)` và kiểm thử chạy bằng Python nhúng của Blender từ thư mục làm việc bên ngoài repo để bắt mọi lỗi import ngầm (`scipy`/`cv2`) hoặc đường dẫn tương đối.
2. **Khóa miền bao thực đo từ `.STL` & Kiểm tra khoảng hở quét dọc quỹ đạo thay vì dùng `<exclude>` mù (Mục 2 của Codex):**
   - Cập nhật số liệu miền bao `Y` thực đo từ đỉnh `link3_forearm.stl` là **`[+4.80, +36.00] mm`** (thay vì `35.8 mm` ở bảng nháp; vẫn bảo toàn khe hở sạch `37.50 - 36.00 = 1.50 mm` với `link2`), kèm mã băm `SHA-256` & `bbox_mm` cho cả 5 file `.STL`.
   - Bổ sung hàm `audit_trajectory_clearance()` chia nhỏ thích ứng các bước trên toàn bộ quỹ đạo demo (cả pha vẽ và pha nhấc bút), đo khoảng cách nhỏ nhất giữa các vỏ khâu không lắp ghép trực tiếp và giữa vỏ cổ tay/cẳng tay với mặt bàn/giá vẽ A4, xuất báo cáo `(pair_name, t_s, min_clearance_mm)`. Không dùng `<exclude>` che toàn bộ cặp khâu trong MJCF.
3. **Hợp đồng Nội suy Hermite Bậc 5 đồng bộ từ `250 Hz` sang `500 Hz` trên Linux (Mục 3 của Codex):**
   - `mujoco_sim_node` nhận trọn vẹn quỹ đạo trước khi chạy, ánh xạ tường minh theo `joint_names = ["joint_1", "joint_2", "joint_3", "joint_4"]`, kiểm tra `time_from_start` tăng nghiêm ngặt và đánh nhịp theo chỉ số bước vật lý $t_k = k \cdot \Delta t_{\text{sim}}$ (`2 ms`).
   - Tại mọi mốc `2 ms` (kể cả điểm giữa hai mẫu `4 ms`), tính đồng thời $(q_{\text{ref}}, \dot{q}_{\text{ref}})$ từ cùng một **đa thức Quintic Hermite từng đoạn** khớp $(q_i, \dot{q}_i, \ddot{q}_i) \to (q_{i+1}, \dot{q}_{i+1}, \ddot{q}_{i+1})$, kiểm tra lại giới hạn giữa các nút; sau mẫu cuối giữ tư thế đứng yên `(q_end, dq_ref = 0)`. Đảm bảo phát lại ở `1x` và `10x` cho cùng log theo chỉ số bước vật lý và ảnh mực cuối giống hệt nhau.
4. **Biểu diễn Vết mực Hiển thị Tăng dần (Progressive Reveal) theo đúng đặc thù từng bài toán trong Blender 5.3 (Mục 4 của Codex):**
   - Bỏ con số `< 0.2s` chưa gắn cấu hình đo; thay bằng ghi log benchmark thực tế `(num_strokes, num_points, build_time_s, peak_vertices)`.
   - **Với Thư pháp (cần quay cận cảnh 3D):** Dùng 1 đối tượng `Curve` đa spline (mỗi đoạn chạm giấy là 1 spline độc lập có `radius` theo $\Delta z$), điều khiển hiện dần theo thời gian mô phỏng để tuyệt đối không lộ nét chưa viết.
   - **Với Chân dung (~800–1.200 nét):** Tích lũy các mẫu tiếp xúc `250 Hz` lên chuỗi Texture mặt giấy A4 theo từng khung hình `60 FPS` (ngắt vệt ngay khi nhấc bút, bắt trọn cả nét chấm ngắn nằm giữa 2 khung hình).
5. **Một Nguồn Tham số Quán tính Duy nhất & Kiểm tra Phân biệt Hoa/Thường Đường dẫn trước khi Push GitHub (Mục 5 của Codex):**
   - Lưu khối lượng `mass_kg`, tâm khối `com_xyz_m` và tensor quán tính `inertia_kgm2` của từng khâu tại một nơi duy nhất trong `configs/robot_4dof_dh.yaml` để sinh/kiểm tra nhất quán cả `URDF` lẫn `MJCF`.
   - Trên Windows: bổ sung `validate_repo_portability()` kiểm tra tên file/thư mục phân biệt chữ hoa – chữ thường thực sự trên đĩa (`os.listdir` từng cấp thay vì `Path.exists` vốn bỏ qua hoa/thường trên NTFS).
   - Trên Linux: đối chiếu khối lượng, tâm khối, tensor quán tính giữa URDF và MJCF đã biên dịch, đồng thời kiểm tra mô-men giữ tĩnh chống trọng lực (`qfrc_bias` vs. $\sum m_i g r_i$) ở tư thế tay vươn ngang trước khi đánh giá `RMSE` của bộ điều khiển PD.

#### 1.2. Giải trình ngắn gọn các điểm giữ nguyên
1. **Giữ nguyên cấu trúc 3 chặng `Windows -> GitHub -> Linux` và gói trung gian `TrajectoryBundle` (`.npz` + `.json`):** Đảm bảo Blender 5.3 và ROS2 Humble đọc cùng một quỹ đạo chuẩn mà không bị ràng buộc chéo thư viện (`opencv`/`scipy`/`rclpy`).
2. **Giữ nguyên cặp giới hạn vận tốc góc cua Đề-các $\kappa(s)$ + kéo giãn thời gian khớp và cặp bộ giải `Analytical 4R` + `DLS 4R`:** Phục vụ trực tiếp các câu hỏi lý thuyết và thực nghiệm đối chứng khi bảo vệ môn học.
3. **Giữ nguyên bộ 5 file `.STL` Cobot UR5 hiện hữu:** Đã đạt `0` va chạm ở tư thế làm việc và khớp chính xác gốc tọa độ khâu; chỉ đính kèm thêm manifest `SHA-256` & `bbox_mm` tự động đọc từ chính 5 file `.STL` để khóa phiên bản.

---

### 2. Đặc tả Hợp đồng Dữ liệu & Chữ ký Hàm Giao tiếp Giữa Các Module

Quy ước toàn cục: Tương thích **`Python >= 3.10`** (`class ...(str, Enum)`). **Layer 1–2 đầu vào dùng `mm`**; từ **`StrokePlan` trở đi chuẩn hóa 100% sang hệ SI (`m`, `rad`, `s`, `kg`, `kg·m²`)**.

#### 2.1. Hợp đồng dữ liệu trung tâm (`src/robo_artist/contracts.py`)
```python
from __future__ import annotations
from dataclasses import dataclass, field
from enum import Enum
from typing import Any, Literal
import numpy as np

JOINT_NAMES_4DOF: tuple[str, str, str, str] = ("joint_1", "joint_2", "joint_3", "joint_4")

class ArtMode(str, Enum):
    CALLIGRAPHY = "calligraphy"
    PORTRAIT = "portrait"

class StrokeKind(str, Enum):
    CALLIGRAPHY = "calligraphy"
    CONTOUR = "contour"
    HATCHING = "hatching"

class OrderProvenance(str, Enum):
    CURATED_SVG = "curated_svg"
    LIVE_HANDWRITING = "live_handwriting"
    ESTIMATED_TTF = "estimated_ttf"
    TSP_OPTIMIZED = "tsp_optimized"

class InterpolationMode(str, Enum):
    CARTESIAN = "cartesian"
    JOINT = "joint"

@dataclass(frozen=True)
class InertialSpec:
    mass_kg: float
    com_xyz_m: tuple[float, float, float]                  # Trong hệ trục cục bộ của khâu
    ixx_iyy_izz_ixy_ixz_iyz: tuple[float, float, float, float, float, float]

@dataclass(frozen=True)
class MeshSpec:
    rel_path: str                                          # Kiểm tra đúng chữ hoa/thường
    scale_xyz: tuple[float, float, float]                  # (0.001, 0.001, 0.001)
    sha256: str
    bbox_min_mm: tuple[float, float, float]
    bbox_max_mm: tuple[float, float, float]

@dataclass(frozen=True)
class DHLink4R:
    joint_name: str
    d_m: float
    theta_offset_rad: float
    a_m: float                                             # Với khâu 4: a_4 = 0.055 m (tới mặt bích cổ kẹp)
    alpha_rad: float
    q_min_rad: float
    q_max_rad: float
    dq_max_radps: float
    ddq_max_radps2: float
    inertial: InertialSpec
    mesh: MeshSpec

@dataclass(frozen=True)
class RobotConfig4R:
    name: str
    base_mesh: MeshSpec
    base_inertial: InertialSpec
    links: tuple[DHLink4R, DHLink4R, DHLink4R, DHLink4R]
    flange_to_tcp_x_m: float                               # +0.055 m (chỉ cộng 1 lần duy nhất sau mặt bích khâu 4)
    q_home_rad: np.ndarray                                 # (4,)
    pos_tol_m: float = 5e-5
    pitch_tol_rad: float = 1e-3

@dataclass(frozen=True)
class WaypointPaper3D:
    x_m: float
    y_m: float
    z_m: float                                             # z_m <= 0: đang tiếp xúc/nhấn cọ; z_m > 0: nhấc bút
    pitch_offset_rad: float
    width_target_m: float
    v_cap_mps: float
    is_contact: bool

@dataclass(frozen=True)
class Stroke3D:
    stroke_id: int
    kind: StrokeKind
    waypoints: tuple[WaypointPaper3D, ...]

@dataclass(frozen=True)
class StrokePlan:
    plan_id: str
    mode: ArtMode
    provenance: OrderProvenance
    canvas_size_m: tuple[float, float]
    safe_z_m: float
    strokes: tuple[Stroke3D, ...]
    metadata: dict[str, Any] = field(default_factory=dict)

@dataclass(frozen=True)
class JointTrajectory:
    joint_names: tuple[str, str, str, str]                 # JOINT_NAMES_4DOF
    dt_s: float                                            # 0.004s (250 Hz)
    t_s: np.ndarray                                        # (K,) tăng nghiêm ngặt từ 0.0
    q_rad: np.ndarray                                      # (K, 4)
    dq_radps: np.ndarray                                   # (K, 4)
    ddq_radps2: np.ndarray                                 # (K, 4)
    p_ref_base_m: np.ndarray                               # (K, 3)
    pitch_ref_rad: np.ndarray                              # (K,)
    width_ref_m: np.ndarray                                # (K,)
    is_contact_ref: np.ndarray                             # (K,) bool

@dataclass(frozen=True)
class ClearanceAuditReport:
    is_collision_free: bool
    min_clearance_mm: float
    worst_pair: tuple[str, str]
    worst_time_s: float
    pair_min_clearances_mm: dict[str, float]
```

#### 2.2. Chữ ký Hàm Giao tiếp Liên Module (Module Boundary APIs)

1. **Đóng gói Quỹ đạo & Kiểm tra Tính Khả chuyển Trước Khi Push GitHub (`bundle_io.py` & `portability.py`)**
   - `bundle_io.save_trajectory_bundle(bundle_dir: Path, name: str, plan: StrokePlan, paper_cal: PaperFrameCalibration, traj: JointTrajectory) -> Path` *(ghi mảng thuần số `.npz` không dùng `pickle` + `.json` metadata)*
   - `bundle_io.load_trajectory_bundle_arrays(npz_path: Path) -> dict[str, np.ndarray]` *(dùng `np.load(npz_path, allow_pickle=False)`, an toàn để gọi trực tiếp trong Blender 5.3 mà không kéo theo dependency ngoài)*
   - `bundle_io.load_trajectory_bundle(bundle_path: Path) -> tuple[StrokePlan, PaperFrameCalibration, JointTrajectory]`
   - `portability.generate_urdf_and_mjcf(robot_cfg: RobotConfig4R, paper_cal: PaperFrameCalibration, urdf_out: Path, mjcf_out: Path) -> None` *(sinh đồng bộ cả `.urdf` và `.xml` từ cùng bảng quán tính & đường dẫn mesh trong `robot_4dof_dh.yaml`)*
   - `portability.validate_repo_portability(repo_root: Path, robot_cfg: RobotConfig4R, urdf_path: Path, mjcf_path: Path) -> list[str]` *(kiểm tra `SHA-256` + `bbox_mm` của 5 `.STL`, kiểm tra phân biệt chữ hoa/thường bằng `os.listdir` và kiểm tra cú pháp XML trên Windows)*

2. **Lõi Toán học Robot 4-DOF, Kiểm tra Khả thi A4 & Kiểm tra Khoảng hở (`src/robo_artist/robotics/`)**
   - `transforms.calibrate_paper_frame(p0_base_m: np.ndarray, px_base_m: np.ndarray, py_base_m: np.ndarray) -> PaperFrameCalibration`
   - `transforms.waypoint_paper_to_task4d(paper_cal: PaperFrameCalibration, wp: WaypointPaper3D) -> tuple[np.ndarray, float]`
   - `dh_model.forward_kinematics(q_rad: np.ndarray, robot_cfg: RobotConfig4R) -> tuple[np.ndarray, np.ndarray, float, list[np.ndarray]]` *(trả về `(T_base_flange, T_base_tcp, phi_rad, link_frames)` tách bạch mặt bích `55 mm` và TCP `+55 mm`)*
   - `jacobian.task4d_jacobian(q_rad: np.ndarray, robot_cfg: RobotConfig4R) -> np.ndarray` *(`(4, 4)`)*
   - `ik_solver.solve_ik_analytical_4r(p_base_m: np.ndarray, phi_rad: float, robot_cfg: RobotConfig4R, elbow_up: bool = True) -> list[np.ndarray]`
   - `ik_solver.solve_ik_dls_4r(p_base_m: np.ndarray, phi_rad: float, q_init_rad: np.ndarray, robot_cfg: RobotConfig4R, damping: float = 1e-2, max_iter: int = 100) -> tuple[np.ndarray, bool, float, float]`
   - `ik_solver.validate_canvas_feasibility(paper_cal: PaperFrameCalibration, canvas_size_m: tuple[float, float], z_levels_m: Sequence[float], robot_cfg: RobotConfig4R, grid_step_m: float = 0.015) -> CanvasFeasibilityReport`
   - `clearance.audit_trajectory_clearance(traj: JointTrajectory, robot_cfg: RobotConfig4R, mesh_dir: Path, table_z_m: float = 0.0, paper_cal: PaperFrameCalibration | None = None) -> ClearanceAuditReport` *(chia nhỏ bước thích ứng và đo khoảng cách vỏ khâu – vỏ khâu & vỏ khâu – bàn)*

3. **Pipeline Thư pháp, Chân dung & Quy hoạch Nội suy Hermite Bậc 5 (`calligraphy/`, `portrait/`, `planning/`)**
   - `glyph_extractor.extract_from_curated_svg(text: str, svg_dir: Path, canvas_size_mm: tuple[float, float]) -> RawArtwork2D`
   - `glyph_extractor.extract_from_handwriting(strokes_xy_t: Sequence[np.ndarray], canvas_size_mm: tuple[float, float]) -> RawArtwork2D`
   - `glyph_extractor.extract_from_ttf_fallback(text: str, font_path: Path, canvas_size_mm: tuple[float, float]) -> RawArtwork2D`
   - `brush_physics.build_calligraphy_stroke_plan(artwork: RawArtwork2D, brush_cfg: BrushConfig) -> StrokePlan`
   - `pipeline.build_portrait_artwork(img_bgr: np.ndarray, canvas_size_mm: tuple[float, float], cfg: PortraitConfig) -> RawArtwork2D`
   - `stroke_optimizer.optimize_stroke_order_tsp(artwork: RawArtwork2D, start_xy_mm: tuple[float, float] = (0.0, 0.0)) -> RawArtwork2D`
   - `trajectory_gen.plan_joint_trajectory(plan: StrokePlan, paper_cal: PaperFrameCalibration, robot_cfg: RobotConfig4R, dt_s: float = 0.004, interp_mode: InterpolationMode = InterpolationMode.CARTESIAN, ik_method: Literal["analytical", "dls"] = "analytical") -> JointTrajectory`
   - `profiles.sample_quintic_hermite(traj: JointTrajectory, query_t_s: float | np.ndarray) -> tuple[np.ndarray, np.ndarray, np.ndarray]` *(nội suy nhất quán `(q_ref, dq_ref, ddq_ref)` tại mọi thời điểm bất kỳ `2 ms` giữa các nút `4 ms`, giữ `(q[-1], 0, 0)` khi `t >= t_end`)*

4. **Mô phỏng & Kiểm chứng trên Blender 5.3 – Độc lập Phụ thuộc Ngoài (`src/robo_artist/blender_sim/`)**
   - `rig_builder.build_blender_4dof_rig(mesh_dir: Path, robot_yaml_data: dict[str, Any]) -> dict[str, Any]` *(chỉ dùng `bpy`, `mathutils`, `numpy`; import 5 `.STL`, dựng cây khớp cục bộ và tìm đỉnh chóp cọ thực tế `argmax_x` trên mesh `link4`)*
   - `rig_builder.verify_blender_mesh_tip_fk(rig_handles: dict[str, Any], test_q_rad: np.ndarray, expected_tip_xyz_m: np.ndarray, expected_axis_xyz: np.ndarray) -> float` *(quay từng khớp cục bộ & tư thế phối hợp $q_1 \neq 0$, đọc chóp cọ mesh qua `evaluated_get(depsgraph)`, trả về sai số lớn nhất `< 1e-5 m`)*
   - `animate_and_ink.apply_bundle_animation(rig_handles: dict[str, Any], bundle_npz_path: Path, fps: int = 60, ink_mode: Literal["progressive_curve", "progressive_texture"] = "progressive_curve") -> dict[str, float]` *(nạp `.npz` với `allow_pickle=False`, hiện dần nét mực đúng theo thời điểm tiếp xúc và trả về benchmark `(num_strokes, num_points, build_time_s, peak_vertices)`)*

5. **Mô phỏng Động lực học MuJoCo 500 Hz & Gói ROS2 Humble bên Linux (`simulation/` & `ros2_ws/src/robo_artist_ros2/`)**
   - `mujoco_runner.verify_mjcf_kinematics_and_statics(mjcf_path: Path, urdf_path: Path, robot_cfg: RobotConfig4R, test_q_rad: np.ndarray) -> dict[str, float]` *(đối chiếu chéo `FK` vs. `<site name="brush_tip"/>`, đối chiếu khối lượng/tâm khối/tensor quán tính URDF vs. MJCF, và đối chiếu mô-men giữ tĩnh chống trọng lực `qfrc_bias`)*
   - `virtual_canvas.VirtualInkCanvas.step_deposit(step_idx: int, dt_sim_s: float, p_act_paper_m: np.ndarray, brush_cfg: BrushConfig) -> bool`
   - `mujoco_runner.MujocoClosedLoopRunner.step_pd_2ms(step_idx: int) -> SimStepSample` *(gọi `sample_quintic_hermite` ở mốc $t_k = k \cdot 0.002\text{ s}$, tính $\tau = K_p(q_{\text{ref}} - q) + K_d(\dot{q}_{\text{ref}} - \dot{q}) + \text{qfrc\_bias}$, cập nhật `VirtualInkCanvas` bất biến theo `step_idx`)*
   - `robo_artist_ros2/planner_node.py` & `mujoco_sim_node.py` + `demo_mujoco_humble.launch.py`: nhận đủ `trajectory_msgs/JointTrajectory` ánh xạ theo `joint_names`, phát `/joint_states`, `/tcp_pose_actual`, `/virtual_paper/image` và `/ink_markers` lên RViz2.

---

### 3. Hai Câu hỏi Chốt Phạm vi để User Quyết định (Trước khi lập `TASKS.md`)

Về thiết kế kỹ thuật và interface liên module, **Antigravity và Codex đã thống nhất hoàn toàn**. Bạn xác nhận nhanh 2 lựa chọn nghiệm thu sau để chúng tôi chia việc vào `TASKS.md`:

1. **Phạm vi cam kết kiểm tra không va chạm trong báo cáo:**
   - **Phương án A (Khuyến nghị của Codex):** Kiểm tra và lập bảng khoảng hở nhỏ nhất (`min_clearance_mm` giữa các vỏ khâu và với mặt bàn/giá vẽ A4) **trên toàn bộ các quỹ đạo demo Thư pháp & Chân dung** (kể cả pha nhấc bút).
   - **Phương án B:** Bổ sung quét va chạm vét cạn trên toàn bộ lưới không gian khớp 4 chiều $(q_1, q_2, q_3, q_4)$.
2. **Cách hiển thị nét vẽ Chân dung (~1.000 nét) trong Blender 5.3:**
   - **Phương án A (Khuyến nghị của Codex):** Dùng **Texture mực tích lũy dần từ mẫu `250 Hz` trên mặt giấy A4** cho **Chân dung** (nhẹ, mượt, bắt trọn nét chấm ngắn và không lộ nét chưa vẽ), còn **Thư pháp** dùng **Curve 3D đa spline hiện dần theo thời gian** để quay cận cảnh nét cọ 3D.
   - **Phương án B:** Dùng Curve 3D hình học cho cả Chân dung lẫn Thư pháp.


> **[Quyết định của User]:** Đã xác nhận **Chốt Phương án A** cho cả 2 câu hỏi trên (chuyển sang triển khai tại `ai-team/TASKS.md`).
