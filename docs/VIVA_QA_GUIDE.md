# CẨM NANG BẢO VỆ VẤN ĐÁP ĐỒ ÁN LẬP TRÌNH ROBOT (VIVA Q&A GUIDE)

> Tài liệu tổng hợp **15 câu hỏi phản biện chuyên sâu** thường gặp từ Hội đồng chấm đồ án môn **Lập trình Robot**, kèm câu trả lời ngắn gọn, bám sát công thức toán học, số liệu thực nghiệm và mã nguồn thực tế của dự án.

---

## Phần A – Thiết kế Cơ khí, Bảng D-H & Động học 4-DOF

### Câu 1: Tại sao nhóm chọn cấu hình 4-DOF (`4R`) dáng Cobot UR5 thay vì robot SCARA hay 6-DOF cho bài toán viết thư pháp và vẽ chân dung?
- **Trả lời:**
  1. **Đủ bậc tự do chức năng tối thiểu cho cả bàn ngang lẫn giá nghiêng:** Viết thư pháp cần điều khiển đồng thời vị trí 3D $(x, y, z)$ (trong đó $z$ điều khiển độ nhấn cọ $\Delta z$ tạo nét thanh – nét đậm) **và** góc chúc thân bút $\phi$ so với mặt giấy. Robot 3-DOF không khóa được góc chúc bút $\phi$ (đầu cọ bị nghiêng theo tầm vươn), trong khi robot 6-DOF dư 2 bậc tự do (roll quanh trục bút tròn đối xứng và yaw ngang) làm tăng khối lượng cổ tay và độ phức tạp IK không cần thiết.
  2. **Ưu điểm dáng ống lệch tầng kiểu UR5 ($\sum d_Y = 0$):** `link2` lệch sang $+Y \in [37.5, 81.0]\text{ mm}$, `link3` lùi về $[4.8, 36.0]\text{ mm}$ và `link4` thu hoàn toàn về $Y = 0$ (với khe hở lắp ghép sạch $1.50\text{ mm}$ giữa các mặt đầu khớp). Nhờ đó khuỷu tay gập sâu tới $-155^\circ$ không tự cọ vỏ ống mà chóp cọ vẫn nằm đúng mặt phẳng hướng tâm của `joint_1`, cho phép giải **IK giải tích dạng đóng tức thì**.

### Câu 2: Trong thiết kế có $a_4 = 55\text{ mm}$ và chiều dài bút $\ell_{\text{tcp}} = 55\text{ mm}$. Làm sao đảm bảo không bị lỗi cộng đúp thành $165\text{ mm}$ giữa Python, Blender 5.3, URDF và MuJoCo?
- **Trả lời:**
  - Dự án khóa bất biến chống cộng đúp tại `RobotConfig4R` (`src/robo_artist/contracts.py`): `links[3].a_m = 0.055` chỉ tính từ tâm `joint_4` đến mặt bích kẹp bút, và `flange_to_tcp_x_m = +0.055` chỉ áp **đúng một lần duy nhất** sau mặt bích (`wrist_to_tcp_total_m = 0.110 m`).
  - Quan trọng hơn, bài kiểm thử trên **Blender 5.3** (`verify_blender_mesh_tip_fk`) **không dùng marker tự gắn**, mà đọc trực tiếp tâm các đỉnh mặt đầu chóp cọ cực trị (`argmax_x` tại $X = 110.0\text{ mm}$, bán kính $0.4\text{ mm}$) từ chính lưới `link4_wrist_brush.stl` qua `evaluated_get(depsgraph)` ở 50 tư thế khớp ngẫu nhiên ($q_1 \neq 0$), xác nhận sai số khớp với `forward_kinematics(q)` nhỏ hơn $0.001\text{ mm}$ (ngưỡng yêu cầu $< 0.01\text{ mm}$).

### Câu 3: Tại sao trong `URDF`, `MJCF` và `Blender 5.3`, trục quay của `joint_2, joint_3, joint_4` lại khai báo là `(0, -1, 0)` thay vì `(0, 0, 1)` như bảng D-H chuẩn?
- **Trả lời:**
  - Trong chuẩn Standard D-H, sau khâu 1 có góc xoắn $\alpha_1 = +\pi/2$, trục $+Z_1$ của khung D-H hướng theo $[\sin q_1, -\cos q_1, 0]^T$, tức là ngược chiều với trục $+Y_{\text{CAD}}$ của bản vẽ 3D Fusion 360 khi $q_1 = 0$ ($+Y_{\text{CAD}} = [0, 1, 0]^T$, $-Y_{\text{CAD}} = [0, -1, 0]^T = +Z_1$).
  - Vì 5 file `.STL` được xuất trực tiếp trong hệ trục vật rắn CAD gốc khớp gần ($+X$ dọc ống, $+Y$ dọc chốt ngang, $+Z$ hướng lên), phép quay $+\Delta q_i$ quanh $+Z_{i-1}$ của bảng D-H tương đương chính xác toán học với phép quay $+\Delta q_i$ quanh trục cục bộ $(0, -1, 0)$ (hay $\text{Rot}_Y(-q_i)$ trong Euler `XYZ`). Hàm `dh_model.mesh_frames` chứng minh tường minh đẳng thức này qua phép biến đổi $R_{\text{undo}} = R_x(-\pi/2)$.

### Câu 4: Khi đặt tờ giấy A4 nghiêng $20^\circ$ trên giá vẽ, cánh tay 4-DOF có giữ được cây bút vuông góc hoàn toàn với mặt giấy ở mọi góc tờ giấy không?
- **Trả lời:**
  - **Không vuông góc 3D tuyệt đối tại các điểm lệch trục $Y \neq 0$, và đây là bản chất hình học của cơ cấu 4R!** Trên bàn ngang $0^\circ$, pháp tuyến mặt giấy là $[0, 0, -1]^T$ song song trục quay đế $Z_0$, nên chỉ cần $\phi = -\pi/2$ là cây cọ vuông góc tuyệt đối ở mọi điểm A4 dù $q_1$ xoay đi đâu.
  - Khi giấy nghiêng $20^\circ$ quanh cạnh gần, pháp tuyến $-\hat{e}_z$ có thành phần ngang cố định theo $+X_0$. Khi $q_1 \neq 0$, mặt phẳng chứa cánh tay xoay theo góc $\psi = \operatorname{atan2}(y, x)$, còn cơ cấu 4R không có khớp lắc cổ tay ngang (*wrist roll/yaw*). Do đó hàm `waypoint_paper_to_task4d` thực hiện **phép chiếu trực giao vector pháp tuyến âm vào mặt phẳng hướng tâm của cánh tay**: $\phi_{\text{ref}} = \operatorname{atan2}(n_z, n_x \cos\psi + n_y \sin\psi)$, giúp tối thiểu hóa góc lệch pháp tuyến ở mọi vị trí trên giá nghiêng $20^\circ$.

### Câu 5: Các cấu hình suy biến (`Singularities`) của cánh tay 4R này nằm ở đâu và hệ thống phòng tránh như thế nào?
- **Trả lời:**
  - Từ định thức Jacobian tác vụ $4\times 4$: $|\det J(q)| = a_2 a_3 |\rho(q)\sin q_3|$, có đúng 2 họ suy biến:
    1. **Suy biến vai ($\rho = 0$):** Đầu cọ nằm thẳng trên trục quay `joint_1`. Đã loại trừ hoàn toàn vì cạnh gần của tờ giấy A4 đặt cách tâm đế $x_{\min} = 175\text{ mm} \gg 0$.
    2. **Suy biến khuỷu ($q_3 = 0^\circ$ hoặc $\pm 180^\circ$):** Cánh tay duỗi thẳng hết cỡ hoặc gập chập đôi. Đã loại trừ bằng giới hạn khớp $q_3 \in [-155^\circ, -10^\circ]$ kết hợp hàm quét lưới `validate_canvas_feasibility` kiểm tra $\sigma_{\min}(J) > 0.015$ trên toàn bộ 315 điểm lưới khổ A4 ở cả 3 cao độ $(-4, 0, +15)\text{ mm}$.

### Câu 6: Tại sao dự án hiện thực đồng thời cả 2 bộ giải `solve_ik_analytical_4r` và `solve_ik_dls_4r`?
- **Trả lời:**
  - **Nghiệm giải tích (`Analytical 4R`):** Tốc độ cực nhanh ($\sim\mu\text{s}$), chính xác tới cấp số chấm động ($\sim 10^{-16}\text{ m}$) và khóa chắc chắn nhánh **Khuỷu trên (`Elbow-Up`)**, dùng làm bộ giải chính trong quy hoạch quỹ đạo.
  - **Nghiệm số Jacobian có cản (`Damped Least Squares – DLS`):** Dùng để đối chứng chéo ma trận Jacobian $J(q)$ (nếu $J(q)$ lập sai dấu đạo hàm, DLS sẽ không hội tụ về nghiệm của Analytical!) và minh họa phương pháp khử suy biến bằng hệ số cản $\lambda$ trong giáo trình Lập trình Robot. Biểu đồ `fig04` chứng minh hai bộ giải trùng khớp tới sai lệch cỡ $0.0\text{ mrad}$.

---

## Phần B – Pipeline Nghệ thuật, Quy hoạch Quỹ đạo & Kiểm chứng Va chạm

### Câu 7: Tại sao Chân dung dùng tối ưu `TSP + 2-Opt` còn Thư pháp lại cấm tuyệt đối chạy `TSP`?
- **Trả lời:**
  - Trong **Thư pháp**, thứ tự nét (*bút thuận*: ngang trước sổ sau, phẩy trước mác sau, trên trước dưới sau) và chiều đi của từng nét (*Khởi bút $\to$ Hành bút $\to$ Vẩy bút*) quyết định hồn chữ và cấu trúc giao nét (ví dụ chữ `t`, `đ`, `Tâm`). Do đó `RawArtwork2D` bật cứng `lock_stroke_order = True` và `lock_direction = True`.
  - Ngược lại, **Chân dung** gồm hàng trăm nét biên `Canny` và nét đánh bóng `Cross-hatching` độc lập, độ sâu bút không đổi ($0.3\text{ mm}$). Bật `Bidirectional Nearest-Neighbor + 2-Opt` (cho phép đảo chiều vẽ từng đoạn hở) giúp giảm hơn $60\%\text{–}75\%$ quãng đường nhấc bút chạy không mà bức tranh cuối hoàn toàn bất biến.

### Câu 8: Nếu người dùng nhập một chữ ngoài bộ mẫu `.svg` (chạy qua nhánh fallback Font `.ttf`), thứ tự nét có chuẩn bút thuận thư pháp không?
- **Trả lời:**
  - **Không cam kết bút thuận chuẩn cho `.ttf`, và hệ thống gắn cờ minh bạch `OrderProvenance.ESTIMATED_TTF`!** Font `.ttf` chỉ lưu đường bao đóng (*closed Bézier outlines*), không lưu lịch sử viết. Khi dùng nhánh fallback (`extract_from_ttf_fallback`), thuật toán dùng trục trung tuyến Zhang–Suen + biến đổi khoảng cách Euclid (`EDT`) để khôi phục chính xác **hình dáng tâm nét và độ dày thanh – đậm**, nối trơn qua ngã tư giao nhau theo góc tiếp tuyến $< 35^\circ$, còn thứ tự nét chỉ là sắp xếp heuristic từ trên xuống dưới, trái sang phải. Muốn chuẩn bút thuận 100% phải dùng bộ `.svg` tách nét (`CURATED_SVG`) hoặc vẽ tay trực tiếp (`LIVE_HANDWRITING`).

### Câu 9: Tại sao khi vẽ trên mặt phẳng giấy phải nội suy trong Không gian Tác vụ Đề-các (`Cartesian`) thay vì Không gian Khớp (`Joint-space`)?
- **Trả lời:**
  - Nội suy đa thức trực tiếp trên góc khớp $q(t) = q_0 + s(t)(q_1 - q_0)$ làm đầu bút di chuyển theo **cung cong phi tuyến** trong không gian 3D (độ võng sagitta làm ngòi cọ lúc ấn lún quá sâu rách giấy, lúc nhấc hổng khỏi mặt giấy làm đứt nét).
  - Nội suy Đề-các giữ đầu cọ đi thẳng tuyệt đối trên mặt phẳng $\{Paper\}$ và giữ mặt phẳng nhấc bút song song mặt giấy (`paper_z >= safe_z_m`). Đồ thị đối chứng `fig04` trong báo cáo trực quan hóa rõ độ võng trục $Z$ của nội suy khớp so với nội suy Đề-các.

### Câu 10: Làm sao đảm bảo quỹ đạo `250 Hz` không vượt giới hạn vận tốc/gia tốc khớp ở các điểm giữa hai mẫu `4 ms`, và không va chạm bàn hay tự va chạm vỏ khâu?
- **Trả lời:**
  1. **Bao lồi Bézier bậc 5 (`trajectory_gen.py`):** Trên mỗi khoảng `4 ms`, 6 điểm kiểm soát Bernstein của đoạn Hermite bậc 5 được tính trực tiếp. Nhờ tính chất bao lồi của đa thức Bernstein, cực trị của $q(t), \dot{q}(t), \ddot{q}(t)$ trên toàn đoạn liên tục $[t_k, t_{k+1}]$ bị chặn chặt bởi các điểm kiểm soát; nếu vượt $\dot{q}_{\max}$ hoặc $\ddot{q}_{\max}$, bộ lập lịch tự động kéo giãn thời gian đoạn $T$ cho tới khi đạt chuẩn.
  2. **Kiểm chứng khoảng hở quét liên tục bằng GJK (`clearance.py`):** Dọc toàn bộ quỹ đạo demo (kể cả pha nhấc bút), thuật toán chia đôi đệ quy đường cong Bézier và chạy GJK trên bao lồi 5 file `.STL`, chứng nhận cận dưới khoảng hở thực tế: Thư pháp `"Tâm"` đạt $\ge 9.69\text{ mm}$, Chân dung đạt $\ge 9.75\text{ mm}$ (`0` va chạm).

---

## Phần C – Mô phỏng Blender 5.3, MuJoCo 500 Hz & Kiến trúc Đa Môi trường

### Câu 11: Tại sao trong Blender 5.3, Thư pháp dùng đối tượng `Curve 3D` hiện dần còn Chân dung (~1.000 nét) lại dùng `Texture` mặt giấy A4?
- **Trả lời:**
  - **Thư pháp (`progressive_curve`):** Chỉ có ít nét nhưng biến thiên bề rộng lớn ($0.8 \to 6.5\text{ mm}$) và cần quay cận cảnh 3D đầu lông cọ tiếp giấy. Dùng 1 đối tượng `Curve` đa spline (`radius` theo $\Delta z$, thuộc tính `tilt` lưu mốc thời gian tiếp xúc `250 Hz`) kết hợp **Geometry Nodes** xóa các điểm có $t_{\text{contact}} > t_{\text{frame}}$ cho hình khối mực nổi sắc nét ở mọi góc máy mà tuyệt đối không lộ nét tương lai.
  - **Chân dung (`progressive_texture`):** Có tới hàng trăm – hàng nghìn nét mảnh ($0.5\text{ mm}$). Tích lũy mẫu tiếp xúc `250 Hz` thành bản đồ thời gian chạm mực đầu tiên `first_ink_time_s` trên Texture khổ A4 (`1050 x 1485 px`), ngắt nét tức thì mỗi lần nhấc bút, giúp dựng 1.200 nét chỉ trong vài chục mili-giây với đúng `4` đỉnh mặt giấy và bắt trọn cả các nét chấm ngắn nằm lọt giữa hai khung hình `60 FPS`.

### Câu 12: Tại sao script chạy trong Blender 5.3 không bị lỗi thiếu thư viện `scipy` hay `opencv` của môi trường ngoài?
- **Trả lời:**
  - Nhờ kiến trúc tách biệt qua gói trung gian **`TrajectoryBundle` (`.npz` + `.json`)**: toàn bộ xử lý ảnh OpenCV, SciPy và quy hoạch quỹ đạo chạy trước thành mảng số thuần túy `.npz` lưu không dùng `pickle` (`allow_pickle=False`). Gói `src/robo_artist/blender_sim/` được thiết kế chỉ gọi thư viện chuẩn Python, `numpy`, `bpy` và `mathutils` có sẵn trong Python nhúng của Blender 5.3, đã được kiểm thử tự động từ thư mục làm việc bên ngoài repo.

### Câu 13: Khi đưa sang Linux chạy MuJoCo ở `500 Hz` (`2 ms`) từ gói quỹ đạo `250 Hz` (`4 ms`), tại sao không giữ bậc thang (`Zero-Order Hold`) mà phải nội suy Quintic Hermite?
- **Trả lời:**
  - Nếu giữ vị trí bậc thang $q_{\text{ref}}$ trong `4 ms` nhưng vẫn cấp vận tốc đặt $\dot{q}_{\text{ref}} \neq 0$, tại mốc lẻ `2 ms` hai đầu vào $(q_{\text{ref}}, \dot{q}_{\text{ref}})$ của bộ điều khiển PD mâu thuẫn nhau, gây xung mô-men tần số `250 Hz` làm rung đầu bút.
  - Nội suy **Quintic Hermite** (`sample_quintic_hermite`) tái tạo chính xác cùng đa thức bậc 5 nối $(q_i, \dot{q}_i, \ddot{q}_i) \to (q_{i+1}, \dot{q}_{i+1}, \ddot{q}_{i+1})$, đảm bảo $q_{\text{ref}}(t)$ khả vi trơn lớp $C^2$ tại mọi mốc `2 ms`.

### Câu 14: Vai trò của thành phần bù `data.qfrc_bias` trong luật điều khiển $\tau = K_p e + K_d \dot{e} + \text{qfrc\_bias}$ trên MuJoCo là gì?
- **Trả lời:**
  - Khi cánh tay vươn xa tới mép trên tờ A4 ($x \approx 0.385\text{ m}$), trọng lượng của `link2` ($1.10\text{ kg}$), `link3` ($0.49\text{ kg}$) và `link4` tạo mô-men trì xuống rất lớn lên khớp vai `joint_2`. Nếu chỉ dùng PD thuần túy, cánh tay sẽ bị sệ tĩnh $\Delta z = \tau_{\text{gravity}} / K_p$, làm cọ ấn quá sâu hoặc quệt giấy khi nhấc bút.
  - Cộng bù trực tiếp `data.qfrc_bias` ($= C(q, \dot{q})\dot{q} + g(q)$) khử hoàn toàn trọng lực và lực quán tính Coriolis, giúp bộ PD chỉ cần xử lý sai số bám động nhỏ với hệ số khuếch đại vừa phải, giữ $\text{RMSE} < 0.5\text{ mm}$.

### Câu 15: Làm thế nào hệ thống đảm bảo khi phát mô phỏng ở tốc độ thường `1x` và tua nhanh `10x` trên ROS2 Humble / MuJoCo đều cho ra bức tranh mực cuối giống hệt nhau 100%?
- **Trả lời:**
  - Mực được lắng đọng vào `VirtualInkCanvas` (`Master Buffer 2100 x 2970 px`) ở **mọi bước tích phân vật lý cố định `step_idx` ($\Delta t_{\text{sim}} = 2\text{ ms}$)** bên trong vòng lặp vật lý, hoàn toàn độc lập với tốc độ vẽ lên màn hình hay tốc độ publish ảnh preview (`preview_rgb` chỉ lấy mẫu giảm tải $\le 25\text{ Hz}$). Khi tua `10x`, vòng lặp chạy 10 bước vật lý `2 ms` liên tiếp trước mỗi lần cập nhật giao diện, nên chuỗi trạng thái vật lý và ma trận mực gốc `master` bất biến tuyệt đối theo `step_idx`.
