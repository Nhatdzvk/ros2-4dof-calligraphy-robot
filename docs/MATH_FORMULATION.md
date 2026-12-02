# CƠ SỞ TOÁN HỌC & THUẬT TOÁN HỆ THỐNG ROBOT 4-DOF VIẾT THƯ PHÁP – VẼ CHÂN DUNG

> **Tài liệu kỹ thuật phục vụ Báo cáo Đồ án & Bảo vệ Vấn đáp môn Lập trình Robot**  
> **Đối tượng cơ khí:** Cánh tay Cobot 4 bậc tự do cấu hình `4R` dáng UR5 (`cobot_4dof_ur5_style`)  
> **Hệ đơn vị chuẩn:** Toàn bộ công thức động học, quy hoạch và động lực học tính trong hệ **SI (`m`, `rad`, `s`, `kg`, `kg·m²`)**; lớp trích xuất nét 2D đầu vào tính theo **`mm`** và chuyển sang **`m`** ngay tại `StrokePlan`.

---

## 1. Cấu trúc Hình học Cobot 4R & Bảng Tham số Denavit–Hartenberg Chuẩn

### 1.1. Triết lý bố trí lệch tâm ống kiểu UR5 có tổng độ lệch ngang bằng không ($\sum d_Y = 0$)

Để tránh va chạm tự thân giữa các vỏ khâu khi gập khuỷu sâu mà vẫn giữ cho **đầu lông cọ (TCP)** nằm chính xác trên mặt phẳng đứng chứa tia hướng tâm của khớp đế $q_1$, các khâu được thiết kế lệch tầng dọc trục khớp $Y_{\text{CAD}}$ rồi thu hồi hoàn toàn về mặt phẳng $Y = 0$ ở cổ tay:

- **Khâu đế (`base_link`):** Cố định trên mặt bàn $Z_0 = 0$, tâm mặt bích vai tại cao độ $d_1 = 0.120\text{ m}$.
- **Khâu 1 (`link1_shoulder`):** Quay quanh trục đứng $+Z_0$ góc $q_1 \in [-165^\circ, +165^\circ]$.
- **Khâu 2 (`link2_upper_arm`):** Chiều dài tâm khớp $a_2 = 0.250\text{ m}$, miền bao ngang $Y_{\text{CAD}} \in [+37.50, +81.00]\text{ mm}$.
- **Khâu 3 (`link3_forearm`):** Chiều dài tâm khớp $a_3 = 0.220\text{ m}$, miền bao ngang thực đo từ `.STL` là $Y_{\text{CAD}} \in [+4.80, +36.00]\text{ mm}$ (tạo khe hở lắp ghép sạch $37.50 - 36.00 = 1.50\text{ mm}$ với `link2`).
- **Khâu 4 & Cọ (`link4_wrist_brush`):** Thu về tâm $Y_{\text{CAD}} \in [-13.00, +10.00]\text{ mm}$ (khe hở sạch $4.80 - 3.30 = 1.50\text{ mm}$ ở cổ lắp ghép), đỉnh chóp cọ nằm đúng tại $Y_{\text{CAD}} = 0,\; Z_{\text{CAD}} = 0$.

### 1.2. Quy tắc chống cộng đúp chiều dài công cụ (`Anti-Double-Counting Invariant`)

Khoảng cách từ tâm khớp cổ tay $O_4$ (`joint_4`) tới đỉnh chóp lông cọ là $L_4 = 0.110\text{ m}$, được tách minh bạch thành 2 phần không chồng lấn trong `configs/robot_4dof_dh.yaml` và `dh_model.py`:
1. Chiều dài khâu 4 trong bảng D-H (từ tâm khớp 4 đến mặt bích kẹp bút): $a_4 = 0.055\text{ m}$.
2. Độ dịch chuyển dọc trục công cụ $+X_4$ từ mặt bích tới chóp lông cọ: $\ell_{\text{tcp}} = \text{flange\_to\_tcp\_x\_m} = +0.055\text{ m}$.

$$L_4 = a_4 + \ell_{\text{tcp}} = 0.055 + 0.055 = 0.110\text{ m}$$

### 1.3. Bảng tham số Standard D-H (`configs/robot_4dof_dh.yaml`)

| Khớp $i$ | Tên khớp | $\theta_i$ (rad) | $d_i$ (m) | $a_i$ (m) | $\alpha_i$ (rad) | Giới hạn khớp $[q_{i,\min}, q_{i,\max}]$ | $\dot{q}_{\max}$ (rad/s) | $\ddot{q}_{\max}$ (rad/s²) |
| :---: | :--- | :---: | :---: | :---: | :---: | :---: | :---: | :---: |
| **1** | `joint_1` | $q_1$ | $0.120$ | $0.000$ | $+\pi/2$ | $[-165^\circ, +165^\circ]$ | $2.5$ | $8.0$ |
| **2** | `joint_2` | $q_2$ | $0.000$ | $0.250$ | $0$ | $[-15^\circ, +135^\circ]$ | $2.5$ | $8.0$ |
| **3** | `joint_3` | $q_3$ | $0.000$ | $0.220$ | $0$ | $[-155^\circ, -10^\circ]$ | $2.5$ | $8.0$ |
| **4** | `joint_4` | $q_4$ | $0.000$ | $0.055$ | $0$ | $[-120^\circ, +120^\circ]$ | $2.5$ | $8.0$ |

> **Liên hệ giữa khung D-H cuối khâu và khung `.STL` gốc khớp (`dh_model.mesh_frames`):**  
> Năm file `.STL` đặt gốc tại tâm khớp đầu gần (*proximal joint*), trục $+X$ dọc thân ống, trục $+Y$ dọc trục chốt khớp ngang. Khi chuyển từ khung D-H chuẩn ${}^0T_i$ sang khung vật rắn CAD ${}^0T_{\text{CAD},i}$, ta lùi dọc $-X_i$ một đoạn $a_i$ và nhân phải ma trận hoán trục $R_{\text{undo}} = R_x(-\pi/2)$. Do đó, trong `URDF`, `MJCF` và `Blender 5.3`, `joint_1` quay quanh $(0, 0, +1)$ và `joint_2, joint_3, joint_4` quay quanh $(0, -1, 0)$ (tức $\text{Rot}_Y(-q_i)$).

---

## 2. Động học Thuận (`Forward Kinematics`)

Ma trận biến đổi thuần nhất Standard D-H của khâu $i$ là:

$${}^{i-1}T_i(q_i) = \begin{bmatrix}
\cos\theta_i & -\sin\theta_i\cos\alpha_i & \sin\theta_i\sin\alpha_i & a_i\cos\theta_i \\
\sin\theta_i & \cos\theta_i\cos\alpha_i & -\cos\theta_i\sin\alpha_i & a_i\sin\theta_i \\
0 & \sin\alpha_i & \cos\alpha_i & d_i \\
0 & 0 & 0 & 1
\end{bmatrix}$$

Tư thế mặt bích và tư thế đầu bút (TCP) trong hệ tọa độ Đế $\{0\}$ là:

$${}^0T_{\text{flange}}(q) = {}^0T_1(q_1)\,{}^1T_2(q_2)\,{}^2T_3(q_3)\,{}^3T_4(q_4), \qquad {}^0T_{\text{tcp}}(q) = {}^0T_{\text{flange}}(q)\,\operatorname{Trans}_x(\ell_{\text{tcp}})$$

Đặt $q_{23} = q_2 + q_3$ và góc chúc cọ trong mặt phẳng cánh tay $\phi = q_2 + q_3 + q_4$. Bán kính vươn ngang $\rho(q)$ và tọa độ đầu cọ $p_{\text{tcp}} = [x, y, z]^T$ viết tường minh dưới dạng đóng:

$$\rho(q) = a_2 \cos q_2 + a_3 \cos q_{23} + L_4 \cos\phi$$

$$\begin{cases}
x(q) = \cos q_1 \left(a_2 \cos q_2 + a_3 \cos q_{23} + L_4 \cos\phi\right) \\
y(q) = \sin q_1 \left(a_2 \cos q_2 + a_3 \cos q_{23} + L_4 \cos\phi\right) \\
z(q) = d_1 + a_2 \sin q_2 + a_3 \sin q_{23} + L_4 \sin\phi \\
\phi(q) = q_2 + q_3 + q_4
\end{cases}$$

Trục dọc thân bút (hướng từ cán xuống ngòi cọ) trùng với cột thứ nhất của ${}^0R_{\text{tcp}}$:

$$\hat{u}_{\text{brush}}(q) = \begin{bmatrix} \cos q_1 \cos\phi \\ \sin q_1 \cos\phi \\ \sin\phi \end{bmatrix}$$

Khi $\phi = -\pi/2$, ta có $\hat{u}_{\text{brush}} = [0, 0, -1]^T$ (cây cọ vuông góc tuyệt đối với mặt bàn ngang, không phụ thuộc góc xoay đế $q_1$).

---

## 3. Hiệu chuẩn Mặt phẳng Giấy 3 Điểm & Phép chiếu Góc Chúc Cọ $\phi$

Từ 3 điểm chuẩn thực đo trong hệ $\{0\}$ trên tờ giấy A4: gốc góc dưới-trái $P_0$, điểm trên cạnh ngang $P_x$, và điểm trên cạnh dọc $P_y$, hàm `calibrate_paper_frame` trực chuẩn hóa Gram–Schmidt để tạo ma trận ${}^0T_{\text{paper}} \in SE(3)$:

$$\hat{e}_x = \frac{P_x - P_0}{\|P_x - P_0\|_2}, \qquad \hat{e}_z = \frac{(P_x - P_0) \times (P_y - P_0)}{\|(P_x - P_0) \times (P_y - P_0)\|_2}, \qquad \hat{e}_y = \hat{e}_z \times \hat{e}_x$$

$${}^0T_{\text{paper}} = \begin{bmatrix} \hat{e}_x & \hat{e}_y & \hat{e}_z & P_0 \\ 0 & 0 & 0 & 1 \end{bmatrix}$$

Với một điểm mục tiêu ${}^{\text{paper}}p = [u, v, z_p]^T$ trên giấy ($z_p \le 0$ khi lông cọ ép xuống mặt giấy độ sâu $\Delta z = -z_p$, $z_p > 0$ khi nhấc bút), tọa độ trong hệ Đế là:

$${}^0p = P_0 + u\hat{e}_x + v\hat{e}_y + z_p\hat{e}_z$$

Vì cơ cấu `4R` chỉ điều khiển góc chúc $\phi$ nằm trong mặt phẳng hướng tâm đi qua tia $\psi = \operatorname{atan2}(y, x)$, vector pháp tuyến âm $-\hat{e}_z = [n_x, n_y, n_z]^T$ (hướng cắm vào mặt giấy) được chiếu vào mặt phẳng cánh tay để thu góc đặt khả thi tốt nhất (`waypoint_paper_to_task4d`):

$$n_r = n_x \cos\psi + n_y \sin\psi, \qquad \phi_{\text{ref}} = \operatorname{atan2}(n_z, n_r) + \Delta\phi_{\text{offset}}$$

- Trên **bàn ngang $0^\circ$**: $-\hat{e}_z = [0, 0, -1]^T \implies n_r = 0, n_z = -1 \implies \phi_{\text{ref}} = -\pi/2$ (vuông góc tuyệt đối tại mọi điểm A4).
- Trên **giá vẽ nghiêng $20^\circ$**: $\phi_{\text{ref}}$ tự động điều chỉnh mượt theo góc phương vị $\psi$ để giữ thân bút bám sát pháp tuyến giá vẽ nhất trong không gian 4 bậc tự do.

---

## 4. Động học Nghịch Giải tích (`Analytical 4R IK`) & Ma trận Jacobian $4\times 4$

### 4.1. Nghiệm đóng tách cổ tay khóa nhánh Khuỷu trên (`Elbow-Up`)

Cho mục tiêu tác vụ 4 chiều $x_{\text{task}} = [x, y, z, \phi]^T$:
1. **Góc xoay đế:** Với nhánh hướng ra phía trước ($\rho = \sqrt{x^2 + y^2}$), $q_1 = \operatorname{atan2}(y, x)$ (hàm `solve_ik_analytical_4r` xét tổng quát cả nhánh đối xứng $\psi + \pi$ rồi lọc nghiêm ngặt theo giới hạn khớp).
2. **Tách tâm khớp cổ tay $O_4$:**
   $$r_w = \rho - L_4 \cos\phi, \qquad z_w = z - d_1 - L_4 \sin\phi$$
3. **Góc khuỷu $q_3$ (Định lý hàm số Cosin):**
   $$c_3 = \frac{r_w^2 + z_w^2 - a_2^2 - a_3^2}{2 a_2 a_3}$$
   Điều kiện tồn tại nghiệm hình học là $|c_3| \le 1$. Để tránh va chạm mặt bàn và duy trì tư thế cọ từ trên xuống, ta khóa **nhánh khuỷu trên (`elbow_up = True`, $q_3 < 0$)**:
   $$q_3 = -\arccos\big(\operatorname{clip}(c_3, -1, 1)\big)$$
4. **Góc vai $q_2$ và góc cổ tay $q_4$:**
   $$q_2 = \operatorname{atan2}(z_w, r_w) - \operatorname{atan2}(a_3 \sin q_3,\; a_2 + a_3 \cos q_3), \qquad q_4 = \phi - q_2 - q_3$$

### 4.2. Ma trận Jacobian Tác vụ $4\times 4$, Độ linh hoạt Yoshikawa & Nghiệm số DLS

Đạo hàm vận tốc tác vụ $\dot{x}_{\text{task}} = [\dot{x}, \dot{y}, \dot{z}, \dot{\phi}]^T = J(q)\dot{q}$ cho ma trận vuông $J(q) \in \mathbb{R}^{4\times 4}$ (`jacobian.py`):

$$J(q) = \begin{bmatrix}
z_{0} \times (p_{\text{tcp}} - p_0) & z_{1} \times (p_{\text{tcp}} - p_1) & z_{2} \times (p_{\text{tcp}} - p_2) & z_{3} \times (p_{\text{tcp}} - p_3) \\
0 & 1 & 1 & 1
\end{bmatrix}$$

Từ khai triển giá trị suy biến $J(q) = U \Sigma V^T$ với $\sigma_1 \ge \sigma_2 \ge \sigma_3 \ge \sigma_4 \ge 0$:
- **Chỉ số linh hoạt Yoshikawa:** $\mu(q) = \prod_{i=1}^4 \sigma_i = |\det J(q)| = a_2 a_3 |\rho(q) \sin q_3|$.
- **Điều kiện suy biến (`Singularities`):** $\det J(q) = 0 \iff \rho(q) = 0$ *(suy biến trục vai đứng)* hoặc $\sin q_3 = 0 \iff q_3 \in \{0, \pm\pi\}$ *(duỗi thẳng hết tầm hoặc gập sát khuỷu — đã bị loại trừ hoàn toàn bởi miền giới hạn $q_3 \in [-155^\circ, -10^\circ]$ và khoảng đặt giấy $x \ge 0.175\text{ m}$)*.
- **Động học nghịch Bình phương Tối thiểu Có Cản (`Damped Least Squares – DLS`):** Dùng để đối chứng độc lập với nghiệm giải tích:
  $$\Delta q_k = J(q_k)^T \left(J(q_k) J(q_k)^T + \lambda^2 I_4\right)^{-1} e_k$$

---

## 5. Mô hình Cọ Đàn hồi Hình nón & Tối ưu Thứ tự Nét (`TSP + 2-Opt`)

### 5.1. Quan hệ phi tuyến Độ rộng nét – Độ lún cọ $w \leftrightarrow \Delta z$

Đầu lông cọ mềm hình nón khi tiếp xúc giấy ($z_p = -\Delta z \le 0$, $\Delta z \in [0, \Delta z_{\max}]$) biến dạng đàn hồi theo hàm lũy thừa (`brush_physics.py`, `configs/brush_and_pen.yaml`):

$$w(\Delta z) = \operatorname{clip}\!\left(w_{\min} + k (\Delta z)^\gamma,\; w_{\min},\; w_{\max}\right), \qquad \Delta z(w) = \left(\frac{\operatorname{clip}(w, w_{\min}, w_{\max}) - w_{\min}}{k}\right)^{1/\gamma}$$

với $w_{\min} = 0.8\text{ mm}$, $w_{\max} = 6.5\text{ mm}$, $\Delta z_{\max} = 4.0\text{ mm}$, $\gamma = 0.85$, $k = 0.62248225\text{ m}^{1-\gamma}$. Mỗi nét thư pháp được tổng hợp qua **4 pha bút pháp**: *Khởi bút* (hạ xiên từ $+z_{\text{safe}}$) $\to$ *Hành bút* (điều biến $\Delta z(s)$) $\to$ *Chuyển bút* (hãm tốc theo độ cong $\kappa(s)$) $\to$ *Thu/Vẩy bút* (vuốt nhọn về $w_{\min}$ rồi nhấc lên $+z_{\text{safe}}$).

### 5.2. Rút gọn Ramer–Douglas–Peucker (`RDP`) & Quy hoạch Đường đi hở `Bidirectional TSP + 2-Opt`

- Với **Thư pháp (`ArtMode.CALLIGRAPHY`)**: cờ `lock_stroke_order = True` và `lock_direction = True` khóa cứng thứ tự bút thuận truyền thống.
- Với **Chân dung (`ArtMode.PORTRAIT`)**: các chuỗi biên `Canny` và nét đánh bóng `Cross-hatching` ($45^\circ, -45^\circ, 0^\circ$) được rút gọn bằng `RDP` ($\varepsilon = 0.30\text{ mm}$) rồi tối ưu quãng đường nhấc bút chạy không bằng **Thuật toán Tham lam Láng giềng Gần nhất Hai chiều (`Bidirectional Nearest-Neighbor`) kết hợp Đảo đoạn cục bộ `2-Opt`** (`stroke_optimizer.py`):
  $$J_{\text{air}}(\pi, \sigma) = \|p_{\text{entry}}(\pi_1, \sigma_1) - p_0\|_2 + \sum_{k=1}^{M-1} \|p_{\text{entry}}(\pi_{k+1}, \sigma_{k+1}) - p_{\text{exit}}(\pi_k, \sigma_k)\|_2$$
  trong đó $\sigma_k \in \{+1, -1\}$ cho phép vẽ xuôi hoặc ngược từng nét hở. Trên bức `sample_portrait.png`, thuật toán cắt giảm mạnh tổng hành trình chạy không trên không mà không làm thay đổi hình học bất kỳ nét vẽ nào.

---

## 6. Quy hoạch Quỹ đạo `250 Hz`, Bao lồi Bézier & Kiểm chứng Khoảng hở GJK

### 6.1. Luật thời gian bậc 5 (`Quintic`), Giới hạn Gia tốc Hướng tâm & Kéo giãn Thời gian Tự động

Mỗi đoạn giữa hai nút liên tiếp được tham số hóa bằng đa thức bậc 5 dừng-đến-dừng ($u = t/T \in [0, 1]$) để vận tốc và gia tốc liên tục tại mọi đầu mút:

$$s(u) = 10u^3 - 15u^4 + 6u^5, \qquad \dot{s}(t) = \frac{30u^2(1-u)^2}{T}, \qquad \ddot{s}(t) = \frac{60u(1-u)(1-2u)}{T^2}$$

Tại các khúc cua có độ cong rời rạc Menger $\kappa_i = \frac{2\|a \times b\|}{\|a\|\,\|b\|\,\|a+b\|}$, vận tốc Đề-các bị kẹp bởi gia tốc ngang cực đại $a_{\text{lat},\max}$ để chống rung lắc đầu cọ:

$$v_{\text{cap}, i} = \min\!\left(v_{\text{nom}},\; \sqrt{\frac{a_{\text{lat},\max}}{\kappa_i}}\right)$$

Vận tốc và gia tốc khớp trong nội suy Đề-các được giải chính xác (không xấp xỉ sai phân lùi gây trễ pha):

$$\dot{q} = J(q)^{-1}\dot{x}_{\text{task}}, \qquad \ddot{q} = J(q)^{-1}\!\left(\ddot{x}_{\text{task}} - \dot{J}(q, \dot{q})\dot{q}\right)$$

Trên mỗi bước mẫu $\Delta t = 4\text{ ms}$ (`250 Hz`), 6 điểm kiểm soát Bernstein $(B_0, \dots, B_5)$ của đường cong **Bézier bậc 5** tương đương được dựng trực tiếp (`hermite_controls`). Nhờ **tính chất bao lồi của cơ sở Bernstein**, nếu toàn bộ điểm kiểm soát đạo hàm thỏa mãn $|\dot{B}_j| \le \dot{q}_{\max}$ và $|\ddot{B}_j| \le \ddot{q}_{\max}$ (nếu vượt, thời gian đoạn $T$ được kéo giãn tự động theo hệ số $\alpha > 1$), thì **mọi thời điểm liên tục giữa hai mẫu (bao gồm cả bộ điều khiển `500 Hz`) đều được chứng minh toán học nằm trong giới hạn cơ khí**.

### 6.2. Kiểm chứng Khoảng hở Liên tục dọc Quỹ đạo bằng Chia đôi Bézier & GJK (`clearance.py`)

Thay vì chỉ kiểm tra tại các mẫu rời rạc `4 ms`, hàm `audit_trajectory_clearance` tính cận trên độ dịch chuyển vỏ khâu từ cánh tay đòn và bao lồi 6 điểm kiểm soát Bézier trên từng khoảng $[t_k, t_{k+1}]$, chia đôi đệ quy (`de Casteljau bisection`) khi cần và dùng thuật toán **Gilbert–Johnson–Keerthi (`GJK`)** trên bao lồi các đỉnh `.STL` thực tế để chứng nhận cận dưới bảo thủ `min_clearance_mm > 0` cho mọi cặp vỏ khâu không kề và giữa vỏ cổ tay/cẳng tay với mặt bàn/giá vẽ A4.

---

## 7. Nội suy Quintic Hermite `250 Hz` $\to$ `500 Hz` & Điều khiển Động lực học MuJoCo

Trên Linux (`ROS2 Humble + MuJoCo`), vòng lặp vật lý chạy ở chu kỳ $\Delta t_{\text{sim}} = 0.002\text{ s}$ (`500 Hz`), gấp đôi tần số quỹ đạo đặt $\Delta t_{\text{plan}} = 0.004\text{ s}$ (`250 Hz`). Tại mọi bước vật lý $t_m = m \cdot \Delta t_{\text{sim}}$ rơi vào đoạn $[t_i, t_{i+1}]$ độ dài $h = t_{i+1} - t_i$ với $u = (t_m - t_i)/h \in [0, 1]$, hàm `sample_quintic_hermite` tính nhất quán $(q_{\text{ref}}, \dot{q}_{\text{ref}}, \ddot{q}_{\text{ref}})$ từ cùng đa thức Hermite bậc 5 khớp $(q_i, v_i = h\dot{q}_i, a_i = h^2\ddot{q}_i)$ và $(q_{i+1}, v_{i+1} = h\dot{q}_{i+1}, a_{i+1} = h^2\ddot{q}_{i+1})$:

$$q_{\text{ref}}(u) = q_i + v_i u + \frac{1}{2}a_i u^2 + b_3 u^3 + b_4 u^4 + b_5 u^5$$

$$\begin{cases}
b_3 = 10(q_{i+1} - q_i) - 6v_i - 4v_{i+1} - \tfrac{3}{2}a_i + \tfrac{1}{2}a_{i+1} \\
b_4 = -15(q_{i+1} - q_i) + 8v_i + 7v_{i+1} + \tfrac{3}{2}a_i - a_{i+1} \\
b_5 = 6(q_{i+1} - q_i) - 3(v_i + v_{i+1}) - \tfrac{1}{2}(a_i - a_{i+1})
\end{cases}$$

Phương trình động lực học vật rắn của tay máy 4R trong MuJoCo là:

$$M(q)\ddot{q} + C(q, \dot{q})\dot{q} + g(q) = \tau$$

Bộ điều khiển vòng kín **PD kết hợp bù phi tuyến trọng trường – Coriolis (`qfrc_bias` $= C(q, \dot{q})\dot{q} + g(q)$)** cấp mô-men khớp mỗi `2 ms`:

$$\tau = K_p (q_{\text{ref}} - q) + K_d (\dot{q}_{\text{ref}} - \dot{q}) + \underbrace{C(q, \dot{q})\dot{q} + g(q)}_{\texttt{data.qfrc\_bias}}$$

giúp triệt tiêu sai lệch tĩnh do trọng lượng cánh tay vươn xa trên khổ A4 và giữ sai số bám đầu bút $\text{RMSE} < 0.5\text{ mm}$.
