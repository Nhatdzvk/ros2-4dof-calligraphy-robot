# Giai đoạn 5 · Viết thư pháp với ROS 2 Humble, MuJoCo và RViz2

Chạy các lệnh từ thư mục gốc dự án. Máy đã dùng Ubuntu 22.04, ROS 2 Humble, Python 3.10 và MuJoCo 3.3.7 trong `~/mujoco-env`. Launch tự chọn Python của môi trường này cho hai node cần MuJoCo. Mở terminal Bash bình thường cho ROS 2.

## Chạy thử

**Terminal 1** mở mô phỏng và ghi rosbag2. Đợi dòng `MuJoCo ready` và đợi rosbag2 đăng ký các topic trước khi gửi chữ.

```bash
source /opt/ros/humble/setup.bash
source ros2_ws/install/setup.bash
ros2 launch robo_artist_ros2 calligraphy_sim.launch.py record:=true
```

**Terminal 2** gửi từng chữ và chờ dòng `Completed` cùng mã `run_id`. Mỗi lần viết sẽ xóa mực cũ trên màn hình. Kết quả từng lần vẫn được lưu riêng.

```bash
source /opt/ros/humble/setup.bash
source ros2_ws/install/setup.bash
ros2 run robo_artist_ros2 write_word --word Tâm
ros2 run robo_artist_ros2 write_word --word An
```

- Nhấn **Ctrl+C trong terminal 2** khi đang viết để yêu cầu hủy. Đợi robot nhấc cọ, về Home và nhận xác nhận. Client trả mã thoát khác 0 khi hủy.
- Nhấn **Ctrl+C trong terminal 1** sau khi hoàn thành để dừng hệ thống và đóng bag. Chờ tiến trình thoát trước khi đọc SQLite hoặc sao chép bag.
- Bỏ `record:=true` để chỉ lưu CSV, JSON và PNG. Thêm `viewer:=false rviz:=false speed:=3.0` để chạy không mở cửa sổ. `speed` là hệ số tốc độ yêu cầu, tốc độ thực phụ thuộc CPU và hiển thị.
- Có thể đổi `python:="$HOME/mujoco-env/bin/python"` và `output_dir:="$PWD/outputs/ros2"`. Hai terminal cần cùng `ROS_DOMAIN_ID` và `ROS_LOCALHOST_ONLY`. Tắt demo cũ trước khi chạy để tránh nhiều nguồn phát trạng thái khớp.

## Giai đoạn 5.5 · Nhập chữ mới

Nếu mô phỏng đang mở từ trước khi nâng cấp, hãy dừng launch rồi mở lại theo hướng dẫn Terminal 1. Trong Terminal 2, thay nội dung giữa hai dấu ngoặc kép bằng chữ muốn viết. Gửi từng lệnh và đợi robot về Home.

```bash
ros2 run robo_artist_ros2 write_word --word "Phúc"
ros2 run robo_artist_ros2 write_word --word "Nguyễn"
ros2 run robo_artist_ros2 write_word --word "Việt Nam"
```

Muốn chạy riêng với MuJoCo, dùng một trong hai lệnh dưới đây. Lệnh thứ hai lưu PNG, CSV và JSON mà không mở cửa sổ.

```bash
~/mujoco-env/bin/python scripts/calligraphy.py --word "Nhẫn"
~/mujoco-env/bin/python scripts/calligraphy.py --word "Trường" --headless --output outputs/calligraphy
```

- Nhận một dòng từ 1 đến 24 ký tự sau khi chuẩn hóa Unicode NFC. Có thể gõ chữ Việt có dấu, chữ A–Z hoa và thường, số 0–9, khoảng trắng, dấu gạch ngang và dấu nháy đơn thẳng. Cần ít nhất một chữ cái hoặc chữ số. Các ký tự khác như chữ Hán và emoji sẽ bị từ chối.
- Viết đúng `Tâm` hoặc `An` để dùng hai mẫu SVG gốc. Với các cách viết khác, chương trình giữ dấu và chữ hoa, thường như đã nhập. Ví dụ `Tam` sẽ cho chữ Tam không dấu. Tùy chọn `--svg` vẫn dùng được khi chạy riêng với MuJoCo.
- Bộ sinh nét đọc [bảng chữ nét đơn](assets/calligraphy/letters.json), ghép chữ cái và dấu, tạo độ nghiêng rồi căn giữa trên một dòng. Mỗi lần nhấc cọ tách hai nét liên tiếp. Độ nhấn giảm khi chữ nhỏ. Từ càng dài thì các nét càng gần nhau. ROS 2 giới hạn mỗi quỹ đạo ở 300 giây mô phỏng, nên chia nhỏ nếu có quá nhiều nét.
- Thay đổi nội dung `--word` không cần build lại. Nếu sửa bộ nét hoặc mã nguồn, hãy build lại hai gói rồi khởi động lại launch.

| [Phúc](outputs/calligraphy/text/Phúc.png) | [Nguyễn](outputs/calligraphy/text/Nguyễn.png) | [Việt Nam](outputs/calligraphy/text/Việt%20Nam.png) |
|---|---|---|
| ![Phúc](outputs/calligraphy/text/Phúc.png) | ![Nguyễn](outputs/calligraphy/text/Nguyễn.png) | ![Việt Nam](outputs/calligraphy/text/Việt%20Nam.png) |

Khi thực thi [Nhật Nguyễn](outputs/ros2/text/7946b05f98df4064ada8a19ea84a76b1.png) qua ROS 2, robot viết 17 nét trong 103,794 giây mô phỏng. RMSE XY đạt 0,110 mm, sai số XY lớn nhất 0,228 mm, tỷ lệ tiếp xúc khi viết 99,992%. Không ghi nhận mực trong lúc di chuyển trên cao.

[Gói bổ sung cho Windows](outputs/ros2/Viet_chu_5_5_Windows.zip) chứa ảnh mực và JSON của tám ví dụ, kèm CSV của Nhật Nguyễn qua ROS 2 và Trường qua MuJoCo độc lập.

## Điều khiển và quan sát

Trong terminal đã nạp ROS 2, chạy từng lệnh tùy nhu cầu.

```bash
ros2 service call /pause_simulation std_srvs/srv/Trigger '{}'
ros2 service call /resume_simulation std_srvs/srv/Trigger '{}'
ros2 service call /go_home std_srvs/srv/Trigger '{}'
ros2 service call /clear_ink std_srvs/srv/Trigger '{}'
ros2 service call /reset_simulation std_srvs/srv/Trigger '{}'
ros2 topic echo /brush_force --once
ros2 topic info /joint_states
ros2 action info /write_word
```

Tạm dừng sẽ dừng cả `/clock`. Có thể hủy khi tạm dừng, robot sẽ chạy lại để nhấc cọ. Ba dịch vụ Home, xóa mực và reset chỉ nhận khi rảnh. Home trả lời ngay khi nhận lệnh, cần chờ chuyển động kết thúc. Reset đưa mô hình về Home, xóa mực và giữ thời gian tăng liên tục.

Trong RViz2, dùng hệ `base_link`. Nét đặt màu xanh lá, vệt đo màu xanh dương, chuyển động nhấc cọ màu vàng, lực màu đỏ. Để nhìn riêng mực đen, bỏ chọn ba lớp đường đi trong Displays. Hai lớp đường đặt và đo được nâng lần lượt 3 và 2 mm để tránh bị giấy che. Dùng `/brush_pose` và CSV để đo tọa độ. MuJoCo hiển thị độ rộng nét theo lực tiếp xúc mô phỏng. RViz2 dùng vệt mực có độ rộng cố định.

## Luồng dữ liệu

1. Action `/write_word` (`robo_artist_interfaces/action/WriteWord`) nhận văn bản trong trường `word`. Planner tạo đường tâm từ bộ chữ hoặc mẫu SVG, dùng IK của Giai đoạn 4 và trả tiến độ từ 0 tới 1, số thứ tự nét và pha bút.
2. Planner gửi một goal `/follow_joint_trajectory` (`control_msgs/action/FollowJointTrajectory`) với các điểm cách nhau 10 ms và điểm cuối. Bridge nội suy Hermite mỗi 2 ms, chạy điều khiển và tiếp xúc MuJoCo ở 500 Hz. Mỗi lần chỉ nhận một quỹ đạo.
3. Bridge là nguồn duy nhất của `/joint_states`. Nó phát cùng dấu thời gian với `/clock`, `/brush_pose` và `/brush_force` ở 100 Hz theo thời gian mô phỏng. `robot_state_publisher` dùng URDF để phát `/tf` và `/tf_static`. RViz2 được đặt ở 40 khung hình/giây.
4. Bridge tạo các marker và lấy mẫu CSV trực tiếp trong vòng mô phỏng để tránh mất mẫu qua DDS. Một luồng riêng ghi kết quả ra đĩa. `/run_summary` phát JSON sau khi lưu.

Khi tự gửi quỹ đạo khớp, dùng đủ `joint_1` đến `joint_4`, góc theo rad, vận tốc tùy chọn theo rad/s. Thời gian tăng theo bội số 2 ms và tối đa 300 s. Nếu bắt đầu ở 0 s thì tư thế đầu phải khớp trong 0,01 rad. Nếu bắt đầu muộn hơn, bridge thêm tư thế hiện tại tại 0 s. Chỉ hỗ trợ lệnh thực thi ngay, dung sai vị trí, không kèm gia tốc hay mô-men đặt. Giới hạn vận tốc và gia tốc đặt lần lượt là 2,5 rad/s và 8 rad/s².

## Kết quả và phát lại

Mỗi `run_id` trong `outputs/ros2/` có PNG mực, JSON tổng hợp và CSV khi có mẫu. CSV dùng thời gian tương đối, tọa độ hệ base theo m, góc rad, vận tốc rad/s, gia tốc rad/s², mô-men N·m, lực N và sai số mm. Cộng `start_sim_s` từ JSON với `time_s` trong CSV để so với dấu thời gian ROS.

Action quỹ đạo khớp không có cờ hạ bút. Bridge tính RMSE XY và tỷ lệ tiếp xúc trên các mẫu có đầu cọ đặt ngang hoặc dưới mặt giấy và có chuyển động XY. Pha di chuyển trên cao yêu cầu độ cao trên 9 mm. Do cách xác định pha, số liệu có thể khác nhẹ với nhật ký SVG gốc. Lực là phản lực pháp tuyến mô phỏng, chưa hiệu chuẩn bằng cọ thật.

Sau khi đã dừng launch, mở RViz2 với lệnh dưới đây, rồi phát bag từ terminal khác đã nạp cùng môi trường. Bag đã có `/clock`. Dừng các node mô phỏng trước khi phát lại.

```bash
rviz2 -d "$(ros2 pkg prefix --share robo_artist_ros2)/rviz/calligraphy.rviz" --ros-args -p use_sim_time:=true
```

```bash
bag=outputs/ros2/verified/bag_20261214_162028_186489
ros2 bag info "$bag"
ros2 bag play "$bag" --delay 1
```

## Nghiệm thu ngày 14/12/2026

Đã chạy cả hai chữ với MuJoCo và RViz2. Bảng dưới dùng lần ghi lại ở chế độ không mở cửa sổ với `speed:=3.0`. Thời lượng trong bảng tính theo đồng hồ mô phỏng.

| Chữ và ảnh mực | Nét | Thời lượng | RMSE XY | Sai số XY lớn nhất | Tiếp xúc khi viết | Dữ liệu |
|---|---:|---:|---:|---:|---:|---|
| [Tâm](outputs/ros2/verified/5407f069face4318a93cc152dfc98abd.png) | 6 | 53,160 s | 0,162 mm | 0,353 mm | 100% | [CSV](outputs/ros2/verified/5407f069face4318a93cc152dfc98abd.csv) · [JSON](outputs/ros2/verified/5407f069face4318a93cc152dfc98abd.json) |
| [An](outputs/ros2/verified/9cd364bba7b04b05af3ceee46097ac90.png) | 4 | 35,198 s | 0,168 mm | 0,366 mm | 100% | [CSV](outputs/ros2/verified/9cd364bba7b04b05af3ceee46097ac90.csv) · [JSON](outputs/ros2/verified/9cd364bba7b04b05af3ceee46097ac90.json) |

Cả hai chữ đều đạt ngưỡng RMSE XY dưới 0,5 mm, sai số XY lớn nhất dưới 1 mm và tiếp xúc ít nhất 99%. Không có mẫu tiếp xúc khi di chuyển trên cao.

[Bản ghi đã kiểm tra](outputs/ros2/verified/bag_20261214_162028_186489/metadata.yaml) có 60.968 bản tin trên 15 topic. Cả 11.395 thời điểm đo đều có đủ đồng hồ, góc khớp, vị trí cọ, lực và TF. Khoảng cách giữa hai mẫu liên tiếp là 10 ms. Sai lệch cực đại khi tính lại từ TF dưới 10⁻¹² rad ở khớp và dưới 10⁻¹² mm ở đầu cọ. Đây là kiểm tra tính nhất quán giữa hai cách biểu diễn cùng trạng thái mô phỏng. Sai số bám quỹ đạo nằm ở bảng trên.

Đã phát lại bag qua DDS và nhận được mô tả robot, TF tĩnh, giấy, mực và hai kết quả trùng mã với JSON. Lần ghi đầu bị khóa SQLite khi đọc trong lúc ghi, đã chuyển bản dở ra ngoài dự án.

## Hình minh họa mô phỏng và kết quả viết

[Tải bộ ảnh, chú thích và dữ liệu MATLAB cho Windows](outputs/ros2/Bao_cao_Windows.zip). Bốn ảnh chụp ngày 14/12/2026 minh họa cấu hình mô phỏng và kết nối ROS 2. Hai ảnh mực cuối mục lấy từ các lần viết đã nghiệm thu trong bảng trên.

![Robot 4 bậc tự do và giấy A4 trong MuJoCo](outputs/ros2/figures/01_mujoco.png)

**Hình 5.1.** Cánh tay robot 4 bậc tự do trong MuJoCo. Đầu cọ hướng xuống tờ giấy A4 đặt trước đế robot.

![Mô hình URDF và các lớp hiển thị trong RViz2](outputs/ros2/figures/02_rviz2.png)

**Hình 5.2.** Mô hình URDF trong RViz2 khi giấy còn trắng. Bảng Displays cho thấy các lớp quỹ đạo đặt, chuyển động nhấc cọ, mực, đường đi đo được và lực tiếp xúc đã bật.

![Cây TF từ đế robot tới đầu cọ](outputs/ros2/figures/03_tf_tree.png)

**Hình 5.3.** Cây TF từ `base_link` qua bốn khớp quay đến `brush_tip`. Bốn phép biến đổi động cập nhật ở khoảng 100 Hz. Đầu cọ gắn cố định với `link4_wrist_brush`.

Bản vector [SVG cho Word](outputs/ros2/figures/03_tf_tree_vector.svg) và [PDF để in](outputs/ros2/figures/03_tf_tree_vector.pdf) được xuất từ lần đo `view_frames` lúc 17 giờ 28 phút 59 giây. Thời gian lấy mẫu khác ảnh chụp nên giá trị tần số trung bình có thể chênh lệch nhẹ.

![Các kết nối ROS 2 đang hiển thị trong rqt_graph](outputs/ros2/figures/04_rqt_graph.png)

**Hình 5.4.** Các kết nối ROS 2 trong `rqt_graph`. Node `/mujoco_bridge` gửi trạng thái khớp tới `/robot_state_publisher`, gửi dữ liệu hiển thị tới RViz2 và phản hồi tiến độ thực thi cho `/calligraphy_planner`.

| Hình 5.5. Chữ Tâm sau 6 nét | Hình 5.6. Chữ An sau 4 nét |
|---|---|
| ![Vệt mực chữ Tâm](outputs/ros2/verified/5407f069face4318a93cc152dfc98abd.png) | ![Vệt mực chữ An](outputs/ros2/verified/9cd364bba7b04b05af3ceee46097ac90.png) |

## Build lại và kiểm thử

Dùng khi cài mới hoặc sau khi sửa mã nguồn, SVG hay mô hình. Gói cài bản sao tài nguyên vào thư mục share. ROS 2 cần các phụ thuộc trong hai file package.xml, gồm control_msgs, RViz2 và rosbag2.

```bash
source /opt/ros/humble/setup.bash
(cd ros2_ws && colcon build --packages-up-to robo_artist_ros2)
source ros2_ws/install/setup.bash
~/mujoco-env/bin/python -c 'import rclpy, mujoco, numpy; print(mujoco.__version__)'
python3 -B -m pytest -p no:cacheprovider -q ros2_ws/src/robo_artist_ros2/test
~/mujoco-env/bin/python -B -m unittest discover -s tests
```

Kiểm thử tích hợp cần DDS trên localhost. Nó chạy mô phỏng riêng không mở cửa sổ, kiểm tra quỹ đạo lỗi, lệnh trùng, tạm dừng, viết An, hủy Tâm khi đang tiếp xúc, Home, xóa mực, reset và viết Phúc từ bộ nét. Kiểm thử đối chiếu góc với TF và vị trí đầu cọ với chuỗi TF đến `brush_tip` tại cùng thời điểm.
