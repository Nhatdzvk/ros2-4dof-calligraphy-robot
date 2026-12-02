# Chạy T07 trên Ubuntu 22.04 và ROS 2 Humble

Gói `robo_artist_ros2` phát quỹ đạo 250 Hz và chạy MuJoCo theo bước cố định 2 ms. RViz hiển thị robot, quỹ đạo đặt, nét mực thực và ảnh giấy. Thực hiện các lệnh sau trong Bash từ thư mục gốc repo, trên Ubuntu 22.04 đã cài ROS 2 Humble Desktop và colcon.

## Cài đặt và build

```bash
source /opt/ros/humble/setup.bash
repo="$PWD"
python3 -m venv --system-site-packages .venv-humble
source .venv-humble/bin/activate
python -m pip install 'numpy==1.26.4' 'scipy==1.15.3' 'opencv-python==4.11.0.86' 'mujoco==3.3.7' -e .
cd ros2_ws
python "$(command -v colcon)" build --packages-select robo_artist_ros2
source install/setup.bash
ros2 pkg executables robo_artist_ros2
```

Python 3.10 của hệ thống cung cấp ABI cho `rclpy`. Môi trường ảo dùng chung system site-packages để nạp các message Humble. Bản build cài các mesh vào `share/robo_artist_ros2/meshes` cho cả URDF và MJCF, đồng thời cài configs, mẫu SVG và bundle vào thư mục share. Hai entry point là `planner_node` và `mujoco_sim_node`.

## Chạy demo

```bash
ros2 launch robo_artist_ros2 demo_mujoco_humble.launch.py bundle:=calligraphy_tam speed:=1
ros2 launch robo_artist_ros2 demo_mujoco_humble.launch.py bundle:=portrait_demo speed:=10
```

Mỗi lệnh chạy một phiên. Dùng Ctrl+C để đóng phiên trước khi chạy lệnh kế tiếp. Đặt `rviz:=false` khi chạy headless hoặc `viewer:=true` để mở thêm cửa sổ MuJoCo. Tốc độ 1× và 10× yêu cầu cùng số bước vật lý, tốc độ hiển thị thực tế phụ thuộc máy. Với bundle, khung giấy, kích thước giấy và loại bút được đọc từ JSON đi kèm.

Bộ lập kế hoạch cũng nhận chữ từ thư viện SVG hoặc ảnh trên máy qua tham số launch.

```bash
ros2 launch robo_artist_ros2 demo_mujoco_humble.launch.py source:=text text:=Tâm paper:=tilted_20deg
ros2 launch robo_artist_ros2 demo_mujoco_humble.launch.py source:=image image:="$repo/assets/samples/sample_portrait.png"
```

| Dữ liệu | Topic hoặc file |
| --- | --- |
| Lệnh khớp có vị trí, vận tốc, gia tốc, thời điểm từ đầu quỹ đạo | `/joint_trajectory` |
| Đường đặt TCP và tư thế TCP đo từ site MuJoCo | `/target_path`, `/tcp_pose_actual` |
| Trạng thái khớp, sai số TCP tức thời (mm) và thời gian mô phỏng | `/joint_states`, `/tracking_error_mm`, `/clock` |
| Hệ tọa độ giấy và các khâu | `/tf_static`, `/tf` |
| Nét vẽ và ảnh xem trước 512 × 724 | `/ink_markers`, `/virtual_paper/image` |
| Log từng bước 2 ms, ảnh mực gốc, RMSE và SHA-256 | `steps.csv`, `ink.png`, `summary.json` |

Mỗi phiên tạo một thư mục `run-*` trong `~/.ros/robo_artist/`. Tham số `output_dir` đổi thư mục cha. Sau khi ghi mẫu cuối, node giữ kết quả để xem trên RViz.

## Nghiệm thu

```bash
cd "$repo"
python -m pytest -q -s tests/test_linux_mujoco_dynamics.py
cd ros2_ws
python "$(command -v colcon)" test --packages-select robo_artist_ros2 --python-testing pytest --event-handlers console_direct+
colcon test-result --verbose
```

Pytest đối chiếu vị trí TCP, hướng trục bút, khối lượng, tâm khối, tensor quán tính và mô-men bù trọng lực ở 51 tư thế. Với cả hai bundle, bài thử so toàn bộ log theo bước và SHA-256 của ảnh mực khi phát ở 1× và 10×, đồng thời yêu cầu RMSE TCP dưới 0,5 mm. Bài thử trong gói ROS khởi chạy launch thật ở hai tốc độ với bundle thư pháp, quan sát DDS/TF và so kết quả đã ghi ra đĩa. RViz có thể được kiểm tra trực quan bằng lệnh demo đầu tiên.

**Mô hình tiếp xúc.** Khi nạp MJCF, bộ chạy chia bao lồi cẳng tay thành các lát dọc trục X theo đỉnh và cạnh STL. Cổ tay, cán và lông cọ dùng các hình va chạm riêng. Chỉ phần lông cọ dùng tiếp xúc mềm. Khối lượng, quán tính, trục khớp và giới hạn mô-men lấy từ MJCF gốc. Bộ điều khiển dùng PD khớp với hệ số theo ma trận khối lượng và bù `qfrc_bias`. Bộ đo sai số lấy vị trí site sau bước tích phân và đối chiếu tọa độ TCP đặt cùng thời điểm.
