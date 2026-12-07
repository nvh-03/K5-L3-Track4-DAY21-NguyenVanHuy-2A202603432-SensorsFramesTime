# Stretch

Mã viết bằng Claude Code (khai báo trong `REFLECTION.md`). Số liệu lấy từ `results/stretch_*.json`.

## ST1 · nuScenes-mini: bù ego-motion khi chiếu LiDAR lên camera

**Dữ liệu và môi trường:**
- nuScenes v1.0-mini, giấy phép CC BY-NC-SA 4.0, giải nén ở `D:/data/nuscenes`, ngoài repo nên không commit.
- `nuscenes-devkit` 1.2.0 cài trong venv riêng `.venv-st1` (numpy 1.26), để không đổi numpy 2.4.6 đã ghim trong `.venv` của lab.

**Cách làm** (`stretch/nuscenes_project.py`): lấy sample ở giữa của mỗi scene trong 10 scene của bản mini. Mỗi sample chiếu điểm `LIDAR_TOP` lên `CAM_FRONT` hai lần:
- (a) {LiDAR} → ego lúc LiDAR đo → coi luôn là ego lúc camera chụp → {CAM_FRONT}. Cách này bỏ qua chuyển động của xe.
- (b) {LiDAR} → ego lúc LiDAR đo → global → ego lúc camera chụp → {CAM_FRONT}, đúng chuỗi ở slide 49.

Sau đó tính trung vị ‖uv_a − uv_b‖ trên các điểm nằm trong ảnh ở cả hai cách. Tốc độ xe tính từ ego pose của frame LiDAR trước và sau.

**Kết quả** (`results/stretch_ST1.json`, hình `results/stretch_ST1.png`):

| Scene | Tốc độ (m/s) | Xe dời giữa hai mốc (m) | Xe quay (°) | Trung vị (px) | p95 (px) |
|---|---|---|---|---|---|
| scene-0553 | 0,00 | 0,000 | −0,001 | 0,04 | 0,05 |
| scene-0757 | 0,01 | 0,000 | +0,001 | 0,23 | 0,30 |
| scene-1100 | 0,02 | 0,001 | −0,024 | 0,69 | 0,85 |
| scene-0103 | 2,43 | 0,085 | +0,014 | 2,81 | 10,50 |
| scene-0061 | 4,38 | 0,154 | +0,439 | 11,73 | 30,58 |
| scene-0916 | 4,84 | 0,165 | −0,275 | 8,80 | 24,80 |
| scene-1094 | 6,97 | 0,262 | +0,067 | 12,14 | 34,45 |
| scene-0655 | 7,78 | 0,275 | +0,060 | 9,44 | 35,97 |
| scene-0796 | 12,03 | 0,419 | −0,003 | 15,68 | 50,16 |
| scene-1077 | 12,96 | 0,461 | +0,024 | 20,37 | 65,74 |

Đường thẳng khớp: **≈ 1,41 px cho mỗi m/s**, tương quan giữa tốc độ và độ chênh trung vị **r = 0,95**.

**Nhận xét:**
- **Camera và LiDAR không chụp cùng lúc.** Ở cả 10 sample, `CAM_FRONT` có timestamp sớm hơn `LIDAR_TOP` 33,9–37,3 ms. Trong khoảng đó xe dời một đoạn đúng bằng v·Δt, ví dụ scene-0796: 12,03 m/s × 0,035 s ≈ 0,42 m, khớp với độ dời đo từ ego pose (0,419 m). Bỏ qua độ dời này là cùng loại lỗi với khi quên τ trong lab.
- **Độ chênh tăng theo tốc độ.** Xe đứng yên thì gần như 0 px (0,04–0,23 px). Ở 13 m/s, trung vị là 20 px và p95 là 66 px; các điểm gần xe lệch nhiều nhất. Vì vậy ở tốc độ đô thị trở lên bắt buộc phải bù ego-motion.
- **Các điểm lệch khỏi đường thẳng là do xe đang rẽ**, giống đoạn S3 trong lab: phép xoay làm mọi điểm lệch như nhau, không giảm theo khoảng cách.
  - scene-0061 chỉ chạy 4,4 m/s nhưng chênh 11,7 px, cao hơn scene-0655 chạy 7,8 m/s. Xe quay 0,439° trong 35 ms, ứng với f·Δψ = 1266 px × 0,439° ≈ 9,6 px, tức phần lớn độ chênh.
  - scene-0916 quay −0,275° ≈ 6,0 px trên 8,8 px.
  - scene-1100 gần như đứng yên nhưng xe hơi xoay −0,024° ≈ 0,5 px, khớp với 0,69 px đo được.
- **Liên hệ với lab:** đây là bản dữ liệu thật của `project_center_at_camera_time` ở CP5. Chạy thẳng thì độ dịch giảm theo khoảng cách. Quay thì gây lệch đều trên cả ảnh, nên là trường hợp nhạy nhất với sai lệch thời gian.
- **Giới hạn:**
  - Chỉ có 10 sample, mỗi scene một sample.
  - Phép đo chỉ dùng ego pose tại timestamp của cả vòng quét LiDAR, chưa tính thời điểm đo riêng của từng điểm (deskew).
  - Tốc độ là trung bình giữa hai frame LiDAR liền kề.

## ST2 · Ước lượng τ bằng cross-correlation (không dùng camera)

**Cách làm** (`stretch/xcorr_offset.py`):
1. Với mỗi vòng quét, fit một đường thẳng (PCA) qua các điểm tường trong {L}. Timestamp thô của vòng quét là `scan_stamp` + trung bình `t_rel` của các điểm tường.
2. Tường đứng yên trong {W}, nên robot quay +Δψ thì góc tường trong {L} quay −Δψ. Từ đó, tốc độ quay theo LiDAR là −Δφ/Δt giữa hai vòng quét liên tiếp.
3. Với mỗi τ thử (−50…250 ms, bước 1 ms), tính tốc độ quay của odom giữa đúng hai thời điểm `t_raw − τ`. Chọn τ cho normalized cross-correlation (NCC) lớn nhất, rồi nội suy parabol quanh đỉnh.

**Kết quả** (`results/stretch_ST2.json`, hình `results/stretch_ST2.png`):

| Cửa sổ dữ liệu | Số cặp vòng quét | τ (ms) | NCC lớn nhất |
|---|---|---|---|
| S3 kèm lúc bắt đầu và dừng quay (16,4–21,15 s) | 45 | **66,6** | 0,993 |
| Chỉ phần quay đều 90°/s (17,75–20,25 s) | 25 | 101,7 (không tin được) | 0,31 |
| S1 chạy thẳng (5,6–10,7 s) | 51 | 159,9 (không tin được) | 0,44 |

- **So với `estimate_tau` (63,75 ms):** cross-correlation cho 66,6 ms, chênh **2,9 ms**, nằm trong ngưỡng 10 ms. Hai phương pháp độc lập: một cách dùng camera và cọc, một cách chỉ dùng LiDAR và odom. Chúng cho cùng một τ, nên độ trễ thật sự nằm ở timestamp của LiDAR, không phải ở camera.
- **Vì sao chỉ dùng được khi robot quay:**
  - Cross-correlation cần tín hiệu yaw rate *thay đổi theo thời gian*. Khi chạy thẳng, yaw rate ≈ 0, hai chuỗi chỉ còn nhiễu: NCC dao động từ −0,45 đến 0,44 và đỉnh rơi ngẫu nhiên.
  - Ngay cả khi đang quay đều 90°/s, yaw rate gần như không đổi, nên dịch chuỗi theo thời gian không làm thay đổi độ khớp (NCC lớn nhất chỉ 0,31).
  - Thông tin về τ nằm ở **lúc bắt đầu và lúc dừng quay** (khoảng 17,1–17,4 s và 20,65–20,9 s). Ở đó yaw rate đổi từ 0 lên 90°/s và ngược lại, và đỉnh NCC đạt 0,993.
- **Giới hạn:**
  - LiDAR chỉ có 10 vòng quét mỗi giây, và mỗi lần chuyển trạng thái chỉ có khoảng 4 vòng quét. Đường NCC vì vậy khá thoải (0,94–0,99 trên cả dải τ), và độ chính xác cỡ vài ms.
  - Góc tường fit trên vòng quét chưa deskew bị méo nhẹ khi đang quay.
  - Muốn tốt hơn thì cần quay qua lại nhiều lần, hoặc dùng tốc độ quay từ gyro (200 Hz) thay cho odom.

## ST3 · RMS tái chiếu thấp chưa chắc calibration đúng

**Mô phỏng** (`stretch/calib_coverage.py`):
- Camera thật: ảnh 1280×720, f = 800 px, (cx, cy) = (640, 360), méo k1 = −0,10.
- Bàn cờ 8×6 góc, ô 4 cm, nhiễu góc σ = 0,3 px. Mỗi lần hiệu chuẩn dùng 12 ảnh.
- Hai cách chụp:
  - **center**: bàn cờ luôn ở giữa ảnh, gần song song với mặt ảnh (nghiêng ≤ 5°), cách 0,9–1,1 m;
  - **full**: bàn cờ rải khắp ảnh, nghiêng tới 35°, cách 0,6–1,2 m.
- Ước lượng (f, cx, cy, k1) cùng pose của từng ảnh bằng Levenberg–Marquardt (viết bằng numpy). Lặp Monte Carlo 20 lần cho mỗi cách.

**Kết quả** (`results/stretch_ST3.json`, hình `results/stretch_ST3.png`):

| | center | full |
|---|---|---|
| Phần ảnh được phủ (khung bao các góc) | 9,8 % | 70,3 % |
| RMS tái chiếu trung bình (px) | **0,411** | **0,408** |
| \|Δf\| trung bình / lớn nhất (px) | **52,5** / 139,9 (6,6 %) | **2,4** / 6,7 (0,3 %) |
| Độ lệch chuẩn của f từ ma trận hiệp phương sai (px) | 52,3 | 3,5 |
| \|Δk1\| trung bình | 0,018 | 0,0012 |
| Sai số chiếu trên lưới phủ cả ảnh, trung bình / lớn nhất (px) | 26,8 / 63,3 | 3,0 / 6,9 |

**Nhận xét:**
- **RMS gần như bằng nhau** ở hai cách chụp và đều xấp xỉ mức nhiễu (σ·√2 ≈ 0,42 px). RMS chỉ cho biết mô hình khớp được *chính các điểm đã dùng để fit*, không cho biết tham số có đúng hay không.
- **Với cách chụp center, f gần như không xác định được.**
  - Bàn cờ song song mặt ảnh ở cùng một khoảng cách: tăng f và đẩy bàn cờ ra xa theo cùng tỉ lệ cho ra gần như cùng các pixel (f/Z không đổi).
  - Ở vùng giữa ảnh, r nhỏ nên k1 và f cũng bù trừ cho nhau.
  - Bộ tối ưu tìm được một nghiệm khác với RMS thấp như nhau, sai f trung bình 52 px. Độ lệch chuẩn từ ma trận hiệp phương sai (52 px) cũng báo rằng f không được ràng buộc. Đây là chỉ số nên xem cùng với RMS.
- **Hệ quả:** khi dùng ra ngoài vùng đã chụp, camera hiệu chuẩn kiểu center sai tới **27 px trung bình, 63 px** ở mép ảnh, trong khi kiểu full chỉ sai 3 px. Trong bài lab, sai f như vậy sẽ làm sai Z suy ra từ mặt đất (`depth_from_ground`) và sai các phép chiếu LiDAR lên ảnh ở vùng rìa.
- **Kết luận:** khi hiệu chuẩn, cần chụp bàn cờ phủ cả ảnh, ở nhiều góc nghiêng và nhiều khoảng cách. Đánh giá kết quả bằng độ bất định của tham số và sai số trên dữ liệu kiểm tra riêng, không chỉ bằng RMS.
- **Giới hạn của mô phỏng:** pose ban đầu được khởi tạo từ pose thật cộng nhiễu (≈ 3°, 3 cm), thay cho bước khởi tạo bằng homography như trong OpenCV. Mô hình chỉ có f chung cho fx = fy và một hệ số méo k1.
