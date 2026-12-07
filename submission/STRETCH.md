# Stretch

Mã viết bằng Claude Code (khai báo trong `REFLECTION.md`). Số liệu lấy từ `results/stretch_*.json`.

## ST1 · nuScenes-mini: chưa có kết quả

Khung mã đã viết xong ở `stretch/nuscenes_project.py`. Mỗi sample được chiếu hai lần:
- (a) chỉ dùng ego pose lúc LiDAR đo;
- (b) đi qua global rồi về ego pose lúc camera chụp (slide 49).

Sau đó tính trung vị ‖uv_a − uv_b‖ và vẽ theo tốc độ xe. Mã **chưa chạy** vì chưa tải được dữ liệu v1.0-mini: muốn tải phải đăng ký tài khoản và đồng ý giấy phép trên trang nuScenes. Vì vậy chưa có `results/stretch_ST1.json` và chưa có số đo cho phần này.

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
