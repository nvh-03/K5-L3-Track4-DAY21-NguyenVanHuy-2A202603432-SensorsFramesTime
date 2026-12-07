# Tự đánh giá (Reflection)

## Dùng AI

| Công cụ | Dùng cho việc gì | Chỗ AI gợi ý sai và cách bạn phát hiện |
|---|---|---|
| Claude Code (mô hình Claude Opus 5.5, chạy trong VS Code) | **Phần tôi tự làm:** viết 6 dự đoán ở mục 1 trước khi có mã, và commit riêng (`CP0: setup and predictions`) trước khi AI viết dòng mã nào; đọc lại báo cáo và sửa mục 6.3; yêu cầu AI rà lại những chỗ chưa hợp lý. **Phần AI làm:** đọc đề và liệt kê yêu cầu; cài môi trường bằng pip; viết toàn bộ mã cho 21 TODO trong `starter/` (CP1–CP5); chạy test để tìm và sửa 4 lỗi cài sẵn B1–B4; chạy `run.py all`, `evaluate.py`, `submit-check`; soạn nháp mục 2–8 của báo cáo và nháp tệp reflection này; viết toàn bộ mã stretch ST1–ST3 và chạy cả ba; tải nuScenes v1.0-mini (tôi đã đăng ký tài khoản nuScenes), cài `nuscenes-devkit` trong venv riêng; soạn `STRETCH.md`. Tôi commit sau từng CP | (1) Trong bản nháp mục 4.2, AI giải thích đường cost của S2 thoải chỉ vì chạy chậm, và cho rằng độ dịch giảm theo 1/Z. Điều này mâu thuẫn với số đo: ở τ = 250 ms, S1 lên 24 px nhưng S2 chỉ 1,9 px, trong khi chỉ do vận tốc thì S2 phải khoảng một nửa S1. Khi tôi yêu cầu rà lại báo cáo, AI kiểm hình học của các cặp cọc và thấy ở S2 mọi cọc đều xa ≥ 7,1 m, còn ở S1 robot đi sát cọc (1,3 m). Khi chạy thẳng, độ dịch pixel ≈ f·X·vΔ/Z², không phải 1/Z. Mục 4.2 và 6.3 đã được sửa theo kết quả này. (2) Bản nháp đánh giá dự đoán 3 là "Đúng", dù phần trong ngoặc của dự đoán (lệch do độ trễ khi chạy thẳng cũng ∝ 1/Z) chưa chính xác; đã sửa thành "đúng phần chính, sai một chi tiết". (3) Bản nháp viết gyro "trôi theo cách tương tự" IMU (t²); thật ra gyro chỉ tích phân một lần nên trôi tuyến tính theo t. (4) AI chạy `run.py` trong Git Bash bị lỗi `UnicodeEncodeError` khi in tiếng Việt, làm `check CP0` trông như thất bại. Đọc traceback thì thấy lỗi nằm ở bước in, không phải ở bài làm; chạy lại với `PYTHONIOENCODING=utf-8` thì mọi dòng ĐẠT. (5) Ở ST3, AI đầu tiên chọn méo k1 = −0,25. Phép đo sai số trên toàn ảnh ra hàng triệu px: với k1 này, mô hình méo bị gập trước khi tới góc ảnh nên không đảo được. Phát hiện vì con số vô lý; đã đổi sang k1 = −0,10 |

**Một kết quả đã kiểm chứng:** lỗi B4 làm τ lệch đúng 30 ms.
- AI chạy test trước khi sửa `camera_time` và ghi lại: `estimate_tau` cho τ = 69,75 ms trên P1 (đúng là 100 ms) và 50 ms trên P2 (đúng là 80 ms). Cả hai đều lệch −30 ms.
- Tôi kiểm lại bằng cách mở `tests/fixtures/P1/camera.csv`: dòng đầu có `t_recv − t_meas = 0,037125 − 0,007125 = 0,030 s`, đúng bằng độ lệch đó. Điều này khớp với `docs/FRAMES.md`: `t_recv` trễ hơn `t_meas` 30 ms.
- Sau khi đổi sang `t_meas`, τ khớp đáp án công khai (Δτ = 0,0 ms trên P1 và P2).
- Trên log của tôi, τ = 63,75 ms khớp với cách ước lượng độc lập bằng `world_shift` (64,3 ms ở S1, 66,8 ms ở S2).

## Việc tốn nhiều thời gian nhất

Đọc hiểu lại mã do AI viết để tự giải thích được, nhất là CP5:
- Chuỗi {L} → {B} → {W} theo pose lúc LiDAR đo, rồi {W} → {B} theo pose lúc camera chụp. Phải nắm chiều của từng phép biến đổi (Rᵀ khi đi ngược từ {W} về {B}) và cách xử lý cả mảng điểm, mỗi điểm một pose (`einsum` với ma trận xoay (N, 3, 3)).
- Vì sao τ đo bằng calib ban đầu lệch 13 ms so với τ đo bằng calib đã sửa: khi quay, lệch yaw θ trông giống hệt lệch thời gian θ/ω ≈ 10,7 ms. Vì vậy phải sửa extrinsics (CP4) trước khi đo τ (CP5).

## Một điều bạn sẽ kiểm tra ngay khi làm với robot thật

Kiểm tra timestamp của từng cảm biến được gắn ở đâu và lúc nào: lúc đo thật (giữa phơi sáng, đầu vòng quét) hay lúc driver nhận dữ liệu. Lab cho thấy chỉ cần dùng nhầm `t_recv` là τ lệch 30 ms, và lệch thời gian chỉ lộ rõ khi robot quay. Với robot thật, tôi sẽ:
1. Ghi một đoạn đứng yên để kiểm calib (RMS tái chiếu < 1 px).
2. Ghi một đoạn quay tại chỗ để xem đường cost theo τ có cực tiểu sắc ở đâu.

Nếu τ khác 0 đáng kể, cần sửa ở driver hoặc đồng bộ đồng hồ (PTP/PPS) trước khi tin vào phép chiếu LiDAR lên ảnh.
