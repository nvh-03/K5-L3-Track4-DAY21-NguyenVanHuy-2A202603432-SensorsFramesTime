# Báo cáo Lab Day 21: Cảm biến, hệ toạ độ và thời gian

## 1. Dự đoán

Điền mục này **trước** khi viết mã, và không sửa lại sau đó. Bạn sẽ đối chiếu dự đoán với kết quả ở mục 6.

| # | Câu hỏi | Dự đoán và lý do |
|---|---|---|
| 1 | Robot đứng yên mà điểm LiDAR vẫn lệch khỏi cọc trong ảnh. Nguyên nhân là gì? | Do sai số hiệu chuẩn ngoại (extrinsics) giữa LiDAR và camera (góc xoay hoặc độ lệch vị trí lắp đặt cảm biến bị sai so với thông số ban đầu), khiến phép biến đổi tọa độ {L} → {C} bị lệch ngay cả khi robot không chuyển động. |
| 2 | Khi robot chạy, điểm LiDAR lệch thêm theo hướng chạy. Nguyên nhân là gì? | Do sai lệch thời gian (độ trễ / lệch đồng hồ τ giữa LiDAR và camera) hoặc chưa nội suy pose về đúng thời điểm chụp ảnh, khiến robot đã di chuyển một đoạn giữa hai lần đo làm vị trí cọc khi chiếu lên ảnh bị dịch theo hướng chạy. |
| 3 | Loại lệch nào thay đổi theo khoảng cách tới vật, và thay đổi thế nào? | Sai số tịnh tiến (và lệch vị trí do độ trễ thời gian khi chạy thẳng) làm độ lệch pixel trên ảnh giảm tỉ lệ nghịch theo khoảng cách Z (Δu ≈ f·ΔX/Z, gần lệch nhiều, xa lệch ít); còn sai số xoay quanh trục đứng gây lệch pixel gần như không đổi theo khoảng cách Z (Δu ≈ f·θ). |
| 4 | Loại lệch nào thay đổi theo vận tốc, và thay đổi thế nào? | Sai lệch do độ lệch thời gian τ (chưa đồng bộ thời điểm đo giữa LiDAR và camera) thay đổi theo vận tốc: độ dịch 3D tỉ lệ thuận với vận tốc (Δp ≈ v·τ), chạy càng nhanh lệch càng lớn và bằng 0 khi đứng yên; còn lệch hình học (extrinsics) không đổi theo vận tốc. |
| 5 | Đoạn nào (S0 đứng yên, S1 chạy 1,5 m/s, S2 chạy 0,75 m/s, S3 quay 90°/s) đo độ lệch thời gian rõ nhất? | S3 (quay tại chỗ 90°/s) đo rõ nhất vì quay nhanh làm mọi cọc dịch ngang lớn trên ảnh theo góc quay (Δu ≈ f·ω·τ), không bị suy giảm theo khoảng cách 1/Z nên rất nhạy với τ; tiếp theo là S1 (1,5 m/s) rõ hơn S2 (0,75 m/s), còn S0 đứng yên không đo được τ. |
| 6 | Khi mất GNSS 30 s, nguồn nào đáng tin nhất: IMU, encoder hay giữ nguyên mẫu GNSS cuối? | Encoder đáng tin nhất trong 30 s trên mặt phẳng ít trượt, vì chỉ tích phân vận tốc một lần nên trôi chậm. IMU tích phân hai lần gia tốc nên bias nhỏ cũng gây sai số tăng theo t² rất nhanh, còn giữ mẫu GNSS cuối thì sai số tăng theo toàn bộ quãng đường robot đi được. |

## 2. Cảm biến (CP1)

Lấy số từ `results/cp1_sensors.json`:

| Luồng | Tần số đo được (Hz) | Khoảng mất mẫu (thời điểm, độ dài) | Độ cũ p95 của mẫu khi có ảnh (ms) |
|---|---|---|---|
| camera | 29,99 | 2 khoảng: t = 4,174 s (66,4 ms) và t = 11,840 s (66,9 ms), mỗi khoảng mất 1 khung | — |
| LiDAR | 10,00 | không có | 97,0 |
| odom | 100,00 | không có | 9,8 |
| GNSS | 10,00 | t = 11,95 s, dài 3,10 s (đi dưới mái che) | 2051,9 |

Độ cũ p95 của LiDAR (97,0 ms) xấp xỉ một chu kỳ quét 100 ms. Odom (9,8 ms) xấp xỉ một chu kỳ 10 ms. GNSS bình thường cũng chỉ cũ tối đa khoảng 100 ms, nhưng trong 3,1 s mất tín hiệu thì mẫu cuối cũ dần tới khoảng 3 s, nên p95 bị kéo lên 2051,9 ms.

Sai số vị trí sau 30 s mất GNSS (m): IMU 24,71, encoder 0,30, giữ mẫu GNSS cuối 45,00.

Vì sao sai số vị trí của IMU tăng theo t²: vị trí có được bằng cách tích phân gia tốc hai lần. Một bias gia tốc không đổi b sau lần tích phân thứ nhất thành sai số vận tốc b·t, sau lần thứ hai thành sai số vị trí ½·b·t². Vì vậy thời gian gấp đôi thì sai số gấp bốn. Test `dead_reckon` kiểm đúng điều này: p(60 s)/p(30 s) = 4. Trong 30 s mất GNSS, IMU trôi 24,71 m trên quãng đường thật 45 m. Tính ngược lại, bias gia tốc b ≈ 2·24,71/30² ≈ 0,055 m/s². Encoder chỉ tích phân vận tốc một lần, nên sai số tăng tuyến tính theo quãng đường. 0,30 m trên 45 m ≈ 0,7 %, đúng cỡ sai số của hệ số tỉ lệ bánh xe. Giữ mẫu GNSS cuối thì sai đúng bằng cả quãng đường 45 m. Gyro chỉ tích phân một lần (tốc độ góc → yaw), nên yaw trôi tuyến tính theo t chứ không theo t²: ở S0, bias ≈ 0,0091 rad/s, kéo dài ra 60 s thì yaw trôi khoảng 31,2°.

## 3. Bảng chẩn đoán (CP4, CP5)

| Triệu chứng | Nguyên nhân | Phép thử để phân biệt | Số đo trên log của bạn | Cách sửa | Sửa ở đâu |
|---|---|---|---|---|---|
| Đứng yên: lệch 15,9 px (RMS; du từ −14,2 px ở cọc xa đến −18,6 px ở cọc gần, \|dv\| < 0,14 px) | Sai extrinsics ᴮT_L, gồm cả lệch xoay (yaw) và lệch tịnh tiến ngang | Ở S0 robot đứng yên nên τ không gây lệch. So du của cọc gần và cọc xa rồi khớp du = a + b/Z: phần a (không đổi theo Z) là lệch xoay, phần b/Z là lệch tịnh tiến. Kết quả a = −13,4 px, b = −29,5 px·m, phân loại `both` (hình `fig_cp4_du_vs_Z.png`) | θ = −0,965°, d = −2,89 cm; RMS tái chiếu trước/sau khi sửa: 15,88 / 0,115 px | Quét lưới (θ, d) để RMS pixel ở S0 nhỏ nhất, rồi ghi ᴮT_L mới = make_T(rot_z(θ)·R, t + (0, d, 0)) | File calib: `results/calib_corrected.json` thay `T_B_L` trong `calib.json`. Không sửa code, không sửa driver. Sau va chạm: ghi lại một đoạn đứng yên, chạy lại `refine_extrinsics` và kiểm RMS ở S0 < 1 px |
| Khi chạy: lệch 0,096 m (độ dịch của cọc trong {W} ở S1 khi dùng τ = 0; RMS pixel ở τ = 0: S1 6,57 px, S3 104,9 px) | LiDAR gắn timestamp trễ hơn thời điểm đo thật một khoảng τ, nên pose nội suy bị lấy sai thời điểm | So độ dịch ở 1,5 m/s và 0,75 m/s: lệch do thời gian tỉ lệ với vận tốc (≈ v·τ), còn lệch hình học thì không. So đường cost theo τ: phẳng ở S0, đáy nhọn ở S3 (hình `fig_cp5_cost.png`) | τ = 63,75 ms; độ dịch ở S1/S2 = 9,6 cm / 5,0 cm (tỉ lệ 1,93 ≈ 2; τ suy ra từ từng đoạn: 64,3 / 66,8 ms) | Trừ τ khỏi `scan_stamp` (t_point = scan_stamp − τ + t_rel), nội suy pose đúng thời điểm từng điểm, deskew từng vòng quét | Driver LiDAR (bước gắn timestamp) hoặc bước bù τ khi đọc log, cộng với bước nội suy pose trong pipeline. Phía camera phải ghép theo `t_meas`, không theo `t_recv` |

Hình dẫn chứng: `results/fig_cp4_du_vs_Z.png`, `results/fig_cp5_cost.png`.

## 4. Đo được và không đo được

1. Vì sao từ dữ liệu này chỉ xác định được ᶜT_L, mà không tách được lỗi của ᴮT_L với lỗi của ᴮT_C? Phép chiếu điểm LiDAR lên ảnh chỉ dùng tích ᶜT_L = (ᴮT_C)⁻¹·ᴮT_L. Với mọi phép biến đổi X, cặp (X·ᴮT_L, X·ᴮT_C) cho cùng một ᶜT_L, nên cho cùng mọi pixel. Dữ liệu camera–LiDAR vì vậy không phân biệt được cảm biến nào lắp lệch so với thân robot. Muốn tách được phải có thêm tham chiếu gắn với {B}, ví dụ điểm mốc đo trên thân xe, mặt đất đã biết hoặc chuyển động có odometry (hiệu chuẩn hand-eye). Lab quy ước giữ nguyên ᴮT_C và dồn toàn bộ sai số vào ᴮT_L.
2. Vì sao đường cost theo τ phẳng ở S0, đáy thoải ở S2 và đáy nhọn ở S3? Sai τ một lượng Δ làm pose bị lấy lệch Δ giây. Độ dời mà nó gây ra bằng chuyển động của robot trong Δ giây. Theo `curves` trong `results/cp5_time.json`:
   - **S0** (đứng yên): pose không đổi nên cost gần như không đổi, 0,85–0,98 px trên cả dải −50…250 ms. Không có cực tiểu thật (điểm thấp nhất ở 18 ms chỉ là nhiễu).
   - **S2** (0,75 m/s, chạy thẳng): robot dời một đoạn v·Δ dọc trục quang, tức chỉ làm Z đổi. Pixel u = f·X/Z nên độ dịch ≈ f·X·v·Δ/Z². Đại lượng này nhỏ với cọc ở xa và cọc gần trục quang (X nhỏ). Ở S2, mọi cọc đều cách ≥ 7,1 m và |X|/Z² ≤ 0,03 m⁻¹. Vì vậy dù τ sai tới 186 ms, độ dịch chỉ cỡ 800·0,03·0,75·0,186 ≈ 3 px, và cost chỉ tăng từ 1,08 lên 1,90 px: đáy thoải. Cực tiểu riêng của S2 ở 48 ms, lệch 16 ms so với giá trị đúng, vì đáy quá thoải nên nhiễu đủ để dời cực tiểu.
   - **S1** (1,5 m/s, chạy thẳng): cost 1,05–23,97 px, cực tiểu ở 64 ms. Đáy rõ hơn S2 không chỉ vì vận tốc gấp đôi, mà chủ yếu vì robot đi sát qua cọc (Z nhỏ nhất 1,3 m, |X|/Z² tới 0,55 m⁻¹), nên các cọc gần đó dịch rất mạnh khi τ sai.
   - **S3** (quay 90°/s): độ lệch góc ω·Δ cho Δu ≈ f·ω·Δ, không giảm theo khoảng cách. Cost tăng từ 1,21 px lên 335 px và cực tiểu sắc tại 64 ms: đáy nhọn.
   
   Đường `total` có cực tiểu ở 63,75 ms, chủ yếu do S3 và S1 quyết định.
3. Nếu chỉ có log đứng yên thì tìm được gì, không tìm được gì? Muốn hiệu chuẩn lại sau va chạm thì log cần có những đoạn chuyển động nào? Với log đứng yên, ta tìm được extrinsics giữa hai cảm biến (θ, d qua ᶜT_L), tần số và khoảng mất mẫu của từng luồng, và bias gyro (trôi yaw). Ta không tìm được τ, vì cost theo τ phẳng, và không tách được lỗi ᴮT_L với ᴮT_C. Sau va chạm, log cần có:
   - một đoạn đứng yên để đo lại θ, d mà không lẫn τ;
   - một đoạn quay tại chỗ đủ nhanh (khoảng 90°/s) để đo τ chính xác;
   - một đoạn chạy thẳng ở hai tốc độ khác nhau để kiểm tra độ dịch tỉ lệ với v.
   
   Cọc mốc cần đặt ở nhiều khoảng cách (gần và xa) để tách lệch xoay với lệch tịnh tiến. Thứ tự đúng là hiệu chuẩn extrinsics trước, đo τ sau.
4. Trong `results/cp5_time.json`, τ theo calib ban đầu (`tau_initial_calib_ms`) là 76,75 ms. Chênh lệch ban đầu trừ đã sửa (`tau_delta_initial_minus_corrected_ms`) là 13,0 ms. Giải thích kết quả: khi dùng calib ban đầu, sai lệch hình học (θ = −0,965°, d = −2,89 cm, khoảng 15,9 px) vẫn còn. Bộ ước lượng τ chỉ có một tham số nên dùng τ để bù một phần sai lệch đó, nhất là ở S3. Khi quay đều với tốc độ ω, sai τ một lượng Δ làm cọc lệch đúng một góc ω·Δ theo phương ngang, giống hệt một lệch yaw. Vì vậy lệch yaw θ có thể bị "giải thích nhầm" thành độ lệch thời gian Δ ≈ θ/ω = 0,965° / (90°/s) ≈ 10,7 ms. Tôi đã kiểm tra lại bằng cách chạy `estimate_tau` với calib chỉ sửa một thành phần. Chỉ sửa θ thì τ = 66,75 ms (còn dư 3 ms do d). Chỉ sửa d thì τ = 73,75 ms (còn dư 10 ms do θ, khớp với ước tính 10,7 ms). Tổng cộng τ bị kéo lệch 13,0 ms, lớn hơn ngưỡng 10 ms và nằm trong khoảng 11–22 ms mà `BENCHMARK.md` nêu cho trường hợp quên sửa extrinsics. Sau khi sửa extrinsics (CP4), cost ở mọi đoạn xuống khoảng 1 px và τ = 63,75 ms. Hai cách ước lượng độc lập từ `world_shift` (64,3 ms ở S1, 66,8 ms ở S2) cũng khớp với giá trị này. Vì vậy phải sửa calib trước rồi mới đo thời gian.

## 5. Bốn lỗi cài sẵn

| Lỗi | Triệu chứng (thông báo của test trước khi sửa) | Nguyên nhân | Cách sửa |
|---|---|---|---|
| B1 `camera.normalize` | `test_normalize_b1`: "normalize sai với ảnh 1280×720: kiểm lại cx, cy lấy từ đâu trong K"; pixel (720, 400) cho ra (0,45; −0,3) thay vì (0,1; 0,05). Kéo theo `backproject` cho (4,5; −3; 10) thay vì (1; 0,5; 10), và `ray` không còn đi qua điểm 3D | cx và cy bị lấy đổi chỗ: dùng `K[1,2]` (= cy = 360) làm cx và `K[0,2]` (= cx = 640) làm cy. Test dùng ảnh vuông không phát hiện được vì khi đó cx = cy | Dùng cx = `K[0,2]`, cy = `K[1,2]` |
| B2 `frames.chain` | `test_chain_order_b2`: "chain(A, B) phải bằng A @ B: phép bên phải (B) được áp dụng trước"; phần tịnh tiến ra (1; 2) thay vì (−1; 0). Ví dụ slide 36 ra (1; 1,2; 6,6) thay vì (1; 0,3; 5,7) | Vòng lặp nhân trái `out = T @ out`, nên `chain(A, B, C)` thực tế ra C·B·A | Nhân phải: `out = out @ T` để được A·B·C |
| B3 `frames.R_B_from_C` | `test_R_B_from_C_slide29_b3`: "(1; 0,5; 10) trong {C} = (10; −1; −0,5) trong {B}: kiểm lại bảng đổi trục"; kết quả ra (10; +1; −0,5) | Hàng thứ hai là `[1, 0, 0]`, tức y_B = +x_C, trong khi đúng là y_B = −x_C. Ma trận cũ có det = −1: là phép phản xạ chứ không phải phép xoay | Đổi hàng thứ hai thành `[−1, 0, 0]`; det = +1 |
| B4 `timing.camera_time` | `test_camera_time_b4`: "ghép theo thời điểm đo, không theo lúc nhận"; ra [1,03; 2,03] thay vì [1,0; 2,0]. Kéo theo `estimate_tau` sai đúng 30 ms: P1 ra 69,75 ms thay vì 100 ms, P2 ra 50 ms thay vì 80 ms | Trả `t_recv` (lúc driver nhận ảnh, trễ 30 ms do truyền) thay vì `t_meas` (giữa lúc phơi sáng) | Trả `cam["t_meas"]` |

## 6. Đối chiếu dự đoán

1. **Đúng.** Tôi dự đoán lệch khi đứng yên do sai extrinsics (xoay hoặc tịnh tiến). Số đo cho thấy cả hai cùng có: θ = −0,965° và d = −2,89 cm. Sửa ᴮT_L làm RMS ở S0 giảm từ 15,88 px xuống 0,115 px. Vì robot đứng yên, τ không đóng góp: đường cost S0 phẳng (0,85–0,98 px).
2. **Đúng.** Lệch thêm khi chạy là do độ lệch thời gian, τ = 63,75 ms. Khi bù τ, độ dịch của cọc trong {W} ở S1 giảm từ 9,6 cm xuống 0,09 cm, và RMS ở S1 giảm từ 6,57 px xuống 1,05 px.
3. **Đúng phần chính, sai một chi tiết.** Với lệch hình học, quy luật đúng như dự đoán. Du đổi từ −18,6 px (cọc 5,7 m) đến −14,2 px (cọc 34,7 m): phần không đổi a = −13,4 px là lệch xoay (≈ f·tanθ, θ = −0,965°), phần b/Z với b = −29,5 px·m là lệch tịnh tiến (d = −2,89 cm). Chi tiết sai là phần trong ngoặc: tôi cho rằng lệch do độ trễ khi chạy thẳng cũng giảm theo 1/Z. Thật ra khi chạy thẳng, robot dời dọc trục quang nên chỉ Z thay đổi, và độ dịch pixel ≈ f·X·v·τ/Z², giảm nhanh hơn 1/Z và gần bằng 0 với cọc nằm gần trục quang. Đây là lý do đường cost của S2 (các cọc đều xa ≥ 7 m) rất thoải, xem mục 4.2.
4. **Đúng.** Độ dịch do τ tỉ lệ với vận tốc: 9,6 cm ở 1,5 m/s và 5,0 cm ở 0,75 m/s, tỉ lệ 1,93 ≈ 2. Ở S0 độ dịch bằng 0, còn lệch hình học không đổi theo vận tốc.
5. **Đúng.** S3 đo τ rõ nhất: cost tăng từ 1,21 px lên 335 px, đáy nhọn tại 64 ms. S1 đứng thứ hai (1,05–24 px). S2 thoải (1,08–1,90 px) và cực tiểu riêng ở 48 ms, lệch 16 ms. S0 phẳng, không đo được. Thứ tự S3 > S1 > S2 đúng như dự đoán, nhưng lý do S1 rõ hơn S2 không chỉ là vận tốc: ở S1 robot đi sát qua cọc (Z nhỏ nhất 1,3 m), còn ở S2 mọi cọc đều xa ≥ 7 m.
6. **Đúng.** Encoder chỉ sai 0,30 m sau 30 s, so với IMU 24,71 m và giữ mẫu GNSS cuối 45,00 m.

## 7. Deskew

RMS khoảng cách từ điểm tường tới đường thẳng, trước/sau deskew: 0,141 / 0,0165 m (`results/cp5_deskew.json`, đoạn S3, trung vị trên 32 vòng quét).

Deskew sửa được gì, không sửa được gì: deskew sửa méo do robot chuyển động *trong* một vòng quét 100 ms. Khi quay 90°/s, đầu và cuối vòng quét lệch nhau 9° nên tường bị cong (RMS 14,1 cm). Đưa mọi điểm về pose tại t0 làm tường thẳng lại (1,65 cm). Deskew không sửa được:
- extrinsics sai, vì mọi điểm vẫn bị xoay hoặc dịch như nhau;
- τ sai, vì deskew dùng chính τ để biết t0, nên τ sai làm t0 sai và toàn bộ vòng quét bị đặt vào sai pose;
- sai số của odometry;
- vật đang chuyển động trong cảnh;
- lệch giữa các vòng quét với nhau.

Phần dư khoảng 1,65 cm nhiều khả năng đến từ nhiễu đo khoảng cách của LiDAR và nhiễu odometry. Ngưỡng chấm là 3 cm.

## 8. Giới hạn

Log mô phỏng này khác robot thật ở những điểm nào, và các khác biệt đó ảnh hưởng thế nào tới kết luận của bạn?
- **Odometry được coi là đúng** (nhiễu 2 mm, 0,03°). Trên robot thật, odometry có trượt bánh và trôi, nên sai số pose sẽ lẫn vào τ và vào deskew.
- **Điểm LiDAR đã được phân đoạn sẵn** và cọc phản quang đứng yên thay cho người. Thực tế phải tự phân đoạn và phát hiện vật, nên tâm cọc có thêm nhiễu và có lúc ghép sai.
- **τ được giả định không đổi**, trong khi độ trễ của driver thật có thể dao động (jitter) hoặc trôi theo đồng hồ. Khi đó một giá trị τ không đủ, cần đồng bộ phần cứng (PTP/PPS) hoặc ước lượng liên tục.
- **Chỉ có lệch yaw và lệch ngang (θ, d).** Thật ra có đủ 6 bậc tự do, gồm cả lệch roll/pitch và lệch chiều cao, làm cọc lệch theo phương v, và camera còn có méo ống kính (`dist` trong log đều bằng 0).
- **Mặt đất phẳng, cảnh tĩnh, robot chỉ chạy theo trục x.** Phép đo `world_shift` dọc x chỉ đúng với cách chạy này.
- **Mỗi người chỉ có một log** với 5 cọc ghép được ở S0, nên ước lượng d dựa vào ít khoảng cách.

Vì vậy các con số θ, d, τ ở đây chính xác hơn mức có thể đạt trên robot thật. Kết luận định tính vẫn đúng: lệch hình học không đổi theo vận tốc, lệch thời gian tỉ lệ với vận tốc, và phải sửa calib trước khi đo τ.
