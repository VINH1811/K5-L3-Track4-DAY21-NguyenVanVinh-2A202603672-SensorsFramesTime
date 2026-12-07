# Báo cáo Lab Day 21: Cảm biến, hệ toạ độ và thời gian

## 1. Dự đoán

Điền mục này **trước** khi viết mã, và không sửa lại sau đó. Bạn sẽ đối chiếu dự đoán với kết quả ở mục 6.

| # | Câu hỏi | Dự đoán và lý do |
|---|---|---|
| 1 | Robot đứng yên mà điểm LiDAR vẫn lệch khỏi cọc trong ảnh. Nguyên nhân là gì? | LiDAR lắp lệch vị trí hoặc góc (sai extrinsics), vì khi đứng yên thì thời gian không làm điểm dịch đi |
| 2 | Khi robot chạy, điểm LiDAR lệch thêm theo hướng chạy. Nguyên nhân là gì? | Timestamp LiDAR trễ hoặc lệch so với camera: robot đã đi thêm một đoạn trong khoảng trễ đó |
| 3 | Loại lệch nào thay đổi theo khoảng cách tới vật, và thay đổi thế nào? | Lệch tịnh tiến: vật càng xa lệch càng ít; lệch xoay gần như không đổi theo khoảng cách |
| 4 | Loại lệch nào thay đổi theo vận tốc, và thay đổi thế nào? | Lệch thời gian, tỉ lệ thuận với vận tốc: chạy nhanh gấp đôi thì lệch gấp đôi |
| 5 | Đoạn nào (S0 đứng yên, S1 chạy 1,5 m/s, S2 chạy 0,75 m/s, S3 quay 90°/s) đo độ lệch thời gian rõ nhất? | S3 (quay 90°/s) |
| 6 | Khi mất GNSS 30 s, nguồn nào đáng tin nhất: IMU, encoder hay giữ nguyên mẫu GNSS cuối? | Encoder |

## 2. Cảm biến (CP1)

Lấy số từ `results/cp1_sensors.json`:

| Luồng | Tần số đo được (Hz) | Khoảng mất mẫu (thời điểm, độ dài) | Độ cũ p95 của mẫu khi có ảnh (ms) |
|---|---|---|---|
| camera | 29,99 (chu kỳ trung vị 33,35 ms, jitter p95 0,58 ms) | 2 khoảng: t = 4,97 s dài 66,6 ms; t = 8,84 s dài 67,1 ms (mỗi chỗ mất 1 khung) | — |
| LiDAR | 10,00 | không có | 78,5 |
| odom | 100,00 | không có | 9,8 |
| GNSS | 10,00 | 1 khoảng: t = 11,95 s dài 3,10 s (mất tín hiệu dưới mái che) | 2052,2 |

Sai số vị trí sau 30 s mất GNSS (m): IMU 21,96, encoder 0,48, giữ mẫu GNSS cuối 45,00.

Vì sao sai số vị trí của IMU tăng theo t²: bias gia tốc b không đổi, nên tích phân lần 1 cho sai số vận tốc b·t, tích phân lần 2 cho sai số vị trí ½·b·t². Thời gian gấp đôi thì sai số gấp bốn. Trên log này, robot chạy 45 m trong 30 s mà IMU lệch 21,96 m; con số này ứng với bias khoảng 2·21,96/30² ≈ 0,049 m/s². Trong khi đó, sai số encoder chỉ tăng tuyến tính theo quãng đường (sai hệ số tỉ lệ khoảng 1 %, 0,48 m trên 45 m). Gyro cũng trôi: khi đứng yên ở S0, bias ước lượng là 0,0149 rad/s, tức khoảng 51° sau 60 s nếu không bù.

## 3. Bảng chẩn đoán (CP4, CP5)

| Triệu chứng | Nguyên nhân | Phép thử để phân biệt | Số đo trên log của bạn | Cách sửa | Sửa ở đâu |
|---|---|---|---|---|---|
| Đứng yên: lệch 9,4–14,0 px (Δu, cọc gần lệch ít, cọc xa lệch nhiều; Δv < 0,15 px) | Sai extrinsics ᴮT_L: LiDAR lắp lệch góc yaw θ và lệch ngang d | Ở S0 robot đứng yên nên thời gian không gây lệch. Fit Δu = a + b/Z trên 5 cọc ở Z = 5,7 … 34,7 m: a = 14,93 px là phần không đổi theo khoảng cách (lệch xoay), b = −31,6 px·m là phần giảm theo 1/Z (lệch tịnh tiến), nên kind = "both". Xem `fig_cp4_du_vs_Z.png` | θ = 1,075°, d = −4,91 cm; RMS tái chiếu trước/sau khi sửa: 12,53 / 0,081 px | Quét lưới (θ, d) cực tiểu RMS pixel ở S0, ghi ᴮT_L mới = rot_z(θ)·R cũ, t cũ + (0, d, 0) vào `results/calib_corrected.json` | File calib (extrinsics ᴮT_L), không sửa code driver |
| Khi chạy: lệch 0,123 m theo hướng chạy ở 1,5 m/s (τ giả định = 0) | Timestamp LiDAR trễ hơn lúc đo thật một khoảng τ, nên pose dùng để đưa điểm sang {W} là pose ở thời điểm muộn hơn | So hai vận tốc: độ dịch tỉ lệ thuận với v (S1/S2 = 1,95 ≈ 1,5/0,75). Lệch hình học không phụ thuộc vận tốc. Đường cost theo τ: S0 phẳng, S3 có đáy nhọn ở 82 ms. Xem `fig_cp5_cost.png` | τ = 82,5 ms; độ dịch ở S1/S2 = 0,123 m / 0,063 m (tỉ số 1,95); suy từ từng đoạn: τ_S1 = 81,9 ms, τ_S2 = 83,9 ms. Sau khi bù τ, độ dịch còn −0,4 mm / 1,4 mm | Trừ τ khỏi scan_stamp (t_point = scan_stamp − τ + t_rel) trước khi nội suy pose; ghép ảnh theo t_meas | Driver gắn timestamp của LiDAR (gắn lúc đo, không phải lúc nhận), và bước ghép theo thời gian dùng nội suy pose |

Hình dẫn chứng: `results/fig_cp4_du_vs_Z.png`, `results/fig_cp5_cost.png`.

## 4. Đo được và không đo được

1. Camera và LiDAR chỉ cho biết vị trí cùng một vật trong hai cảm biến, nên dữ liệu chỉ ràng buộc ᶜT_L = (ᴮT_C)⁻¹·ᴮT_L. Một sai số E áp vào cả hai (ᴮT_L → E·ᴮT_L, ᴮT_C → E·ᴮT_C) cho cùng ᶜT_L và cùng mọi pixel, nên không tách được lỗi thuộc ᴮT_L hay ᴮT_C. Muốn tách, cần một tham chiếu gắn với {B}, ví dụ mặt đất hoặc odometry khi robot quay (hand–eye calibration). Vì vậy lab quy ước giữ ᴮT_C và dồn toàn bộ sai số vào ᴮT_L.
2. Theo `curves` trong `results/cp5_time.json`:
   - **S0 phẳng**: 0,85–0,92 px trên toàn dải −50…250 ms. Khi đứng yên, pose không đổi theo thời gian, nên đổi τ không làm đổi phép chiếu.
   - **S2 đáy thoải**: 1,13 px ở 80 ms, 1,34 px ở τ = 0, 1,58 px ở −50 ms. Ở 0,75 m/s, robot chạy thẳng về phía cọc, nên sai τ chủ yếu đổi độ sâu, còn độ đổi pixel nhỏ.
   - **S1 dốc hơn** (0,99 px ở 84 ms, 8,47 px ở τ = 0, 21,1 px ở 250 ms), vì vận tốc gấp đôi.
   - **S3 đáy nhọn**: 1,55 px ở 82 ms, 135,6 px ở τ = 0, 220 px ở −50 ms. Khi quay 90°/s, sai 1 ms làm hướng nhìn lệch 0,09°, tức khoảng 1,26 px với f = 800, và mức lệch này như nhau cho mọi cọc, kể cả cọc xa. Đây là đoạn đo τ rõ nhất.
3. Chỉ có log đứng yên thì tìm được sai số hình học của ᶜT_L, tức θ và d (CP4), tần số và độ cũ của các luồng, và bias gyro. Không tìm được τ, vì đường cost ở S0 phẳng. Muốn hiệu chuẩn lại sau va chạm, log cần có: (a) một đoạn đứng yên trước các cọc ở nhiều khoảng cách, gần và xa, để tách θ với d; (b) một đoạn quay tại chỗ, nhanh và đủ lâu, để đo τ sắc nét; (c) hai đoạn chạy thẳng ở hai vận tốc khác nhau để kiểm chéo: độ dịch phải tỉ lệ với v.
4. Trong `results/cp5_time.json`, τ theo calib ban đầu (`tau_initial_calib_ms`) là 75,5 ms. Chênh lệch ban đầu trừ đã sửa (`tau_delta_initial_minus_corrected_ms`) là −7,0 ms. Giải thích kết quả: khi chưa sửa calib, ảnh LiDAR còn lệch góc θ = 1,075°. Ở S3, robot quay 90°/s, nên một lệch góc cố định trông giống một lệch thời gian 1,075/90 ≈ 11,9 ms. Bộ ước lượng τ "mượn" một phần lệch hình học này, nên τ bị kéo lệch 7 ms (không đủ 11,9 ms vì S1, S2 và phần tịnh tiến d kéo về phía khác). Bài học: phải sửa calib hình học (CP4, đo ở S0) trước, rồi mới đo τ.

## 5. Bốn lỗi cài sẵn

| Lỗi | Triệu chứng (thông báo của test trước khi sửa) | Nguyên nhân | Cách sửa |
|---|---|---|---|
| B1 `camera.normalize` | `normalize sai với ảnh 1280×720: kiểm lại cx, cy lấy từ đâu trong K (lỗi cài sẵn B1)`: ra (0,45; −0,3) thay vì (0,1; 0,05); kéo theo test `backproject` và `ray` cũng sai | Lấy cx từ K[1, 2] và cy từ K[0, 2], tức đảo chỗ hai giá trị. Với ảnh vuông cx = cy nên lỗi không lộ ra; ảnh 1280×720 có cx = 640 ≠ cy = 360 mới lộ | x = (u − K[0, 2])/K[0, 0], y = (v − K[1, 2])/K[1, 1] |
| B2 `frames.chain` | `chain(A, B) phải bằng A @ B: phép bên phải (B) được áp dụng trước (lỗi cài sẵn B2)`; kéo theo slide 36 ra sai | Vòng lặp tính `out = T @ out`, nên chain(A, B) = B @ A, đảo thứ tự | `out = out @ T` để chain(A, B, C) = A @ B @ C |
| B3 `frames.R_B_from_C` | `(1; 0,5; 10) trong {C} = (10; −1; −0,5) trong {B}: kiểm lại bảng đổi trục (lỗi cài sẵn B3)` | Hàng thứ hai là [1, 0, 0] (y_B = +x_C) | Theo slide 29, y_B = −x_C, nên hàng thứ hai phải là [−1, 0, 0] |
| B4 `timing.camera_time` | `ghép theo thời điểm đo, không theo lúc nhận (lỗi cài sẵn B4)`; kéo theo τ ước lượng trên P1 lệch 30,25 ms (69,75 ms thay vì khoảng 100 ms) | Trả `t_recv` (lúc driver nhận ảnh, trễ hơn lúc đo 30 ms) thay vì `t_meas` | Trả `cam["t_meas"]`. Độ trễ 30 ms này không còn bị cộng vào τ |

## 6. Đối chiếu dự đoán

Với từng dự đoán ở mục 1: đúng hay sai, và vì sao (dẫn số đo).

| # | Dự đoán | Kết quả | Số đo trên log |
|---|---|---|---|
| 1 | Sai extrinsics | **Đúng** | Ở S0 vẫn lệch Δu = 9,4–14,0 px. Đường cost theo τ ở S0 phẳng (0,85–0,92 px trên −50…250 ms), nên thời gian không giải thích được phần lệch này. Sửa ᴮT_L (θ = 1,075°, d = −4,91 cm) làm RMS giảm từ 12,53 px còn 0,08 px |
| 2 | Lệch timestamp LiDAR | **Đúng** | τ = 82,5 ms. Với τ = 0, cọc dịch 0,123 m theo hướng chạy ở S1; sau khi bù τ, độ dịch còn −0,4 mm. RMS ở S3 giảm từ 135,6 px (τ = 0) còn 1,25 px |
| 3 | Lệch tịnh tiến giảm theo khoảng cách, lệch xoay không đổi | **Đúng** | Fit Δu = a + b/Z: a = 14,93 px (lệch xoay, không đổi theo Z), b = −31,6 px·m (lệch tịnh tiến). Phần b/Z là −5,6 px ở cọc Z = 5,7 m nhưng chỉ còn −0,9 px ở Z = 34,7 m, nên cọc gần lệch 9,4 px, cọc xa lệch 14,0 px (`fig_cp4_du_vs_Z.png`). Lưu ý: d âm nên trên log này lệch tịnh tiến *kéo giảm* Δu ở cọc gần, chứ không cộng thêm |
| 4 | Lệch thời gian tỉ lệ thuận với vận tốc | **Đúng** | Với τ = 0: độ dịch ở S1 (1,50 m/s) là 0,123 m, ở S2 (0,75 m/s) là 0,063 m, tỉ số 1,95 ≈ 2. Mỗi đoạn suy ra τ gần như nhau (81,9 và 83,9 ms), đúng với Δx = v·τ |
| 5 | S3 đo τ rõ nhất | **Đúng** | Đường cost của S3 nhọn nhất: 1,55 px ở 82 ms, lên tới 135,6 px ở τ = 0. S2 rất thoải: 1,13 px ở 80 ms, chỉ 1,34 px ở τ = 0. S0 phẳng (`fig_cp5_cost.png`). Khi quay, sai 1 ms làm lệch khoảng 1,26 px với mọi cọc, kể cả cọc xa; khi chạy thẳng về phía cọc, sai τ chủ yếu đổi độ sâu nên đổi pixel ít |
| 6 | Encoder | **Đúng** | Sau 30 s mất GNSS (quãng đường thật 45 m): encoder sai 0,48 m, IMU sai 21,96 m, giữ mẫu GNSS cuối sai 45,0 m. Sai số IMU tăng theo t² do bias gia tốc bị tích phân hai lần; encoder chỉ sai theo hệ số tỉ lệ (khoảng 1 % quãng đường) |

Cả 6 dự đoán đều đúng về hướng. Điều mình không đoán trước được là độ lớn: phần lệch tịnh tiến (d = −4,9 cm) có dấu ngược với phần lệch xoay, nên làm cọc gần lệch *ít* hơn. Ngoài ra, nếu chưa sửa calib thì τ ước lượng bị kéo lệch 7 ms (75,5 so với 82,5 ms). Vì vậy thứ tự đúng là sửa hình học trước, rồi mới đo thời gian.

## 7. Deskew

RMS khoảng cách từ điểm tường tới đường thẳng, trước/sau deskew: 0,141 / 0,017 m (`results/cp5_deskew.json`, đoạn S3, trung vị trên 32 vòng quét).

Deskew sửa được gì, không sửa được gì: trong 100 ms của một vòng quét ở S3, robot quay 9°. Vì vậy các điểm tường đo đầu vòng và cuối vòng nằm ở hai hướng khác nhau, và tường bị cong. Deskew đưa từng điểm về {B} tại thời điểm đầu vòng bằng pose nội suy tại t0 + t_rel, nên tường thẳng lại (14,1 cm → 1,7 cm, `fig_cp5_deskew.png`). Deskew chỉ sửa méo **bên trong** một vòng quét và cần τ cùng ᴮT_L đúng: nếu τ sai, mọi điểm vẫn bị đặt sai pose như nhau. Nó không sửa được lệch giữa các vòng quét hoặc giữa LiDAR với camera (việc đó cần bù τ khi ghép), không sửa sai số extrinsics, và không sửa được vật thể tự chuyển động.

## 8. Giới hạn

Log mô phỏng này khác robot thật ở những điểm nào, và các khác biệt đó ảnh hưởng thế nào tới kết luận của bạn?

- **Odometry được coi là chuẩn** (nhiễu 2 mm, 0,03°). Trên robot thật, odometry trượt bánh và trôi, nên sai số pose lẫn vào ước lượng τ, nhất là ở đoạn quay.
- **τ không đổi.** Thực tế độ trễ driver dao động theo tải CPU và mạng, nên cần ước lượng lại định kỳ hoặc ước lượng trực tuyến.
- **Mặt đất phẳng, chỉ lệch yaw và lệch ngang.** Robot thật có thể lệch cả pitch, roll và chiều cao; khi đó cần thêm cọc ở nhiều độ cao và mô hình nhiều tham số hơn.
- **Không có méo ống kính** (`dist` toàn 0) và cọc đã được phân đoạn sẵn. Thực tế phải hiệu chuẩn méo ống kính, và việc phát hiện, ghép cặp cọc sẽ có sai sót, làm RMS sau khi sửa lớn hơn 0,08 px.
- **Cọc đứng yên.** Với người đi bộ thật, vật tự chuyển động làm lẫn lệch thời gian với chuyển động của vật.

Các kết luận định tính vẫn đúng: lệch xoay không phụ thuộc khoảng cách, lệch tịnh tiến giảm theo 1/Z, lệch thời gian tỉ lệ với vận tốc, và đoạn quay đo τ tốt nhất. Còn các con số cụ thể (θ, d, τ, RMS) chỉ đúng cho log mô phỏng này.
