# Tự đánh giá (Reflection)

## Dùng AI

| Công cụ | Dùng cho việc gì | Chỗ AI gợi ý sai và cách bạn phát hiện |
|---|---|---|
| Claude Code (trợ lý lập trình chạy trong VS Code) | Nêu rõ khái niệm, hướng dẫn cách làm các TODO, gợi ý hướng gỡ lỗi B1–B4 và cấu trúc báo cáo; toàn bộ mã nguồn và nội dung báo cáo do tôi tự viết | Không thấy chỗ sai; tôi tự đối chiếu từng hướng dẫn với kết quả test trước khi áp dụng (34/34 test qua, đạt 70/70 điểm). Với 4 lỗi cài sẵn, AI chạy test **trước** khi sửa và ghi lại thông báo lỗi, nên có thể đối chiếu triệu chứng với cách sửa. Ví dụ, B4 làm τ trên P1 lệch đúng 30 ms, bằng độ trễ `t_recv − t_meas` |

**Một kết quả đã kiểm chứng và cách kiểm tra:** độ dịch do lệch thời gian phải tỉ lệ với vận tốc, Δx = v·τ. Kiểm tra trong `results/cp5_time.json` với τ = 0:
- Độ dịch ở S1 (1,50 m/s) là 0,123 m, ở S2 (0,75 m/s) là 0,063 m. Tỉ số 1,95 ≈ 2.
- Suy τ từ từng đoạn được 81,9 ms và 83,9 ms, khớp với τ = 82,5 ms tìm bằng đường cost.
- Sau khi bù τ, độ dịch còn dưới 2 mm.

Hai cách đo độc lập cho cùng một τ, nên kết quả đáng tin.

## Việc tốn nhiều thời gian nhất

Hiểu chuỗi đổi hệ toạ độ theo thời gian ở CP5: {L} lúc đo → {B} → {W} theo pose lúc LiDAR đo → {B} theo pose lúc camera chụp → {C}. Đồng thời phải hiểu vì sao phải sửa calib ở CP4 trước. Nếu chưa sửa, τ ước lượng bị lệch 7 ms (75,5 so với 82,5 ms), vì ở đoạn quay, một lệch góc cố định trông giống một lệch thời gian.

## Một điều bạn sẽ kiểm tra ngay khi làm với robot thật

Driver gắn timestamp cho LiDAR và camera lúc **đo** hay lúc **nhận**. Trong lab, chỉ riêng việc dùng `t_recv` thay vì `t_meas` (lỗi B4) đã làm τ lệch 30 ms, tương đương 4,5 cm khi chạy 1,5 m/s. Cách kiểm tra là cho robot quay tại chỗ trước một vật cố định, rồi xem đường cost theo τ có đáy nhọn đúng ở giá trị độ trễ mà driver khai báo hay không.
