# Tự đánh giá (Reflection)

## Dùng AI

| Công cụ | Dùng cho việc gì | Chỗ AI gợi ý sai và cách bạn phát hiện |
|---|---|---|
| Antigravity (Gemini) | Giải thích yêu cầu lab, kiểm tra quy ước tên repo, hỗ trợ cài đặt các hàm toán học/xử lý chuỗi cảm biến–camera–hệ toạ độ–extrinsics–thời gian (CP1–CP5) và hai bài làm thêm Stretch (ST2 cross-correlation, ST3 mô phỏng hiệu chuẩn bàn cờ), đọc thông báo lỗi pytest của 4 lỗi B1–B4, và đối chiếu số liệu từ `results/` vào báo cáo. Không đưa `tests/fixtures/` hay log của học viên khác cho AI. | Không gặp lỗi nghiêm trọng làm sai kết quả cuối; tuy nhiên trong quá trình làm vẫn phải tự rà soát kỹ các điểm dễ nhầm dấu như: dấu của $(\theta, d)$ trong phép chiếu `du = u_lidar - u_cam` của `classify_offset`/`refine_extrinsics`, dấu của $\tau$ trong công thức `tau_S1 = tau + dx_S1 / v_S1` ở `world_shift`, thứ tự nhân ma trận `out @ T` khi sửa lỗi B2 trong `frames.chain`, và ảnh hưởng của `t_rel` + méo vòng quét tường khi làm ST2. |

**Kết quả đã tự kiểm chứng và cách kiểm tra:**
1. Chạy `python run.py check CP0` đến `CP5` trước và sau khi sửa từng lỗi B1–B4 để đối chiếu tận mắt triệu chứng lỗi (ví dụ trước khi sửa B4, `estimate_tau` lệch đúng `30 ms` tương ứng độ trễ `t_recv - t_meas`; sau khi sửa, `evaluate.py` đạt `70.0/70.0` với sai số $\Delta\tau = 0{,}0\text{ ms}$ và $|\Delta\theta| \le 0{,}004^\circ$).
2. Kiểm chứng chéo kết quả trên log riêng `2A202603958` bằng công thức vật lý độc lập:
   - Tỉ số độ dời `dx_S1 / dx_S2 = 0,1936 / 0,0950 = 2,04`, khớp với tỉ số vận tốc `v_S1 / v_S2 = 1,50 / 0,75 = 2,00`, và cả hai đoạn đều cho $\tau \approx 127\text{–}129\text{ ms}$, trùng khớp với kết quả tối ưu đường cost `129,5 ms`.
   - Chênh lệch `tau_delta_initial_minus_corrected_ms = 16,5 ms` khớp với ước lượng lý thuyết từ sai số góc lắp đặt bị hấp thụ vào S3: $|\theta|/\omega = 1{,}346^\circ / 90^\circ/\text{s} \approx 15{,}0\text{ ms}$ (cộng thêm phần đóng góp nhỏ của $d = -4{,}29\text{ cm}$).
3. Chạy `python run.py all` và `python run.py submit-check` để xác nhận toàn bộ tệp frozen nguyên vẹn, không sửa tay `results/` và mọi số liệu trong báo cáo khớp với JSON sinh ra từ MSHV `2A202603958`.

## Việc tốn nhiều thời gian nhất

Kiểm tra chặt chẽ quy ước dấu và chuỗi biến đổi hệ toạ độ ở CP3–CP5: cụ thể là đổi trục `{C}` optical $\leftrightarrow$ `{B}` body, nghịch đảo pose `{W} → {B}` trong `project_center_at_camera_time` và `deskew_scan` (đảm bảo dùng `Rᵀ·(p_W - t)` theo dạng batch `einsum`), và hiểu rõ vì sao sai số extrinsics tĩnh lại làm lệch kết quả ước lượng thời gian $\tau$ đi `16,5 ms` nếu không hiệu chuẩn trên đoạn đứng yên trước.

## Một điều bạn sẽ kiểm tra ngay khi làm với robot thật

Kiểm tra **đồng bộ đồng hồ và nguồn timestamp phần cứng** của từng cảm biến (driver đang gắn timestamp lúc đo phần cứng/PTP-PPS hay lúc nhận gói tin trên CPU như lỗi B4), kết hợp chạy bài kiểm nhanh gồm một đoạn đứng yên (nhiều khoảng cách) và một đoạn quay tại chỗ để xác minh cả `RMS` tái chiếu lẫn độ thẳng tường sau `deskew` trước khi đưa robot vào vận hành.
