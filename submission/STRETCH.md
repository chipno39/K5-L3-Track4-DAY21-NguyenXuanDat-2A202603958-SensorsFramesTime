# Báo cáo Stretch (ST2 & ST3)

Tài liệu này trình bày kết quả hai bài làm thêm **ST2 (+5 điểm)** và **ST3 (+3 điểm)** cho MSHV `2A202603958`.

- Mã nguồn: `stretch/xcorr_offset.py`, `stretch/calib_coverage.py`
- Số đo minh chứng: `results/stretch_ST2.json`, `results/stretch_ST3.json`
- Hình minh hoạ: `results/fig_stretch_ST2.png`, `results/fig_stretch_ST3.png`

---

## ST2 · Ước lượng τ bằng cross-correlation yaw-rate (không dùng camera)

### 1. Phương pháp

Thay vì chiếu điểm LiDAR lên ảnh camera như `estimate_tau` ở CP5, ta ước lượng $\tau$ hoàn toàn từ **LiDAR và odometry**:

1. **Tính tốc độ quay từ LiDAR ($\omega_{\text{lidar}}$):** Với mỗi cọc được phát hiện ở hai vòng quét liên tiếp $(s, s+1)$ trong cửa sổ quanh đoạn quay S3 (`15,50–20,984 s`, gồm đoạn trước quay $0^\circ/\text{s}$, pha tăng tốc góc, lõi quay đều $90^\circ/\text{s}$ và pha giảm tốc góc), lấy góc phương vị $\alpha_k(s) = \text{atan2}(y_L, x_L)$ và thời điểm đo thô $t_{\text{raw}}(s) = \text{scan\_stamp}[s] + t_{\text{rel}}$. Vì robot quay ngược chiều kim đồng hồ làm cọc quay theo chiều ngược lại trong `{L}`:
   $$\omega_{\text{lidar}} = -\frac{\text{wrap}(\alpha_k(s+1) - \alpha_k(s))}{t_{\text{raw}}(s+1) - t_{\text{raw}}(s)}$$
2. **Ghép đúng khoảng thời gian với odometry ($\omega_{\text{odom}}(\tau)$):** Với mỗi giá trị thử $\tau \in [-50, 250]\text{ ms}$ (bước $0{,}25\text{ ms}$), tính tốc độ quay trung bình của odometry trên đúng cùng khoảng đo $[t_1 - \tau, t_2 - \tau]$:
   $$\omega_{\text{odom}}(\tau) = \frac{\psi_{\text{odom}}(t_2 - \tau) - \psi_{\text{odom}}(t_1 - \tau)}{t_2 - t_1}$$
3. Tìm $\tau$ cực đại hoá hệ số tương quan Pearson $r(\tau)$ và kiểm tra chéo với $\tau$ cực tiểu hoá RMSE tốc độ góc. Đồng thời thử thêm phương pháp dùng **góc đường thẳng tường (chưa deskew)**, đoạn **không quay S0–S2**, và **lõi quay đều S3** (bỏ 2 biên chuyển tiếp) để đối chứng.

### 2. Kết quả đo (`results/stretch_ST2.json`, `results/fig_stretch_ST2.png`)

| Trường hợp thử nghiệm | Số mẫu | $\tau_{\text{xcorr}}$ (ms) | Đỉnh Pearson $r$ | $\tau_{\text{RMSE}}$ (ms) | RMSE nhỏ nhất (°/s) | Chênh so với `estimate_tau` CP5 (`129,50 ms`) |
|---|---:|---:|---:|---:|---:|---:|
| **Cọc quanh S3 (chính)** | 325 | **129,25** | **0,9992** | **129,75** | **1,70** *(tại 0 ms: 10,39)* | **−0,25 ms** *(RMSE: +0,25 ms)* |
| Tường quanh S3 (chưa deskew) | 55 | 138,00 | 0,9955 | 138,00 | 3,88 *(tại 0 ms: 11,29)* | +8,50 ms |
| Đoạn không quay S0–S2 (tường) | 161 | −38,25 | 0,1841 | −42,00 | 0,23 | Không đo được (nhiễu) |
| Lõi quay đều S3 (bỏ biên tăng/giảm tốc) | 174 | −35,50 | 0,1426 | 116,75 | 0,90 | Không đo được (thiếu biến thiên $\omega$) |

### 3. So sánh với `estimate_tau` và giải thích

- **Độ chính xác tương đương CP5 mà không cần camera:** Phương pháp cross-correlation từ góc cọc cho $\tau = 129{,}25\text{ ms}$ (đỉnh $r = 0{,}9992$, RMSE tốc độ góc giảm từ $10{,}39^\circ/\text{s}$ xuống $1{,}70^\circ/\text{s}$), chỉ chênh **$-0{,}25\text{ ms}$** so với `estimate_tau = 129,50 ms` của CP5 — hoàn toàn độc lập với camera và extrinsics camera–LiDAR!
- **Vì sao phương pháp góc tường chưa deskew bị lệch $+8{,}5\text{ ms}$:** Mỗi cọc nhỏ gọn nên các điểm quét trên cọc gần như tức thời (sai lệch $t_{\text{rel}}$ chỉ ~1–2 ms). Ngược lại, bức tường trải dài qua góc phương vị rộng nên bị méo (skew) trong vòng quét $100\text{ ms}$; hướng đường thẳng fit bằng PCA bị chi phối mạnh bởi hai đầu tường có $t_{\text{rel}}$ lệch khỏi giá trị trung bình, kéo $\tau$ ước lượng lên $138{,}0\text{ ms}$.
- **Vì sao cách này chỉ dùng được khi robot quay (và cần có biến thiên tốc độ quay):**
  1. Ở các đoạn **không quay (S0–S2)**, $\omega_{\text{odom}}(t) \approx 0$ chỉ còn nhiễu, không có tín hiệu quay để đối chiếu nên tương quan đỉnh chỉ là $r = 0{,}184$ (nhiễu thuần tuý). Ngoài ra khi chạy thẳng, góc phương vị của cọc thay đổi do **thị sai tịnh tiến (parallax)** chứ không phải do quay, làm sai lệch $\omega_{\text{lidar}}$.
  2. Sâu hơn nữa, ngay cả **trong lõi đoạn S3 khi robot quay đều $90^\circ/\text{s}$**, vì $\omega(t) \approx \text{const}$ nên dịch chuỗi thời gian $\omega(t - \tau)$ hầu như không làm thay đổi dạng sóng, khiến đỉnh tương quan tụt xuống $r = 0{,}143$. Cross-correlation tốc độ góc thực chất cần **gia tốc góc $\dot{\omega} \ne 0$** (chuyển tiếp bắt đầu quay và dừng quay) để định vị sắc nét độ dịch $\tau$.

---

## ST3 · RMS tái chiếu thấp chưa chắc calibration đúng

### 1. Thiết lập mô phỏng

Mô phỏng hiệu chuẩn camera `1280 × 720` có tham số thật $f = 800\text{ px}$, $(c_x, c_y) = (640, 360)$, méo xuyên tâm $k_1 = -0{,}15$ bằng bàn cờ $8 \times 6$ góc (ô $6\text{ cm}$), 15 góc chụp mỗi lượt, nhiễu phát hiện góc $\sigma = 0{,}30\text{ px}$ (sàn RMS 2D lý thuyết $\sqrt{2}\sigma \approx 0{,}424\text{ px}$), lặp qua **12 lượt Monte Carlo** với bộ tối ưu phi tuyến Levenberg–Marquardt (ước lượng đồng thời $f, c_x, c_y, k_1$ và 15 pose bàn cờ):

- **Cách 1 (`center_only`):** Bàn cờ chỉ nằm trong vùng giữa ảnh ($u \in [400, 880]$, $v \in [220, 500]$), góc nghiêng nhỏ ($\le 8^\circ$).
- **Cách 2 (`full_coverage`):** Bàn cờ phủ đều trung tâm, rìa và 4 góc ảnh ($u \in [25, 1255]$, $v \in [25, 695]$), góc nghiêng đa dạng (tới $\pm 32^\circ$).

Sau mỗi lượt hiệu chuẩn, ngoài **RMS tái chiếu trên tập ảnh hiệu chuẩn (`train_rms_px`)**, ta đánh giá thêm **sai số tiêu cự $|\hat{f} - f_{\text{true}}|$**, **sai số $|\hat{k}_1 - k_{1,\text{true}}|$**, và **RMS tái chiếu kiểm thử trên lưới 117 điểm phủ đều toàn khung ảnh (`test_rms_full_px`)**.

### 2. Kết quả đo (`results/stretch_ST3.json`, `results/fig_stretch_ST3.png`)

| Chỉ số (trung bình ± độ lệch chuẩn qua 12 lượt) | Cách 1: Chỉ giữa ảnh (`center_only`) | Cách 2: Phủ đều ảnh (`full_coverage`) | Tỉ số Cách 1 / Cách 2 |
|---|---:|---:|---:|
| **RMS tái chiếu tập calib** (`train_rms_px`) | **0,410 ± 0,004 px** | 0,415 ± 0,007 px | 0,99× *(giữa ảnh thậm chí thấp hơn!)* |
| **Sai số tiêu cự $|\Delta f|$** (px) | **30,23 ± 17,04 px** *(max 63,86 px)* | **4,68 ± 3,03 px** *(max 8,86 px)* | **6,46×** |
| **Sai số tương đối $|\Delta f|/f$** (%) | **3,78 %** | **0,59 %** | **6,46×** |
| **Sai số méo xuyên tâm $|\Delta k_1|$** | **0,0242** | **0,0013** | **19,24×** |
| **RMS kiểm thử toàn ảnh** (`test_rms_full_px`) | **16,67 ± 5,46 px** | **6,24 ± 2,54 px** | **2,67×** |

### 3. Kết luận

- **RMS tái chiếu tập hiệu chuẩn thấp là điều kiện cần, KHÔNG phải điều kiện đủ:** Cách 1 đạt `train_rms = 0,410 px` (thấp hơn cả Cách 2 là `0,415 px` do các tham số tự do bù trừ cho nhiễu cục bộ ở vùng giữa ảnh), nhưng thực chất đã ước lượng sai tiêu cự trung bình tới **`30,23 px` (3,78%, có lượt lệch 63,86 px)** — gấp **6,46 lần** cách phủ đều ảnh — và sai hệ số méo $k_1$ gấp **19,24 lần**.
- **Nguyên nhân hình học:** Khi bàn cờ chỉ nằm gần tâm ảnh và ít nghiêng, bán kính chuẩn hoá $r^2 = x^2 + y^2$ rất nhỏ và hiệu ứng phối cảnh yếu, tạo ra **nhập nhằng (collinearity)** giữa tiêu cự $f$, độ sâu bàn cờ $Z$ (tăng $f$ và tăng $Z$ theo cùng tỉ lệ cho hình chiếu gần như y hệt) và hệ số méo $k_1$. Do đó, bộ tối ưu khớp rất tốt ở vùng giữa ảnh nhưng **ngoại suy sai nghiêm trọng ra vùng rìa và góc** (`test_rms_full = 16,67 px` so với `6,24 px`).
- **Bài học thực tế khi hiệu chuẩn camera robot:** Bắt buộc phải chụp bàn cờ phủ kín cả 4 góc, rìa ảnh và nghiêng nhiều hướng để phá vỡ cặp ghép $(f, Z, k_1)$, và không bao giờ chỉ nhìn vào con số `train_rms` thấp để kết luận bộ tham số nội `K, dist` đã chính xác.
