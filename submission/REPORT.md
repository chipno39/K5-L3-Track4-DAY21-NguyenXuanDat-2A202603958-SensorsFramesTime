# Báo cáo Lab Day 21: Cảm biến, hệ toạ độ và thời gian

## 1. Dự đoán

Điền mục này **trước** khi viết mã, và không sửa lại sau đó. Bạn sẽ đối chiếu dự đoán với kết quả ở mục 6.

| # | Câu hỏi | Dự đoán và lý do |
|---|---|---|
| 1 | Robot đứng yên mà điểm LiDAR vẫn lệch khỏi cọc trong ảnh. Nguyên nhân là gì? | Do sai số hiệu chuẩn hình học (extrinsics) giữa LiDAR và camera (lệch góc xoay lắp đặt θ và/hoặc lệch vị trí tịnh tiến d). Vì robot đang đứng yên nên sai lệch thời gian không gây dịch chuyển, chỉ còn sai số hình học tĩnh. |
| 2 | Khi robot chạy, điểm LiDAR lệch thêm theo hướng chạy. Nguyên nhân là gì? | Do lệch đồng bộ thời gian (độ lệch timestamp τ giữa LiDAR và camera) khiến điểm LiDAR và ảnh camera không tương ứng cùng một vị trí robot; trong khoảng thời gian lệch đó robot đã đi thêm một đoạn theo hướng chạy. |
| 3 | Loại lệch nào thay đổi theo khoảng cách tới vật, và thay đổi thế nào? | Lệch tịnh tiến (d) thay đổi theo khoảng cách Z: độ lệch pixel Δu giảm tỉ lệ nghịch với Z (khoảng f·d/Z), vật càng gần lệch càng nhiều pixel. Còn lệch góc xoay (θ) gây độ lệch pixel gần như không đổi theo Z. |
| 4 | Loại lệch nào thay đổi theo vận tốc, và thay đổi thế nào? | Lệch do đồng bộ thời gian (τ) thay đổi tỉ lệ thuận với vận tốc v của robot (độ dịch trong không gian tỉ lệ với v·τ): robot chạy càng nhanh thì điểm chiếu lệch càng nhiều. |
| 5 | Đoạn nào (S0 đứng yên, S1 chạy 1,5 m/s, S2 chạy 0,75 m/s, S3 quay 90°/s) đo độ lệch thời gian rõ nhất? | Đoạn S3 (quay tại chỗ 90°/s) đo rõ nhất vì khi quay nhanh, hướng tới các cọc thay đổi rất nhanh theo thời gian nên sai số pixel nhạy nhất với τ; tiếp theo là S1 (1,5 m/s), rồi S2 (0,75 m/s), còn S0 đứng yên không đo được τ. |
| 6 | Khi mất GNSS 30 s, nguồn nào đáng tin nhất: IMU, encoder hay giữ nguyên mẫu GNSS cuối? | Encoder (odometry bánh xe) đáng tin nhất vì chỉ tích phân một lần vận tốc (trôi chậm hơn). IMU tích phân hai lần gia tốc có bias nên sai số vị trí tăng theo t² rất nhanh, còn giữ mẫu GNSS cuối sẽ sai bằng toàn bộ quãng đường đi trong 30 s. |

## 2. Cảm biến (CP1)

Lấy số từ `results/cp1_sensors.json`:

| Luồng | Tần số đo được (Hz) | Khoảng mất mẫu (thời điểm, độ dài) | Độ cũ p95 của mẫu khi có ảnh (ms) |
|---|---|---|---|
| camera | 30,01 Hz (`n = 626`, chu kỳ trung vị 33,33 ms) | 2 khoảng: `(3,241 s; 0,067 s)` và `(6,240 s; 0,067 s)` (mất 2 khung ảnh) | — |
| LiDAR | 10,00 Hz (`n = 209`, chu kỳ trung vị 99,99 ms) | Không có (0) | 97,94 ms |
| odom | 100,00 Hz (`n = 2099`, chu kỳ trung vị 10,00 ms) | Không có (0) | 9,81 ms |
| GNSS | 10,00 Hz (`n = 179`, chu kỳ trung vị 100,00 ms) | 1 khoảng: `(11,950 s; 3,100 s)` (mất tín hiệu ~3 s dưới mái che) | 2051,89 ms |

Sai số vị trí sau 30 s mất GNSS (m): IMU **22,59 m**, encoder **0,28 m** (0,279 m), giữ mẫu GNSS cuối **45,00 m** (trên quãng đường thật 45,0 m; trung bình IMU+encoder sai 11,44 m).

Vì sao sai số vị trí của IMU tăng theo t²: Gia tốc kế có bias hằng số $b_a$. Khi tích phân lần thứ nhất để tìm vận tốc, sai số vận tốc tăng tuyến tính theo thời gian ($\Delta v(t) = b_a t$). Khi tích phân lần thứ hai từ vận tốc sang vị trí, sai số vị trí tích luỹ thành $\Delta p(t) = \frac{1}{2} b_a t^2$, nên thời gian tăng gấp đôi thì sai số tăng gấp bốn (ví dụ với $b_a \approx 0{,}05\text{ m/s}^2$, sau 30 s sai số lên tới $\frac{1}{2}\cdot 0{,}05\cdot 30^2 = 22{,}5\text{ m}$, khớp với `22,59 m` đo được).

## 3. Bảng chẩn đoán (CP4, CP5)

| Triệu chứng | Nguyên nhân | Phép thử để phân biệt | Số đo trên log của bạn | Cách sửa | Sửa ở đâu |
|---|---|---|---|---|---|
| Đứng yên: lệch **21,99** px (RMS ban đầu ở S0; `du` từ −26,27 px đến −19,95 px) | Sai số hiệu chuẩn hình học tĩnh (extrinsics `ᶜT_L` giữa LiDAR và camera), gồm **cả lệch góc xoay θ lẫn lệch tịnh tiến ngang d** (`kind = "both"`). | Xét đoạn S0 đứng yên (triệt tiêu ảnh hưởng thời gian), đo `du` theo khoảng cách `Z` của 6 cọc và fit mô hình `du = a + b/Z` (`results/fig_cp4_du_vs_Z.png`). Cọc gần nhất (`Z = 5,72 m`) lệch `−26,27 px`, cọc xa nhất (`Z = 34,67 m`) lệch `−19,95 px`: phần hằng số `a = −18,80 px` (không đổi theo `Z`) chứng tỏ có lệch xoay θ; độ chênh `6,32 px` và hệ số góc `b = −42,77 px·m` (tỉ lệ `1/Z`) chứng tỏ có thêm lệch tịnh tiến d. | θ = **−1,346**°, d = **−4,29** cm (`−0,0429 m`); RMS tái chiếu trước/sau khi sửa: **21,99 / 0,071** px (`results/cp4_extrinsics.json`) | Giữ nguyên `ᴮT_C`, cập nhật `ᴮT_L_mới = make_T(rot_z(θ) @ R_cũ, t_cũ + (0, d, 0))` bằng quét lưới 2 tầng cực tiểu hoá RMS pixel trên S0. Sau va chạm cần đo lại S0 với ít nhất 2 cự ly cọc để kiểm tra `RMS < 1 px`. | Tệp hiệu chuẩn `results/calib_corrected.json` (và tham số TF/URDF extrinsics của robot, hoặc cân chỉnh lại gá cơ khí LiDAR). |
| Khi chạy: lệch **0,194** m (ở S1, 1,5 m/s) và **0,095** m (ở S2, 0,75 m/s) khi chưa bù τ | Độ lệch đồng bộ thời gian **τ** của timestamp LiDAR (driver gắn `scan_stamp` lúc nhận gói tin thay vì lúc bắt đầu vòng quét) kết hợp thiếu nội suy pose theo thời điểm đo của từng điểm LiDAR về mốc `t_meas` của camera. | (1) Phép thử theo vận tốc (`world_shift` tại `τ = 0`): độ dời cọc dọc trục x ở S1 (`1,50 m/s`) là `0,194 m`, ở S2 (`0,75 m/s`) là `0,095 m`, tỉ số `dx_S1 / dx_S2 = 2,04 ≈ 2 = v_S1 / v_S2`, suy ra cùng một `τ` (`129,0 ms` từ S1 và `126,5 ms` từ S2). (2) Phép thử đường cost theo `τ` (`results/fig_cp5_cost.png`): S0 đứng yên phẳng (`0,83–0,96 px`), S2 đáy thoải (`1,10–1,82 px`), S1 rõ hơn (`0,98–16,94 px`), S3 quay 90°/s tạo đáy cực nhọn (`1,33–304,92 px`) tại `τ = 129,5 ms`. | τ = **129,5** ms; độ dịch ở S1/S2 = **0,194 m / 0,095 m** (tỉ số `2,04`) trước sửa → **0,0004 m / −0,0014 m** sau sửa; RMS pixel S1/S2/S3 giảm từ `12,70 / 1,51 / 215,08` xuống `0,98 / 1,12 / 1,00 px` (`results/cp5_time.json`) | (1) Trừ offset `τ = 129,5 ms` khi tính `t_point = scan_stamp − τ + t_rel` và dùng `t_meas` (không dùng `t_recv`) cho camera; (2) Nội suy pose (`interp_pose`) đưa tâm/điểm LiDAR từ mốc `t_point` sang `{W}` rồi về `{B}` tại `t_cam` (hoặc `t0` để deskew). | **Driver gắn timestamp LiDAR** (đồng bộ phần cứng PTP/PPS hoặc bù offset `τ` ngay tại driver, sửa lỗi dùng `t_recv` → `t_meas` ở camera) và **bước nội suy pose / deskew** trong pipeline nhận thức. |

Hình dẫn chứng: `results/fig_cp4_du_vs_Z.png`, `results/fig_cp5_cost.png`.

## 4. Đo được và không đo được

1. Vì sao từ dữ liệu này chỉ xác định được ᶜT_L, mà không tách được lỗi của ᴮT_L với lỗi của ᴮT_C?
   Phép chiếu điểm LiDAR lên ảnh chỉ phụ thuộc vào phép biến đổi tương đối giữa hai cảm biến là ${}^C T_L = ({}^B T_C)^{-1} \cdot {}^B T_L$. Nếu cùng nhân bên trái cả ${}^B T_L$ và ${}^B T_C$ với một sai số biến đổi cứng $\Delta T$ bất kỳ (${}^B T'_L = \Delta T \cdot {}^B T_L$, ${}^B T'_C = \Delta T \cdot {}^B T_C$) thì $({}^B T'_C)^{-1} \cdot {}^B T'_L = ({}^B T_C)^{-1} \Delta T^{-1} \Delta T \, {}^B T_L = {}^C T_L$ hoàn toàn không đổi và cho ra cùng sai số tái chiếu trên ảnh. Vì dữ liệu chỉ so sánh trực tiếp LiDAR với camera mà không có phép đo độc lập vị trí hai cảm biến so với gốc đế robot `{B}`, nên không thể tách sai số nằm ở `${}^B T_L$` hay `${}^B T_C$` — do đó lab quy ước cố định `${}^B T_C$` và dồn toàn bộ hiệu chỉnh vào `${}^B T_L$`.

2. Vì sao đường cost theo τ phẳng ở S0, đáy thoải ở S2 và đáy nhọn ở S3? Dẫn đường `curves.S0`–`curves.S3` trong `results/cp5_time.json` và hình cost.
   Từ `results/cp5_time.json` và `results/fig_cp5_cost.png` trên dải `grid_ms` từ `−50 ms` đến `250 ms`:
   - **`curves.S0` (đứng yên, `811` cặp):** đường cost gần như nằm ngang, chỉ dao động nhiễu trong `0,831–0,958 px` (`0,889 px` tại `0 ms` và `0,886 px` tại `130 ms`). Vì robot đứng yên ($v = 0, \omega = 0$), pose ${}^W T_B(t)$ là hằng số theo thời gian nên thay đổi $\tau$ không làm thay đổi vị trí chiếu của cọc → $\tau$ hoàn toàn **không quan sát được** ở S0.
   - **`curves.S2` (chạy thẳng chậm `0,75 m/s`):** đáy rất thoải, chỉ thay đổi từ cực tiểu `1,100 px` (tại `124 ms`) đến cực đại `1,820 px` (tại `−44 ms`), tại `0 ms` là `1,509 px`. Khi chạy thẳng chậm dọc trục quang, độ dịch $\Delta Z = v\Delta\tau$ nhỏ và ảnh hưởng lên toạ độ ngang $u$ giảm theo $1/Z^2$ ($\Delta u \approx f \frac{X_C}{Z^2} v \Delta\tau$), nên độ nhạy rất thấp và nhiễu dễ làm đáy bị lệch nhẹ sang `124 ms`.
   - **`curves.S1` (chạy thẳng `1,50 m/s`):** đường cost sắc nét hơn S2 rõ rệt, giảm từ `16,936 px` (tại `−50 ms`) và `12,695 px` (tại `0 ms`) xuống đáy `0,984 px` (tại `130 ms`) rồi tăng lên `14,671 px` (tại `250 ms`), vì tốc độ gấp đôi S2 nên độ dịch $v\Delta\tau$ lớn gấp đôi.
   - **`curves.S3` (quay tại chỗ `90°/s ≈ 1,57 rad/s`):** tạo đáy chữ V cực kỳ sắc nét, rơi mạnh từ `304,920 px` (tại `−50 ms`) và `215,075 px` (tại `0 ms`) xuống `1,327 px` (tại `130 ms`) rồi vọt lên `201,622 px` (tại `250 ms`). Lý do là chuyển động quay tạo độ lệch góc $\Delta\psi = \omega\Delta\tau$ làm dịch ngang pixel $\Delta u \approx f\omega\Delta\tau \approx 800 \cdot 1{,}57 \cdot \Delta\tau \approx 1{,}26\text{ px/ms}$ trên **mọi** cọc (không bị suy giảm theo khoảng cách $Z$), nên sai lệch $\tau$ chỉ vài ms đã gây sai số pixel rất lớn, giúp định vị đáy `τ = 129,5 ms` chính xác nhất.

3. Nếu chỉ có log đứng yên thì tìm được gì, không tìm được gì? Muốn hiệu chuẩn lại sau va chạm thì log cần có những đoạn chuyển động nào?
   - Nếu chỉ có log đứng yên (S0): chỉ tìm được **extrinsics tĩnh** `${}^C T_L$` (tách được lệch xoay $\theta$ và lệch tịnh tiến $d$ nếu các cọc nằm ở ít nhất 2 khoảng cách $Z$ khác nhau) và bias tĩnh của IMU; **không tìm được** độ lệch thời gian $\tau$, không kiểm chứng được tỷ lệ dịch theo vận tốc (`world_shift`) và không đánh giá được méo vòng quét (`deskew`).
   - Để hiệu chuẩn lại đầy đủ sau va chạm, log cần gồm: (1) **Đoạn đứng yên (như S0)** có các vật mốc/cọc ở nhiều khoảng cách gần–xa để hiệu chuẩn sạch $\theta, d$ mà không bị lẫn hiệu ứng thời gian; (2) **Đoạn quay tại chỗ với tốc độ góc đủ lớn (như S3)** có tường phẳng để ước lượng $\tau$ với đáy cost sắc nét nhất và kiểm tra `deskew`; và nên kèm (3) **Đoạn chạy thẳng ở hai vận tốc khác nhau (như S1, S2)** để kiểm tra chéo độc lập rằng độ dịch `dx` về gần `0 m` ở cả hai tốc độ.

4. Trong `results/cp5_time.json`, τ theo calib ban đầu (`tau_initial_calib_ms`) là **146,0** ms. Chênh lệch ban đầu trừ đã sửa (`tau_delta_initial_minus_corrected_ms`) là **16,5** ms. Giải thích kết quả:
   Khi dùng calib ban đầu chưa sửa (còn sai số lắp đặt $\theta = -1{,}346^\circ$ và $d = -4{,}29\text{ cm}$), sai số góc tĩnh $\theta$ trong đoạn quay S3 (chiếm trọng số chi phối lớn nhất trong hàm cost tổng) bị thuật toán tìm $\tau$ **hấp thụ/bù nhầm** vào độ lệch thời gian! Cụ thể, ở S3 robot quay với tốc độ góc $\omega = 90^\circ/\text{s}$, nên sai số góc lắp đặt $|\theta| = 1{,}346^\circ$ tương đương với một khoảng thời gian quay $\Delta\tau_\theta \approx \frac{1{,}346^\circ}{90^\circ/\text{s}} \approx 15{,}0\text{ ms}$ (cộng thêm đóng góp nhỏ từ $d = -4{,}29\text{ cm}$ thành tổng độ lệch `+16,5 ms`, kéo $\tau$ ước lượng từ `129,5 ms` lên `146,0 ms`). Điều này chứng tỏ sai số hình học và sai số thời gian bị **trộn lẫn (coupled)** khi robot quay, do đó bắt buộc phải hiệu chuẩn extrinsics trên đoạn đứng yên (S0) **trước** rồi mới ước lượng $\tau$ trên các đoạn chuyển động.

## 5. Bốn lỗi cài sẵn

| Lỗi | Triệu chứng (thông báo của test trước khi sửa) | Nguyên nhân | Cách sửa |
|---|---|---|---|
| B1 `camera.normalize` | `test_normalize_b1` fail: `AssertionError: normalize sai với ảnh 1280×720: kiểm lại cx, cy lấy từ đâu trong K (lỗi cài sẵn B1)` — trả `[0.45, -0.3]` thay vì `[0.1, 0.05]`, đồng thời làm fail `test_backproject_roundtrip` và `test_ray_slide21`. *(Lưu ý: ảnh vuông có $c_x = c_y$ sẽ không phát hiện ra lỗi này.)* | Hoán đổi tâm ảnh $c_x$ và $c_y$: lấy `K[1, 2]` ($c_y$) để trừ cho $u$ và lấy `K[0, 2]` ($c_x$) để trừ cho $v$. | Đổi lại đúng phần tử trong ma trận $K$: `x = (uv[:, 0] - K[0, 2]) / K[0, 0]` và `y = (uv[:, 1] - K[1, 2]) / K[1, 1]`. |
| B2 `frames.chain` | `test_chain_order_b2` fail: `AssertionError: chain(A, B) phải bằng A @ B: phép bên phải (B) được áp dụng trước (lỗi cài sẵn B2)` — phần tịnh tiến ra `(1.0, 2.0)` thay vì `(-1.0, 0.0)`, đồng thời làm fail `test_lidar_to_camera_slide36` (`[1., 1.2, 6.6]` thay vì `[1., 0.3, 5.7]`) và `test_lidar_to_camera_random`. | Vòng lặp nhân ngược thứ tự `out = np.asarray(T, float) @ out`, khiến `chain(A, B, C)` tính thành `C @ B @ A` thay vì `A @ B @ C`. | Sửa thành nhân bên phải: `out = out @ np.asarray(T, float)`. |
| B3 `frames.R_B_from_C` | `test_R_B_from_C_slide29_b3` fail: `AssertionError: (1; 0,5; 10) trong {C} = (10; −1; −0,5) trong {B}: kiểm lại bảng đổi trục (lỗi cài sẵn B3)` — trả `[10., 1., -0.5]` (sai dấu $y_B$) thay vì `[10., -1., -0.5]`. | Hàng thứ 2 của ma trận đổi trục ghi `[1.0, 0.0, 0.0]` ($y_B = +x_C$) thay vì `[-1.0, 0.0, 0.0]` ($y_B = -x_C$), làm $\det(R) = -1$ (phép phản xạ, không phải ma trận xoay hợp lệ). | Đổi hàng thứ 2 thành `[-1.0, 0.0, 0.0]` để `R_B_from_C()` là `[[0, 0, 1], [-1, 0, 0], [0, -1, 0]]` có $\det(R) = +1$. |
| B4 `timing.camera_time` | `test_camera_time_b4` fail: `AssertionError: ghép theo thời điểm đo, không theo lúc nhận (lỗi cài sẵn B4)` — trả `[1.03, 2.03]` thay vì `[1.0, 2.0]` (trễ +30 ms), kéo theo `test_estimate_tau[P1]` và `[P2]` lệch đúng `30 ms` (`0.06975` vs `0.1` và `0.05` vs `0.08`). | Hàm trả `cam["t_recv"]` (thời điểm driver nhận ảnh, trễ hơn thời điểm phơi sáng 30 ms) thay vì `cam["t_meas"]`. | Sửa hàm trả về `cam["t_meas"]`. |

## 6. Đối chiếu dự đoán

- **Dự đoán 1 (Đúng):** Ở S0 khi đứng yên, điểm LiDAR vẫn lệch tới `RMS = 21,99 px`. Sau khi chỉ hiệu chỉnh extrinsics `T_B_L` (`θ = −1,346°`, `d = −4,29 cm`), RMS giảm mạnh xuống `0,071 px`, xác nhận nguyên nhân hoàn toàn là sai số hiệu chuẩn hình học tĩnh.
- **Dự đoán 2 (Đúng):** Khi chạy và chưa bù `τ`, cọc đứng yên trong `{W}` bị dịch `0,194 m` ở S1 và `0,095 m` ở S2, còn RMS chiếu ở S1/S3 lên tới `12,70 px / 215,08 px`. Khi bù `τ = 129,5 ms` và nội suy pose theo `t_point → t_meas`, độ dịch giảm về `0,0004 m / −0,0014 m` và RMS chiếu giảm xuống `0,98 px / 1,00 px`.
- **Dự đoán 3 (Đúng):** Kết quả CP4 cho thấy `du` thay đổi từ `−26,27 px` ở cọc gần (`Z = 5,72 m`) sang `−19,95 px` ở cọc xa (`Z = 34,67 m`). Đồ thị `fig_cp4_du_vs_Z.png` khớp tuyến tính theo `1/Z` với hệ số tự do `a = −18,80 px` (từ `θ`, không đổi theo `Z`) và độ dốc `b = −42,77 px·m` (từ `d`, giảm theo `1/Z`).
- **Dự đoán 4 (Đúng):** Trong `results/cp5_time.json`, ở `τ = 0`, độ dời ở S1 (`v = 1,50 m/s`) là `0,194 m` và ở S2 (`v = 0,75 m/s`) là `0,095 m`, cho tỉ số `2,04` gần đúng bằng `2,00` (tỉ số vận tốc), khẳng định lệch do `τ` tỉ lệ thuận với vận tốc.
- **Dự đoán 5 (Đúng):** Đường cost `fig_cp5_cost.png` xác nhận S3 (quay 90°/s) có đáy sắc nét nhất (`304,92 px → 1,33 px`), tiếp đến S1 (`16,94 px → 0,98 px`), S2 rất thoải (`1,82 px → 1,10 px`, đáy bị nhiễu đẩy nhẹ về `124 ms`), còn S0 gần như phẳng (`0,83–0,96 px`).
- **Dự đoán 6 (Đúng):** Trong 30 s mất GNSS (quãng đường thật `45,0 m`), sai số encoder chỉ là `0,28 m` (đáng tin nhất), trong khi IMU trôi tới `22,59 m` do tích phân hai lần bias gia tốc ($\propto t^2$), còn giữ mẫu GNSS cuối sai đúng bằng cả quãng đường `45,00 m`.

## 7. Deskew

RMS khoảng cách từ điểm tường tới đường thẳng, trước/sau deskew: **0,1423** / **0,0166** m (`14,23 cm → 1,66 cm`, trên `32` vòng quét ở S3, `results/cp5_deskew.json`, `results/fig_cp5_deskew.png`).

Deskew sửa được gì, không sửa được gì:
- **Sửa được:** biến dạng hình học **nội tại trong phạm vi một vòng quét LiDAR** (100 ms) khi robot đang di chuyển hoặc quay (ví dụ ở S3 quay 90°/s, trong 100 ms robot quay thêm 9° làm bức tường thẳng bị bẻ cong với RMS `14,23 cm`; deskew đưa từng điểm đo lúc `t0 + t_rel[i]` về chung mốc `{B}` tại `t0` giúp tường thẳng lại còn `1,66 cm`).
- **Không sửa được:** (1) sai số hiệu chuẩn hình học tĩnh extrinsics (`θ, d`) giữa LiDAR và camera; (2) sai số bù độ lệch đồng hồ toàn cục `τ` nếu `t0 = scan_stamp − τ` chưa đúng (deskew cần biết đúng `τ` và đúng pose nội suy từ odometry); (3) độ lệch giữa mốc đầu vòng quét `t0` với thời điểm chụp ảnh `t_cam` (vẫn cần chuyển đổi pose từ `t0` sang `t_cam` khi chiếu lên camera); (4) chuyển động của **vật thể động** (người đi bộ, xe cộ di chuyển trong lúc quét) vì deskew chỉ bù chuyển động của chính robot, và (5) sai số/trôi của chính nguồn odometry dùng để nội suy.

## 8. Giới hạn

Log mô phỏng này khác robot thật ở những điểm nào, và các khác biệt đó ảnh hưởng thế nào tới kết luận của bạn?
- **Vật mốc tĩnh và đã phân đoạn sẵn:** Log thay người đi bộ bằng các cọc trụ đứng yên và gắn sẵn nhãn (`label = 0` tường, `k > 0` cọc), không có vật thể chuyển động hay lỗi phát hiện/che khuất. Trên robot thật, người đi bộ di chuyển riêng và detector có sai số khung bao, nên khó tách trực tiếp lệch do `τ` với chuyển động của người.
- **Odometry gần như lý tưởng và chuyển động 2D phẳng:** Odometry trong log có nhiễu rất nhỏ (`2 mm`, `0,03°`), không trượt bánh và mặt đất hoàn toàn phẳng (bỏ qua roll/pitch, độ cao $h$ cố định khi tính `depth_from_ground`, chỉ sửa 2 tham số $(\theta, d)$ thay vì đủ 6 bậc tự do). Trên robot thật khi tăng tốc/phanh hoặc đi đường gồ ghề, robot bị chúi/ngửa (pitch/roll) và trượt bánh, khiến `depth_from_ground` sai số lớn và `deskew`/nội suy pose kém chính xác hơn.
- **Mô hình cảm biến đơn giản hoá:** Camera không có méo ống kính (`dist = 0`), không có hiện tượng rolling shutter (mọi hàng pixel giả định chụp cùng lúc tại `t_meas`), và độ trễ $\tau$ là hằng số. Trên robot thật, rolling shutter, jitter mạng/USB (làm $\tau$ biến thiên theo thời gian), và méo xuyên tâm/tiếp tuyến đòi hỏi hiệu chuẩn intrinsics đầy đủ, đồng bộ phần cứng (PTP/PPS/trigger) và ước lượng extrinsics 6-DoF.
- **Ảnh hưởng tới kết luận:** Các con số đạt được trên log mô phỏng (RMS sau sửa `0,071 px`, `wall_rms = 1,66 cm`, $\Delta\tau < 1\text{ ms}$) là giới hạn tốt nhất trong điều kiện lý tưởng; trên robot thật sai số tồn dư sẽ lớn hơn và không thể chỉ chỉnh 2 tham số $(\theta, d)$ hay trừ một hằng số $\tau$ cố định một lần rồi bỏ qua kiểm tra định kỳ.
