# Báo cáo Day 25 · Lập kế hoạch và điều khiển · Nhánh Robot

- Họ tên: Vũ Quang Thanh
- MSSV: 2A202603736
- Repo: https://github.com/thanhvu101/K5-L3-Track4-DAY25-VuQuangThanh-2A202603736-ROBOT

Lấy số đo từ `results.json` và `results/*.csv`. Với phép tính tay, ghi công thức và tham số đã dùng. Mọi kết quả là mô phỏng numpy 2D của lab. Khi so sánh hay xếp hạng, ghi rõ **metric** (tỉ lệ tới đích, thời gian TB, CTE rms, khoảng hở nhỏ nhất...) và **điều kiện** (`v_ref` m/s, `l_d` m, bề rộng hành lang m).

## 0. Dự đoán so với kết quả

| TN | Dự đoán (chép từ `results.json`) | Kết quả đo | Đúng / sai | Vì sao |
|---|---|---|---|---|
| A | Du doan A* + lam muot (astar_smooth) voi l_d = 0.6 m se dat ti le toi dich cao nhat va thoi gian TB nhanh nhat o v_ref = 0.6 m/s, vi lam muot giam goc re 45/90 do cua A* tho con l_d = 1.0 m de cat goc gay va cham o vat can gan duong. | Đúng planner thắng là `astar_smooth`, nhưng `l_d = 0.3 m` thắng (5/5, `14.47 s` trên tuning; 5/5, `13.31 s`, `cte = 0.032 m` trên eval), còn `l_d = 0.6 m` bị 1/5 va chạm. | Đúng một phần | Làm mượt giúp rút ngắn đường và giảm góc gắt, nhưng ở `l_d = 0.6 m` pure pursuit vẫn cắt góc qua biên an toàn `0.05 m` ở đoạn ngoặt gần vật cản; `l_d = 0.3 m` bám sát đường đã làm mượt nên không va chạm. |
| B | Du doan ranh gioi toi dich / va cham tang gan tuyen tinh theo be rong hanh lang W, khoang l_d <= W - 2*R (voi R = 0.2 m) vi khi nhin xa hon quy dao pure pursuit cat goc nhieu hon lam than robot quet vao tuong trong. | Ranh giới tăng tuyến tính theo `W`: vùng 5/5 dừng ở `l_d = 0.4 m` (`W = 0.6 m`), `0.6 m` (`W = 0.8 m`), `0.8 m` (`W = 1.0 m`), `1.0 m` (`W = 1.2 m`), và đạt 5/5 tới `1.4 m` khi `W >= 1.4 m`. | Đúng | Đúng cơ chế cắt góc của pure pursuit, nhưng ranh giới thực tế khớp hơn với `l_d <= W - 0.2` (tức `l_d <= W - R`) thay vì `W - 2R`, vì mục tiêu cách `l_d` nằm sau góc vuông chỉ cắt vào tường trong một đoạn nhỏ hơn `l_d`. |

## 1. Tay máy và lưới chiếm chỗ

- `arm`: **117/200** điểm với tới được, sai số FK lớn nhất **3.78e-16 m**. Số điểm kỳ vọng theo vành khuyên `|l1 − l2| ≤ r ≤ l1 + l2` (tức `0.1 ≤ r ≤ 0.7 m`): **117**.
- Điểm `(0.5; 0.2)`: có **2 nghiệm IK** đối xứng khuỷu tay (`r = sqrt(0.5^2 + 0.2^2) = 0.5385 m`, nằm trong `[0.1, 0.7]`):
  - `elbow_up=True` (`q2 <= 0`): `(q1, q2) = (0.9620, -1.4033) rad`
  - `elbow_up=False` (`q2 >= 0`): `(q1, q2) = (-0.2010, 1.4033) rad`
- Một vật cản điểm sau khi làm phồng `0.25 m` trên lưới `0.05 m` chiếm **81 ô**. Phép tính: điều kiện `(di * 0.05)^2 + (dj * 0.05)^2 <= 0.25^2` tương đương `di^2 + dj^2 <= 25` với `di, dj in {-5..5}`. Đếm toàn bộ cặp nguyên thỏa mãn bất đẳng thức đĩa tròn bán kính 5 ô cho đúng **81 ô**. Làm phồng bằng bán kính robot (cộng biên an toàn) giúp planner coi robot như một điểm: mọi đường đi không cắt ô đã phồng đều đảm bảo tâm robot cách vật cản ít nhất bằng bán kính phồng.

## 2. Planner × controller (TN A)

Seed tuning, `v_ref = 0.6 m/s`. Mỗi ô: tới đích / va chạm (trên 5), thời gian TB của lượt tới đích (s).

| Planner | `l_d` = 0.3 m | `l_d` = 0.6 m | `l_d` = 1.0 m | Lập kế hoạch (ms, trung vị) | Độ cong lớn nhất (1/m, trung vị) |
|---|---|---|---|---|---|
| A* | 5/5 (vc 0), 14.91 s | 3/5 (vc 2), 14.00 s | 3/5 (vc 2), 15.10 s | 13.86 | 15.03 |
| A* + làm mượt | 5/5 (vc 0), 14.47 s | 4/5 (vc 1), 14.74 s | 3/5 (vc 2), 16.08 s | 20.06 | 7.67 |
| RRT* | 5/5 (vc 0), 14.65 s | 4/5 (vc 1), 14.83 s | 4/5 (vc 1), 15.99 s | 336.29 | 12.32 |
| RRT* + làm mượt | 5/5 (vc 0), 14.57 s | 5/5 (vc 0), 14.98 s | 3/5 (vc 2), 16.15 s | 353.91 | 9.72 |

- Cặp được chọn trên seed tuning (ở `v_ref = 0.6 m/s`): **`astar_smooth`, `l_d = 0.3 m`**. Trên 5 seed eval: tới đích **5/5**, thời gian TB **13.31 s**, CTE rms trung vị **0.032 m**, khoảng hở nhỏ nhất **0.059 m** (trung vị thời gian lập kế hoạch `12.92 ms`, độ cong lớn nhất `9.87 1/m`).
- Thời gian lập kế hoạch: `astar` nhanh hơn `rrtstar` khoảng **24 lần** (`13.86 ms` với `n_expanded` trung vị **2884** ô so với `336.29 ms` với `n_nodes` trung vị **1043** nút), vì kiểm tra đoạn thẳng liên tục trên lưới và chọn cha/nối lại trong bán kính ở RRT* tốn nhiều phép tính hơn mở rộng 8 lân cận rời rạc của A*.
- Cơ chế của các lượt va chạm: Lưới lập kế hoạch chỉ làm phồng thêm biên `INFLATE - ROBOT_RADIUS = 0.25 - 0.20 = 0.05 m` so với vật cản thật. Khi tăng `l_d` từ `0.3 m` lên `0.6 m` và `1.0 m`, CTE rms trung vị của `astar_smooth` tăng từ `0.029 m` lên `0.067 m` và `0.157 m`, vượt quá biên dự trữ `0.05 m` khiến khoảng hở nhỏ nhất rơi xuống âm (`-0.001 m` và `-0.019 m`) -> robot quẹt vào góc vật cản.

## 3. Câu hỏi mở: khoảng nhìn trước × bề rộng hành lang (TN B)

Seed tuning, đường tham chiếu = tâm hành lang, `v_ref = 0.6 m/s`. Mỗi ô: số lượt tới đích trên 5.

| `W` (m) \ `l_d` (m) | 0.2 | 0.4 | 0.6 | 0.8 | 1.0 | 1.2 | 1.4 | `l_d` chọn | Eval |
|---|---|---|---|---|---|---|---|---|---|
| 0.6 | 5 | 5 | 0 | 0 | 0 | 0 | 0 | 0.4 m | 5/5 (19.63 s) |
| 0.8 | 5 | 5 | 5 | 0 | 0 | 0 | 0 | 0.6 m | 5/5 (19.22 s) |
| 1.0 | 5 | 5 | 5 | 5 | 2 | 0 | 0 | 0.8 m | 5/5 (18.95 s) |
| 1.2 | 5 | 5 | 5 | 5 | 5 | 3 | 0 | 1.0 m | 5/5 (18.56 s) |
| 1.4 | 5 | 5 | 5 | 5 | 5 | 5 | 5 | 1.2 m | 5/5 (18.29 s) |
| 1.6 | 5 | 5 | 5 | 5 | 5 | 5 | 5 | 1.2 m | 5/5 (18.29 s) |

- Quan hệ gần đúng của ranh giới: vùng an toàn 5/5 thỏa mãn **`l_d <= W - 0.2 m`** (tương đương `l_d <= W - R` với `R = 0.2 m`). Cụ thể: tại `W = 0.6 m`, `l_d = 0.4 m` đạt 5/5 còn `0.6 m` tụt xuống 0/5; tại `W = 0.8 m`, `0.6 m` đạt 5/5 còn `0.8 m` là 0/5; tại `W = 1.0 m`, `0.8 m` đạt 5/5 còn `1.0 m` là 2/5; tại `W = 1.2 m`, `1.0 m` đạt 5/5 còn `1.2 m` là 3/5.
- Giải thích hình học: Xét góc cua vuông (`theta = 90 deg`) của hành lang bề rộng `W`: khoảng hở từ tâm hành lang tới tường trong là `W / 2`, nên robot bán kính `R = 0.2 m` chỉ có khoảng lệch ngang tối đa cho phép là `e_max = W/2 - R`. Khi robot đi tới gần góc một đoạn `l_d / sqrt(2)`, điểm nhìn trước cách `l_d` nằm trên nhánh kế tiếp kéo dây cung cắt chéo góc với độ lệch vào trong khoảng `d_cut ≈ l_d / (2 * sqrt(2))` (ví dụ tại `W = 0.8 m`, `e_max = 0.4 - 0.2 = 0.20 m`; với `l_d = 0.6 m`, `d_cut ≈ 0.21 m` xấp xỉ `e_max`, còn với `l_d = 0.8 m`, `d_cut ≈ 0.28 m > 0.20 m` nên thân robot chạm tường trong).
- Khi nào quan hệ này có thể sai, và kiểm thế nào: Nếu tăng `v_ref` lên `0.8 m/s` hoặc góc ngoặt gắt hơn (`110 deg` - `135 deg`), giới hạn gia tốc quay `A_W = 6.0 rad/s^2` khiến robot quay chậm hơn, làm độ lấn góc tăng lên và đẩy ranh giới xuống nhỏ hơn `W - 0.2 m`. Có thể kiểm bằng cách chạy lại lưới `phase` với `v_ref = 0.8 m/s` hoặc `turn_deg = (100, 130)`.
- `l_d` chọn tăng đơn điệu theo `W` (từ `0.4 m` lên `1.2 m`), vì quy tắc `choose` ưu tiên tỉ lệ tới đích trước rồi mới chọn thời gian TB nhỏ nhất: trong cùng vùng đạt 5/5, `l_d` lớn hơn cho phép robot cắt góc hợp lý và chạy ít phải quay gắt/giảm tốc hơn (thời gian TB eval giảm từ `19.63 s` ở `l_d = 0.4 m` xuống `18.29 s` ở `l_d = 1.2 m`, trong khi CTE rms tăng từ `0.030 m` lên `0.164 m`).

## 4. Giới hạn

1. Mọi số đo thu được trên mô phỏng numpy 2D (`world.py`) với robot hình tròn lý tưởng không trượt bánh, không có sai số odometry hay động lực học ma sát thật.
2. Thí nghiệm A chỉ khảo sát tại một tốc độ tham chiếu `v_ref = 0.6 m/s` và bán kính làm phồng cố định `0.25 m` (biên `0.05 m`), chưa đánh giá ở tốc độ tối đa `0.8 m/s` hoặc biên lớn hơn.
3. Mỗi ô của TN A và TN B chỉ chạy trên 5 seed tuning / 5 seed eval, nên các ô chuyển tiếp (như `W = 1.0 m, l_d = 1.0 m` đạt 2/5) có độ phân giải thống kê thô.

Thảo luận diffusion planner: Dù thay planner bằng mô hình diffusion học từ dữ liệu, đầu ra vẫn là một quỹ đạo/chuỗi waypoint đưa cho controller pure pursuit bám theo, nên **cơ chế cắt góc phụ thuộc `l_d` và `W` ở TN B không thay đổi** (vẫn bị ràng buộc hình học `e_max = W/2 - R`). Tuy nhiên kết quả TN A có thể đổi nếu diffusion planner sinh đường có khoảng hở tới vật cản lớn hơn hoặc độ cong mượt phù hợp hơn với động học unicycle; trước khi gửi cho xe thật cần kiểm tra độ cong cực đại, khoảng hở SDF tối thiểu (`> ROBOT_RADIUS`) và tính khả thi động học.

## 5. Bonus

- **Bản đồ tự dựng + lập lại kế hoạch (`navigate_replan`)**: chạy 5 seed tuning ở `l_d = 0.6 m`, `v_ref = 0.6 m/s`:
  - Nhiễu `0.00 m`: **1/5** tới đích (4 va chạm), thời gian TB lượt tới đích `14.05 s`, khoảng hở nhỏ nhất `-0.015 m`.
  - Nhiễu `0.02 m`: **1/5** tới đích (4 va chạm), thời gian TB `14.15 s`, khoảng hở nhỏ nhất `-0.011 m`.
  - Nhiễu `0.05 m`: **1/5** tới đích (4 va chạm), thời gian TB `14.15 s`, khoảng hở nhỏ nhất `-0.006 m`.
  - Nhiễu `0.10 m`: **2/5** tới đích (3 va chạm), thời gian TB `16.08 s`, khoảng hở nhỏ nhất `-0.016 m`.
  - So với TN A khi có sẵn bản đồ toàn cục ở cùng `l_d = 0.6 m`, `v_ref = 0.6 m/s` (`astar` đạt **3/5** tới đích), tỉ lệ tới đích giảm rõ rệt do robot chỉ thấy phần vật cản hướng về phía mình và phải bám đường mới lập lại ở `l_d = 0.6 m` dễ cắt góc khi vật cản mới lộ ra.
- **Phân tích một lượt hỏng**: Seed `10166630701646892131`, mức nhiễu `0.00 m`, `status = collision` tại `t = 5.0 s`, `n_replans = 5`, `map_hits = 280`, `min_clearance = -0.0004 m`. Giả thuyết: chu kỳ lập lại kế hoạch `1.0 s` kết hợp `l_d = 0.6 m` khiến robot quay cắt sát góc vật cản vừa được LiDAR quét thấy trước khi kịp cập nhật đường đi mới.
- **Ranh giới với đường A* (`phase --astar`)**: Khi thay tâm hành lang bằng đường A* trên lưới làm phồng ở `v_ref = 0.6 m/s`, ranh giới 5/5 thu hẹp mạnh về **`l_d = 0.2 m`** (đạt 5/5 ở `W = 0.6, 0.8, 1.0, 1.4, 1.6 m` và 4/5 ở `W = 1.2 m`), còn tại `l_d >= 0.4 m` tỉ lệ tới đích giảm xuống `0/5`–`4/5` và về `0/5` hoàn toàn từ `l_d >= 0.6 m`. Nguyên nhân: đường A* đi sát biên làm phồng quanh các góc cua thay vì đi giữa hành lang, nên pure pursuit với `l_d >= 0.4 m` lập tức cắt vào tường trong.
- **Biểu đồ trực quan** (vẽ từ `results/*.csv` bằng `src/robot/figures/plot.py`):
  - ![Heatmap TN B centerline vs A*](../../src/robot/figures/phase_heatmap.png)
  - ![Tổng hợp TN A và Bonus LiDAR](../../src/robot/figures/matrix_summary.png)

## Ghi nhận hỗ trợ

Sử dụng công cụ AI hỗ trợ viết code triển khai các hàm trong `solution.py`, tạo script vẽ biểu đồ `plot.py`, chạy kiểm thử và tổng hợp số liệu từ `results.json`/`results/*.csv`. Toàn bộ thuật toán, công thức và kết quả chạy thực nghiệm đã được kiểm tra và xác minh bằng `pytest` và `verify.py --rerun`.

---

# Nhánh phụ

Phần dưới đây hoàn thiện đầy đủ nhánh phụ **AV** (`src/av/`, sử dụng cùng `MSSV = 2A202603736`, không tính bonus nhánh phụ theo quy định rubric).

## 0. Dự đoán so với kết quả (AV)

| TN | Dự đoán (chép từ `results.json`) | Kết quả đo | Đúng / sai | Vì sao |
|---|---|---|---|---|
| C | Du doan A* voi lam ph inflation 2 o (va giam dan neu can) ket hop bo goc fillet r = 3 m se tim duoc duong hop le (do cong <= 0.40 1/m) va do xe thanh cong ca 3/3 bai o van toc 1.5 m/s. | Tìm được đường hợp lệ (`valid=True`) cho 3/3 bãi, nhưng **2/3** bãi đỗ thành công và **1/3** bãi (`seed 7405331695578084603`) có `max_curvature = 0.684 1/m > 0.40 1/m` dẫn tới va chạm khi bám đường. | Đúng một phần | Ở một bãi có lối rẽ hẹp, góc ngoặt ngắn không đủ chiều dài để bo cung `r = 3 m` nên `fillet` giữ góc gắt, vượt giới hạn độ cong `0.40 1/m`. |
| A | Du doan Stanley se mat on dinh / dao dong manh truoc pure pursuit o van toc cao 30 m/s va tre 0.2-0.3 s, vi Stanley do sai so tai truc truoc (khong co khoang nhin truoc lon nhu pure pursuit l_d = max(4, 0.5*v)), trong khi quang duong tre v*tau = 6-9 m. | Stanley hỏng (`off_road`) trước pure pursuit: hỏng ngay từ `τ = 0.2 s` ở cả `23 m/s` (`cte = 0.389 m`) và `30 m/s` (`cte = 0.365 m`), trong khi pure pursuit hoàn thành tới `τ = 0.2 s` ở mọi tốc độ và chỉ hỏng ở `τ = 0.3 s`. | Đúng | Đúng cơ chế: Stanley phản ứng với sai số tức thời tại trục trước nên bị trễ pha mạnh khi `v·τ` lớn, còn pure pursuit có khoảng nhìn trước `l_d = 0.5 v` hoạt động như bộ lọc làm mượt tự nhiên. |
| B | Du doan tham so (k_lat, k_soft) chon o tre 0.1 s se giam hieu qua va co the mat on dinh (tang CTE rms, jerk_max_settled, tham chi off_road) o tre 0.2 s va 0.3 s vi Stanley do sai so tai truc truoc khong du bao truoc tre actuator, khien hieu chinh muon gay qua dieu chinh. | Tham số chọn `(k_lat = 2.5, k_soft = 1.0)` đạt 4/4 ở `τ = 0 s` và `0.1 s` (`CTE rms = 0.243 m`), nhưng ở `τ = 0.2 s` và `0.3 s` hoàn thành **0/4** (`CTE rms` tăng vọt lên `1.024 m` và `1.004 m`, `jerk_max_settled` lên `477.4` và `506.0 m/s^3`). | Đúng | Độ lợi cao `k_lat = 2.5` tối ưu cho `τ = 0.1 s` khuếch đại sai số quá khứ ở `τ >= 0.2 s`, gây dao động phân kỳ và văng khỏi làn. |

## 1. Động học và đỗ xe (TN C)

- Bán kính quay tính tay ở `δ_max = 0.55 rad`, trục cơ sở `L = 2.8 m`: `R = L / tan(δ_max) = 2.8 / tan(0.55) = 4.567 m`, tức độ cong cực đại vật lý của xe `κ_max = 1 / R = 0.219 1/m`.
- So với bán kính fillet `3 m` của `plan_parking` (`κ = 1/3 = 0.333 1/m`) và giới hạn độ cong `0.40 1/m` của bãi đỗ: bán kính quay tối thiểu của xe (`4.567 m`) lớn hơn bán kính fillet (`3 m`), nên ở các góc bo `r = 3 m` xe phải bám với sai số theo vết lớn hơn một chút nhưng vẫn vào được ô đích nếu đủ không gian; ngược lại nếu một đoạn gấp quá ngắn không bo tròn được khiến `κ > 0.40 1/m`, xe sẽ không kịp cua và va chạm.

| Seed | Hợp lệ | Độ cong lớn nhất (1/m) | Độ dài (m) | Tới đích |
|---|---|---|---|---|
| `14331430978225858183` | True | 0.323 | 37.48 | True |
| `14560278735453448361` | True | 0.357 | 39.24 | True |
| `7405331695578084603` | True | 0.684 | 36.58 | False (va chạm) |

Nhận xét: Cả 3/3 seed đều tìm được đường đi hợp lệ về mặt va chạm (`valid=True`), trong đó 2/3 seed đầu đạt `κ_max <= 0.40 1/m` (`0.323` và `0.357 1/m`) và đỗ xe thành công ở `1.5 m/s`. Seed thứ 3 bị góc gắt cục bộ (`0.684 1/m`) vượt khả năng quay của xe (`0.219 1/m`) nên va chạm lúc vào cua.

## 2. Trễ actuator (TN A)

Bảng `completed` / CTE rms (m), đường trống, seed tuning đầu tiên (`10166630701646892131`).

| Luật | Tốc độ (m/s) | τ = 0 s | τ = 0.1 s | τ = 0.2 s | τ = 0.3 s |
|---|---|---|---|---|---|
| pure pursuit | 15 | ok / 0.015 | ok / 0.015 | ok / 0.015 | off_road / 0.378 |
| pure pursuit | 23 | ok / 0.023 | ok / 0.023 | ok / 0.023 | off_road / 0.443 |
| pure pursuit | 30 | ok / 0.029 | ok / 0.027 | ok / 0.027 | off_road / 0.518 |
| Stanley | 15 | ok / 0.057 | ok / 0.057 | ok / 0.058 | off_road / 0.301 |
| Stanley | 23 | ok / 0.083 | ok / 0.083 | off_road / 0.389 | off_road / 0.322 |
| Stanley | 30 | ok / 0.098 | ok / 0.098 | off_road / 0.365 | off_road / 0.349 |

- Luật hỏng trước: **Stanley** hỏng (`off_road`) trước ở `v = 23 m/s` và `30 m/s` ngay tại mức trễ `τ = 0.2 s` (`CTE rms = 0.389 m` và `0.365 m`, `jerk_max_settled = 533.4` và `580.5 m/s^3`).
- Cơ chế: Quãng xe đi trong thời gian trễ ở `v = 23 m/s`, `τ = 0.2 s` là `v · τ = 23 × 0.2 = 4.6 m` (và `30 × 0.3 = 9.0 m` ở `30 m/s, 0.3 s`). Khoảng nhìn trước của pure pursuit là `l_d = max(4, 0.5 v) = 11.5 m` ở `23 m/s` (lớn hơn `v · τ`), giúp giảm độ lợi hồi tiếp và giữ ổn định tới `τ = 0.2 s`. Ngược lại, Stanley đo sai số ngay tại **trục trước** (`L/2 = 1.4 m` trước trọng tâm) không có khoảng nhìn trước lớn, nên khi `v · τ` lớn hơn nhiều so với `L/2`, lệnh lái phản ứng với sai số quá khứ gây lệch pha > 90° và dao động phân kỳ.
- Độ êm: so bằng `jerk_max_settled`, không bằng `jerk_max`, vì khi có trễ `n` bước đầu hàng đợi trống làm xe chạy không lái rồi nhận bước nhảy lệnh đầu tiên khiến `jerk_max` luôn vọt lên `36–40 m/s^3` ở mọi luật; bỏ 1 s đầu mới phản ánh đúng độ êm ổn định.

## 3. Controller cao tốc (TN B)

- Tham số chọn trên seed tuning ở trễ `0.1 s`: **`k_lat = 2.5`, `k_soft = 1.0`**. Lý do (theo `tune.csv`): cả 9 tổ hợp đều hoàn thành `4/4`, và `(2.5, 1.0)` đạt CTE rms trung vị thấp nhất (`0.243 m`, cùng với `(2.5, 2.0)` rồi chọn cặp có bộ tham số nhỏ hơn theo thứ tự từ điển).
- Seed eval ở trễ `0 s` (trung vị 4 seed):

| Metric | Đo được | Ngưỡng | Đạt |
|---|---|---|---|
| Hoàn thành | 4/4 | 4/4 | Đạt |
| CTE rms (m) | 0.243 | ≤ 0.30 | Đạt |
| `jerk_max_settled` (m/s³) | 6.12 | ≤ 8 | Đạt |
| Gia tốc ngang lớn nhất (m/s²) | 1.05 | ≤ 3.0 | Đạt |
| Thời gian hoàn thành (s) | 51.53 | | |

- Ở trễ `0.1 / 0.2 / 0.3 s`:
  - `τ = 0.1 s`: hoàn thành **4/4**, tiến độ TB `1.000`, CTE rms trung vị `0.243 m`.
  - `τ = 0.2 s`: hoàn thành **0/4**, tiến độ TB `0.078`, CTE rms trung vị `1.024 m`.
  - `τ = 0.3 s`: hoàn thành **0/4**, tiến độ TB `0.057`, CTE rms trung vị `1.004 m`.
  - Cơ chế: Như mục 2, controller dùng Stanley với `k_lat = 2.5` tại trục trước; ở `τ >= 0.2 s` trễ pha tích lũy cùng độ lợi cao làm xe dao động vượt biên làn ngay từ đầu đường và thoát làn (`off_road`).

## 4. Giới hạn (AV)

1. Kết quả thu từ mô phỏng động học xe đạp lý tưởng trong AV-SIM, bỏ qua động lực học lốp phi tuyến và độ trễ hệ thống phanh/động cơ tách biệt.
2. TN A chỉ chạy trên một seed đường trống duy nhất (không có xe khác cắt làn và không thay đổi biên độ cong của đường).
3. TN B chỉ tuning ở một mức trễ `0.1 s` với lưới cố định 9 cặp `(k_lat, k_soft)` và tốc độ mặc định `23 m/s`, không tối ưu cho mức trễ lớn `0.2–0.3 s`.

Thảo luận diffusion planner: Dù planner là mô hình diffusion, quỹ đạo sinh ra vẫn phải qua controller bám đường (Stanley/pure pursuit) và chịu trễ actuator `τ`, nên hiện tượng mất ổn định ở `τ >= 0.2 s` trong TN A vẫn xảy ra nếu không bù trễ ở tầng điều khiển. Trước khi gửi quỹ đạo từ diffusion cho xe, cần kiểm tra tính trơn (độ cong, gia tốc ngang, jerk), tính không va chạm với các xe dự đoán và tính liên tục theo thời gian.

## So sánh hai nhánh

Ở cả hai nhánh, sai số bám đường (CTE rms) đều nhạy mạnh với hai yếu tố hình học và thời gian của vòng điều khiển kín, nhưng theo cơ chế đối lập nhau giữa **độ trễ phản hồi** (nhánh AV) và **khoảng nhìn trước** (nhánh Robot):

- **Nhánh AV (ảnh hưởng của trễ actuator `τ` và tốc độ `v`)**: Khi giữ tốc độ `v_set = 23 m/s` trên đường trống (TN A), CTE rms của Stanley tăng nhẹ từ `0.083 m` (tại `τ = 0.0 s` và `0.1 s`, hoàn thành) rồi bùng nổ mất ổn định lên `0.389 m` (`off_road`) tại `τ = 0.2 s`; tương tự ở TN B với controller đầy đủ có xe khác, CTE rms trung vị trên 4 seed eval giữ nguyên `0.243 m` ở `τ = 0.0–0.1 s` (4/4 hoàn thành) nhưng nhảy vọt lên `1.024 m` ở `τ = 0.2 s` (0/4 hoàn thành). Ngược lại, pure pursuit với khoảng nhìn trước lớn `l_d = max(4, 0.5 v) = 11.5 m` tại `23 m/s` giữ được `CTE rms = 0.023 m` tới tận `τ = 0.2 s` trước khi hỏng ở `τ = 0.3 s` (`0.443 m`).
- **Nhánh Robot (ảnh hưởng của khoảng nhìn trước `l_d` và bề rộng hành lang `W`)**: Khi không có trễ actuator ở `v_ref = 0.6 m/s`, tăng khoảng nhìn trước `l_d` làm pure pursuit cắt góc nhiều hơn nên CTE rms **tăng đơn điệu**: trên TN A (phòng có vật cản với `astar_smooth`), CTE rms trung vị tăng từ `0.029 m` (`l_d = 0.3 m`, 5/5) lên `0.067 m` (`l_d = 0.6 m`, 4/5) và `0.157 m` (`l_d = 1.0 m`, 3/5); trên TN B (hành lang zig-zag, các cấu hình eval đạt 5/5), CTE rms trung vị tăng đều từ `0.030 m` (tại `W = 0.6 m, l_d = 0.4 m`) lên `0.087 m` (`W = 1.0 m, l_d = 0.8 m`) và `0.164 m` (`W = 1.4 m, l_d = 1.2 m`).
- **Kết luận chung**: Khoảng nhìn trước lớn giúp giảm độ lợi và chống mất ổn định khi có trễ thời gian (AV ở `23 m/s, τ = 0.2 s`), nhưng lại làm tăng CTE do cắt góc trong không gian chật hẹp nhiều vật cản tĩnh (Robot ở `0.6 m/s` với `l_d >= 0.6 m` hoặc `W < l_d + 0.2 m`).
