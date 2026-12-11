# Báo cáo Day 25 · Lập kế hoạch và điều khiển · Nhánh Robot

- Họ tên: Nguyễn Mạnh Quân
- MSSV: 2A202603776
- Repo: https://github.com/osgi23/K5-L3-Track4-DAY25-NguyenManhQuan-2A202603776-ROBOT

Mọi số đo thực nghiệm dưới đây được trích trực tiếp từ `src/robot/results.json` và `src/robot/results/*.csv` (chạy trên mô phỏng numpy 2D của lab, không suy ra cho robot thật).

## 0. Dự đoán so với kết quả

| TN | Dự đoán (chép từ `results.json`) | Kết quả đo | Đúng / sai | Vì sao |
|---|---|---|---|---|
| A | Mình đoán ở v_ref 0.6 m/s, cặp astar_smooth với l_d 0.6 m sẽ đứng đầu theo tỉ lệ tới đích rồi thời gian TB, vì shortcut giảm góc gắt 45-90 độ của A* thô giúp bám nhanh hơn, còn l_d 1.0 m dễ cắt góc vượt biên phồng 0.05 m gây va chạm và l_d 0.3 m bám sát nhưng chậm hơn. | Trên 5 seed tuning ở `v_ref = 0,6 m/s`, cặp thắng theo tỉ lệ tới đích rồi thời gian TB là **`astar_smooth` với `l_d = 0,3 m`** (`5/5`, thời gian TB `10,25 s`), nhanh hơn `astar_smooth` ở `l_d = 0,6 m` (`5/5`, `10,70 s`). Mọi planner ở `l_d = 1,0 m` đều có va chạm (`1–2/5` lượt va chạm). | Đúng một phần (đúng planner và cơ chế va chạm ở `l_d = 1,0 m`; sai ở `l_d` thắng giữa `0,3 m` và `0,6 m`) | Đúng rằng `shortcut` rút ngắn đường và giảm độ cong cực đại trung vị của A* từ `14,84` xuống `8,64 1/m`, và `l_d = 1,0 m` cắt góc vượt biên phồng `0,05 m` gây va chạm. Tuy nhiên mình đánh giá thiếu hiệu ứng giảm tốc gần đích trong `navigate`: khi `d_goal < l_d`, `v_ref` bị giảm theo `d_goal / l_d`, nên `l_d = 0,6 m` giảm tốc sớm hơn `l_d = 0,3 m` một đoạn `0,3 m` ở cuối phòng (tốn thêm ~`0,45 s`), trong khi đường đã làm mượt không có quá nhiều góc gắt khiến `l_d = 0,3 m` phải giảm tốc nhiều. |
| B | Mình đoán ở v_ref 0.6 m/s trên hành lang zig-zag bám tâm, ranh giới giữa tới đích và va chạm tăng gần tuyến tính theo khoảng hở hữu ích (W/2 - 0.2 m), cỡ l_d <= 0.8*(W - 0.4) m, vì pure pursuit cắt dây cung vào góc trong tỷ lệ với l_d nên khi độ lấn góc vượt W/2 - 0.2 m robot sẽ quẹt tường trong; ở W 0.6 m chỉ l_d nhỏ 0.2-0.4 m qua được còn W >= 1.2 m chịu được l_d lớn hơn. | Trên 5 seed tuning ở `v_ref = 0,6 m/s`, ranh giới vùng đạt `5/5` tăng tuyến tính theo bề rộng với quan hệ **`l_d ≲ W − 0,2 m`**: `W = 0,6 m` đạt `5/5` tới `l_d = 0,4 m` (`0/5` ở `0,6 m`); `W = 0,8 m` tới `0,6 m` (`1/5` ở `0,8 m`); `W = 1,0 m` tới `0,8 m`; `W = 1,2 m` tới `1,0 m`; `W = 1,4 m` tới `1,2 m`; `W = 1,6 m` đạt `5/5` ở cả `1,4 m`. | Đúng về hình dạng tuyến tính và cơ chế cắt góc; hơi bảo thủ về hệ số | Hệ số `0,8 * (W − 0,4)` dự đoán ở `W = 0,6 m` chỉ `l_d ≲ 0,16 m` và ở `W = 1,2 m` là `0,64 m`, chặt hơn thực tế (`0,4 m` và `1,0 m`). Nguyên nhân là khoảng cách từ đỉnh tâm hành lang đến góc tường trong theo đường phân giác là `(W/2)/cos(θ/2) − 0,2` (lớn hơn `W/2 − 0,2` do hệ số `1/cos(θ/2) ≥ √2` ở góc `90°`), đồng thời giới hạn tốc độ góc `w_max = 2 rad/s` và động học bước `unicycle_step` khiến quỹ đạo vòng cung của robot lấn ít hơn dây cung nối thẳng tới mục tiêu. |

## 1. Tay máy và lưới chiếm chỗ

- `arm`: **117/200** điểm với tới được, sai số FK lớn nhất **`3,78e-16 m`** (từ `results.json`). Số điểm kỳ vọng theo vành khuyên `|l1 − l2| ≤ r ≤ l1 + l2` (với `l1 = 0,4 m`, `l2 = 0,3 m`, tức `0,1 m ≤ r ≤ 0,7 m`): **117** (khớp 100%).
- Điểm `(0,5; 0,2)`: có khoảng cách tới gốc $r = \sqrt{0{,}5^2 + 0{,}2^2} = \sqrt{0{,}29} \approx 0{,}5385\text{ m}$, nằm nghiêm ngặt bên trong vành khuyên $[0{,}1;\; 0{,}7]\text{ m}$ nên có **2 nghiệm IK** đối xứng dấu $q_2$. Theo luật cos:
  $$\cos q_2 = \frac{x^2 + y^2 - l_1^2 - l_2^2}{2 l_1 l_2} = \frac{0{,}29 - 0{,}16 - 0{,}09}{2 \cdot 0{,}4 \cdot 0{,}3} = \frac{0{,}04}{0{,}24} = \frac{1}{6} \Rightarrow |q_2| = \arccos\!\left(\tfrac{1}{6}\right) \approx 1{,}4033\text{ rad}\; (80{,}41^\circ)$$
  Với $q_1 = \operatorname{atan2}(y, x) - \operatorname{atan2}(l_2 \sin q_2,\; l_1 + l_2 \cos q_2)$, hai cặp nghiệm $(q_1, q_2)$ là:
  - Nhánh khuỷu trên (`elbow_up`, $q_2 \le 0$): `(q1, q2) = (0,9620; -1,4033) rad` $\approx (55{,}12^\circ;\; -80{,}41^\circ)$.
  - Nhánh khuỷu dưới (`elbow_down`, $q_2 \ge 0$): `(q1, q2) = (-0,2010; +1,4033) rad` $\approx (-11{,}52^\circ;\; +80{,}41^\circ)$.
- Một vật cản điểm sau khi làm phồng bán kính `radius = 0,25 m` trên lưới `res = 0,05 m` có bán kính theo ô lưới là $R = 0{,}25 / 0{,}05 = 5$ ô. Một ô cách tâm $(d_i, d_j)$ bị chiếm khi $(d_i \cdot 0{,}05)^2 + (d_j \cdot 0{,}05)^2 \le 0{,}25^2 \iff d_i^2 + d_j^2 \le 25$. Đếm theo từng giá trị $|d_i|$:
  - $|d_i| = 0$: $d_j \in [-5, 5]$ → $11$ ô;
  - $|d_i| = 1$: $d_j^2 \le 24 \Rightarrow d_j \in [-4, 4]$ → $2 \times 9 = 18$ ô;
  - $|d_i| = 2$: $d_j^2 \le 21 \Rightarrow d_j \in [-4, 4]$ → $2 \times 9 = 18$ ô;
  - $|d_i| = 3$: $d_j^2 \le 16 \Rightarrow d_j \in [-4, 4]$ → $2 \times 9 = 18$ ô;
  - $|d_i| = 4$: $d_j^2 \le 9 \Rightarrow d_j \in [-3, 3]$ → $2 \times 7 = 14$ ô;
  - $|d_i| = 5$: $d_j^2 \le 0 \Rightarrow d_j = 0$ → $2 \times 1 = 2$ ô.
  Tổng cộng chiếm $11 + 18 + 18 + 18 + 14 + 2 = \mathbf{81}$ ô (xấp xỉ diện tích đĩa $\pi R^2 = 25\pi \approx 78{,}54$ ô). Khi làm phồng mọi vật cản ra ít nhất bằng bán kính robot $r = 0{,}20\text{ m}$ (tổng Minkowski của vật cản với hình tròn robot), điều kiện hình tròn robot không chạm vật cản tương đương tâm robot không đi vào vùng bị chiếm — nhờ đó planner chỉ cần lập kế hoạch cho một điểm duy nhất.

## 2. Planner × controller (TN A)

Seed tuning (5 phòng 10 × 10 m, 10 vật cản, biên làm phồng `0,25 m`), `v_ref = 0,6 m/s`. Mỗi ô: tới đích / va chạm (trên 5), thời gian TB của lượt tới đích (s), khoảng hở nhỏ nhất `min_clearance` (m).

| Planner | `l_d` = 0,3 m | `l_d` = 0,6 m | `l_d` = 1,0 m | Lập kế hoạch (ms, trung vị) | Độ cong lớn nhất (1/m, trung vị) |
|---|---|---|---|---|---|
| A* | 5/5 · 0 va chạm · 10,68 s · hở 0,059 m | 5/5 · 0 va chạm · 10,92 s · hở 0,006 m | 3/5 · 2 va chạm · 11,52 s · hở -0,004 m | 6,77 | 14,842 |
| A* + làm mượt | 5/5 · 0 va chạm · 10,25 s · hở 0,064 m | 5/5 · 0 va chạm · 10,70 s · hở 0,026 m | 3/5 · 2 va chạm · 11,32 s · hở -0,009 m | 12,38 | 8,639 |
| RRT* | 5/5 · 0 va chạm · 10,32 s · hở 0,063 m | 5/5 · 0 va chạm · 10,72 s · hở 0,038 m | 4/5 · 1 va chạm · 11,70 s · hở -0,002 m | 128,70 | 9,540 |
| RRT* + làm mượt | 5/5 · 0 va chạm · 10,28 s · hở 0,061 m | 5/5 · 0 va chạm · 10,71 s · hở 0,032 m | 3/5 · 2 va chạm · 12,07 s · hở -0,003 m | 133,59 | 6,599 |

- **Cặp được chọn trên seed tuning** (theo tỉ lệ tới đích rồi thời gian TB nhỏ nhất ở `v_ref = 0,6 m/s`): **`astar_smooth` với `l_d = 0,3 m`** (`5/5`, thời gian TB `10,25 s`, `CTE rms` trung vị `0,032 m`, khoảng hở nhỏ nhất `0,064 m`).
- **Kết quả trên 5 seed eval** cho cặp `astar_smooth`, `l_d = 0,3 m`, `v_ref = 0,6 m/s`: tới đích **5/5** (0 va chạm), thời gian TB **`14,95 s`**, `CTE rms` trung vị **`0,027 m`** (`0,0265 m`), khoảng hở nhỏ nhất **`0,058 m`** (`0,0580 m`).
- **Thời gian lập kế hoạch** (trên 5 phòng tuning, lưới `0,05 m`): `astar` có thời gian lập kế hoạch trung vị `6,77 ms` với trung vị `n_expanded = 1571` ô, nhanh hơn khoảng **19 lần** so với `rrtstar` (`128,70 ms` trung vị với `n_nodes = 956` nút, do RRT* chạy đủ 1500 vòng lấy mẫu, tìm láng giềng và nối lại cùng nhiều lần kiểm tra đoạn trống `grid_segment_free`). Bước cắt tắt `shortcut` (200 lượt) chỉ cộng thêm ~`5,6 ms` vào `astar` (`astar_smooth`: `12,38 ms`) và ~`4,9 ms` vào `rrtstar` (`rrtstar_smooth`: `133,59 ms`), nhưng giảm độ cong cực đại trung vị của A* từ `14,842 1/m` xuống `8,639 1/m` và rút độ dài đường trung vị từ `6,209 m` xuống `5,958 m`, nhờ đó ở cùng `l_d = 0,3 m` và `v_ref = 0,6 m/s`, `astar_smooth` nhanh hơn `astar` thô `0,43 s` về thời gian TB (`10,25 s` so với `10,68 s`).
- **Cơ chế của các lượt va chạm:** Trên toàn bộ 60 lượt tuning ở `v_ref = 0,6 m/s`, **0/40 lượt va chạm** xảy ra ở `l_d = 0,3 m` và `0,6 m`, còn toàn bộ **7 lượt va chạm** đều xảy ra ở `l_d = 1,0 m` (`2` ở `astar`, `2` ở `astar_smooth`, `1` ở `rrtstar`, `2` ở `rrtstar_smooth`). Nguyên nhân là biên làm phồng trên lưới chỉ dự phòng thêm `INFLATE − ROBOT_RADIUS = 0,25 − 0,20 = 0,05 m` quanh vật cản. Khi pure pursuit dùng `l_d = 1,0 m`, robot nhắm xa qua đỉnh góc cua quanh vật cản nên cắt sâu vào phía trong góc. Phép tính gần đúng cho một góc cua `90°` trên đường tham chiếu: khi robot cách đỉnh góc $a = l_d / \sqrt{2} \approx 0{,}707\text{ m}$ và điểm look-ahead nằm sau đỉnh $0{,}707\text{ m}$, khoảng lấn vào trong góc của dây cung so với đỉnh đường là $d_{\text{cut}} = l_d / (2\sqrt{2}) \approx 0{,}354\text{ m}$ — lớn gấp **7 lần** biên an toàn `0,05 m`. Số đo xác nhận rõ: khi tăng `l_d` từ `0,3 m` lên `0,6 m` và `1,0 m` trên `astar_smooth` ở `v_ref = 0,6 m/s`, `CTE rms` trung vị tăng từ `0,032 m` → `0,070 m` → `0,140 m` (và `cte_max` đạt `0,423 m` ở lượt va chạm seed `16849455996370350306`), kéo `min_clearance` từ `+0,064 m` → `+0,026 m` xuống `-0,009 m` (chạm vật cản).

## 3. Câu hỏi mở: khoảng nhìn trước × bề rộng hành lang (TN B)

Seed tuning, đường tham chiếu = tâm hành lang, `v_ref = 0,6 m/s`. Mỗi ô: số lượt tới đích trên 5.

| `W` (m) \ `l_d` (m) | 0,2 | 0,4 | 0,6 | 0,8 | 1,0 | 1,2 | 1,4 | `l_d` chọn | Eval (tới đích · thời gian TB) |
|---|---|---|---|---|---|---|---|---|---|
| 0,6 | 5 | 5 | 0 | 0 | 0 | 0 | 0 | 0,4 | 5/5 · 18,56 s |
| 0,8 | 5 | 5 | 5 | 1 | 0 | 0 | 0 | 0,6 | 5/5 · 18,38 s |
| 1,0 | 5 | 5 | 5 | 5 | 1 | 0 | 0 | 0,8 | 5/5 · 18,29 s |
| 1,2 | 5 | 5 | 5 | 5 | 5 | 1 | 0 | 1,0 | 5/5 · 18,13 s |
| 1,4 | 5 | 5 | 5 | 5 | 5 | 5 | 3 | 1,2 | 5/5 · 18,11 s |
| 1,6 | 5 | 5 | 5 | 5 | 5 | 5 | 5 | 1,2 | 5/5 · 18,11 s |

- **Quan hệ gần đúng của ranh giới:** Trên lưới đo ở `v_ref = 0,6 m/s` với hành lang zig-zag bám tâm (góc cua `60°–110°`), vùng đạt `5/5` tới đích tuân theo quan hệ tuyến tính rất rõ:
  $$l_d \lesssim W - 0{,}2\text{ m}$$
  Cụ thể trong bảng tuning: ngay trên đường `l_d = W − 0,2 m`, mọi ô `(W, l_d) = (0,6; 0,4)`, `(0,8; 0,6)`, `(1,0; 0,8)`, `(1,2; 1,0)`, `(1,4; 1,2)`, `(1,6; 1,4)` đều đạt **`5/5`**; chỉ cần tăng thêm một nấc `0,2 m` lên đường `l_d = W` thì tỉ lệ tới đích lập tức sụp xuống `0/5` (`W = 0,6 m`), `1/5` (`W = 0,8; 1,0; 1,2 m`) và `3/5` (`W = 1,4 m`). Trên 5 seed eval, toàn bộ `l_d` được chọn theo từng bề rộng đều đạt **`5/5`** (tổng `30/30` lượt eval thành công), với khoảng hở nhỏ nhất tăng từ `0,006 m` (`W = 0,6 m`, `l_d = 0,4 m`) lên `0,175 m` (`W = 1,6 m`, `l_d = 1,2 m`).
- **Giải thích hình học:** Với robot tròn bán kính $r = 0{,}2\text{ m}$ đi theo tâm hành lang rộng $W$, khoảng hở từ tâm hành lang đến tường là $W/2$, còn khoảng cách dọc đường phân giác từ đỉnh góc tâm hành lang tới đỉnh tường góc trong (ở góc cua $\theta$) là $\frac{W}{2\cos(\theta/2)}$. Để thân robot không chạm góc tường trong, tâm robot đi qua phân giác phải cách đỉnh tâm hành lang không quá:
  $$d_{\text{an toàn}}(\theta) = \frac{W}{2\cos(\theta/2)} - r = \frac{W}{2\cos(\theta/2)} - 0{,}2\text{ m}$$
  Khi pure pursuit bám mục tiêu cách $l_d$, tại góc cua gắt nhất của hành lang ($\theta = 110^\circ \Rightarrow \theta/2 = 55^\circ$, $\cos 55^\circ \approx 0{,}5736$, $\tan 55^\circ \approx 1{,}4281$), dây cung đối xứng dài $l_d$ lấn về phía góc trong dọc phân giác một đoạn $d_{\text{cut}} = \frac{l_d}{2}\tan(\theta/2) \approx 0{,}714\,l_d$. Trong thực tế vòng cung pure pursuit không bám sát dây cung mà cong nhẹ ra ngoài nên độ lấn thực tế cỡ $d_{\text{thực}} \approx \alpha\,l_d$ với $\alpha \in [0{,}55;\; 0{,}71]$. Kiểm tra bằng phép tính cụ thể với $r = 0{,}2\text{ m}$ tại góc $110^\circ$:
  - Ở `W = 0,6 m`: $d_{\text{an toàn}} = \frac{0{,}30}{0{,}5736} - 0{,}20 \approx 0{,}323\text{ m}$. Điều kiện $0{,}714\,l_d \le 0{,}323 \Rightarrow l_d \lesssim 0{,}45\text{ m}$ — khớp sát với thực nghiệm (`l_d = 0,4 m` đạt `5/5`, `l_d = 0,6 m` rớt còn `0/5`).
  - Ở `W = 1,0 m`: $d_{\text{an toàn}} = \frac{0{,}50}{0{,}5736} - 0{,}20 \approx 0{,}672\text{ m}$. Điều kiện $0{,}714\,l_d \le 0{,}672 \Rightarrow l_d \lesssim 0{,}94\text{ m}$ — khớp sát với thực nghiệm (`l_d = 0,8 m` đạt `5/5`, `l_d = 1,0 m` rớt còn `1/5`).
  - Độ dốc lý thuyết $\frac{\Delta l_d}{\Delta W} \approx \frac{1}{2\cos(\theta/2)\,\alpha} \approx 1{,}0$ giải thích trực tiếp vì sao ranh giới có dạng tuyến tính $l_d \lesssim W - 0{,}2\text{ m}$.
- **Khi nào quan hệ này có thể sai, và kiểm thế nào:** Quan hệ `l_d ≲ W − 0,2 m` sẽ **sai** trong ít nhất ba trường hợp: (1) **đổi đường tham chiếu từ tâm hành lang sang đường ngắn nhất như A*** (đã kiểm ở mục 5 Bonus `--astar`: A* ép sát tường trong cách đúng `0,25 m`, nên khoảng hở hữu ích còn `0,05 m` độc lập với `W`, làm ranh giới sụp xuống `l_d ≤ 0,2 m` ở mọi `W`); (2) **tăng tốc độ `v_ref`** (ví dụ `0,8 m/s`, khi đó bán kính quay tối thiểu $R_{\min} = v_{\text{ref}} / w_{\max}$ tăng từ `0,30 m` lên `0,40 m` và quán tính gia tốc góc `A_W = 6 rad/s²` làm robot cắt góc rộng hơn hoặc trượt ra tường ngoài); hoặc (3) **góc cua gắt hơn `110°`** (ví dụ chữ U `150°`, khi $\tan(\theta/2)$ tăng vọt). Cách kiểm chứng: chạy một script riêng gọi `robot_lab.experiments.phase_map(seeds, v_ref=0.8)` (hoặc tạo `corridor_world` với `turn_deg=(120.0, 150.0)`) rồi so lại độ dốc và giao điểm ranh giới `W × l_d` với bảng ở `v_ref = 0,6 m/s`.
- **`l_d` chọn tăng hay giảm theo `W`, và vì sao quy tắc `choose` cho kết quả đó:** `l_d` được chọn trên seed tuning ở `v_ref = 0,6 m/s` **tăng dần theo `W`** từ `0,4 m` (`W = 0,6 m`) → `0,6 m` (`W = 0,8 m`) → `0,8 m` (`W = 1,0 m`) → `1,0 m` (`W = 1,2 m`) → `1,2 m` (`W = 1,4 m`), rồi giữ nguyên `1,2 m` ở `W = 1,6 m`. Lý do là `choose` chọn tỉ lệ tới đích cao nhất (`5/5`) trước, sau đó chọn thời gian TB nhỏ nhất: trong vùng an toàn, tăng `l_d` giúp pure pursuit cắt mượt các góc zig-zag (đoạn đường chạy thực tế ngắn hơn và ít phải giảm tốc khi kẹp `w_max`), nên thời gian TB trên tuning giảm đều từ `21,30 s` (`l_d = 0,2 m`) → `19,84 s` (`0,4 m`) → `19,64 s` (`0,6 m`) → `19,50 s` (`0,8 m`) → `19,33 s` (`1,0 m`) → `19,22 s` (`1,2 m`). Tại `W = 1,6 m`, dù `l_d = 1,4 m` cũng đạt `5/5`, thời gian TB lại nhích lên `19,31 s` (chậm hơn `0,09 s` so với `l_d = 1,2 m`) vì trong `navigate` robot bắt đầu giảm tốc sớm hơn khi `d_goal < l_d`, nên `choose` giữ `l_d = 1,2 m`.

## 4. Giới hạn

1. **Chỉ là mô phỏng hình học 2D đơn giản (`world.py`):** Robot được mô hình là hình tròn bán kính `0,2 m` chạy `unicycle_step` ở `20 Hz` chỉ có giới hạn gia tốc dài/góc (`1,5 m/s²`, `6 rad/s²`), không có trượt bánh, không có ma sát, không có trễ truyền lệnh và không có sai số định vị (pose ground-truth). Vì vậy mọi số đo và ngưỡng `l_d` chỉ đúng trong mô phỏng này, không thể áp thẳng sang robot thật.
2. **Chỉ khảo sát một tốc độ chuẩn `v_ref = 0,6 m/s` và một biên làm phồng `0,25 m`:** Cả TN A và TN B cố định `v_ref = 0,6 m/s` (nhỏ hơn `V_MAX = 0,8 m/s`) và biên dự phòng `0,05 m`. Nếu tăng `v_ref` lên `0,8 m/s`, bán kính quay tối thiểu $v/w_{\max}$ tăng từ `0,3 m` lên `0,4 m`, có thể làm dịch ranh giới ở TN B và khiến `l_d = 0,3 m` ở TN A bắt đầu dao động hoặc mất ổn định.
3. **Cỡ mẫu nhỏ (5 seed tuning, 5 seed eval) và hình học môi trường cố định:** Chỉ có 5 phòng ngẫu nhiên (10 vật cản tĩnh) và 5 hành lang zig-zag (4 góc `60°–110°`), không có vật cản động. Sự chênh lệch nhỏ như `3/5` so với `4/5` ở `l_d = 1,0 m` trong TN A hay `4/5` so với `5/5` trong bonus `noise` chỉ tương ứng 1 seed nên độ không chắc chắn thống kê lớn.

**Thảo luận diffusion planner:** Dù thay A*/RRT* bằng một diffusion planner học từ dữ liệu (như Diffuser hay Diffusion Policy), mô hình vẫn xuất ra một quỹ đạo hoặc chuỗi waypoint để tầng điều khiển cấp thấp bám theo. Do đó, các giới hạn vật lý–hình học của tầng controller đo được trong TN A và TN B vẫn **còn hiệu lực**: nếu pure pursuit dùng `l_d` quá lớn so với khoảng hở thực tế quanh quỹ đạo (ví dụ vượt ranh giới cắt góc ở TN B hay biên an toàn `0,05 m` ở TN A) thì robot vẫn va chạm dù quỹ đạo diffusion bản thân rất mượt; ngược lại nếu diffusion sinh được quỹ đạo có độ cong thấp và cách xa mép vật cản hơn A* (tương tự tâm hành lang thay vì bám sát biên phồng), vùng `l_d` an toàn có thể mở rộng hơn so với A*. Trước khi gửi quỹ đạo do diffusion sinh ra cho robot thật, bắt buộc phải kiểm tra hậu xử lý về va chạm trên bản đồ chiếm chỗ, giới hạn độ cong/động học (`|κ| ≤ w_max / v`, giới hạn gia tốc) hoặc bọc thêm bộ lọc an toàn (safety filter / CBF-QP).

## 5. Bonus

- **Bản đồ tự dựng + lập lại kế hoạch (`navigate_replan`, 5 seed tuning, `l_d = 0,6 m`, `v_ref = 0,6 m/s`):**

| Mức nhiễu `noise_std` (m) | Tới đích (/5) | Va chạm (/5) | Thời gian TB lượt tới đích (s) | Khoảng hở nhỏ nhất `min_clearance` (m) | Số ô `map_hits` TB (ô) |
|---|---|---|---|---|---|
| 0,00 | 3/5 | 2 | 11,07 | -0,004 | 403,8 |
| 0,02 | 5/5 | 0 | 10,82 | +0,0003 | 629,4 |
| 0,05 | 4/5 | 1 | 11,14 | -0,008 | 753,0 |
| 0,10 | 4/5 | 1 | 11,11 | -0,002 | 908,6 |

  So với TN A ở cùng `l_d = 0,6 m` và `v_ref = 0,6 m/s` (có bản đồ biết trước, `astar` đạt **`5/5`**, `0` va chạm, thời gian TB `10,92 s`, `min_clearance` nhỏ nhất `+0,006 m`), khi tự dựng bản đồ từ LiDAR không có bản đồ trước, tỉ lệ tới đích giảm xuống `3/5` ở nhiễu `0,00 m` và `4/5` ở nhiễu `0,05–0,10 m`, trong khi thời gian TB tương đương (`10,82–11,14 s`). Điểm thú vị là ở nhiễu nhỏ `0,02 m`, tỉ lệ tới đích tăng lên `5/5` do nhiễu nhỏ làm rải nhẹ điểm hit ra xung quanh bề mặt vật cản (`map_hits` TB tăng từ `403,8` lên `629,4` ô), vô tình đẩy đường A* lùi xa mép vật cản thêm vài cm và cứu 2 seed vốn sát mép.
- **Phân tích một lượt hỏng:** Xét lượt chạy ở `seed = 8016866205214813697`, mức nhiễu `noise_std = 0,05 m`, `l_d = 0,6 m`, `v_ref = 0,6 m/s`: kết quả `status = collision` tại `t = 3,45 s` sau `n_replans = 4` lượt lập kế hoạch, `map_hits = 340` ô, `min_clearance = -0,0077 m` (cùng seed này cũng va chạm lúc `t = 3,40 s`, `n_replans = 4`, `min_clearance = -0,0039 m` ở `noise_std = 0,00 m`, và thoát sát nút với `min_clearance = +0,00026 m` ở `noise_std = 0,02 m`). **Giả thuyết nguyên nhân:** (1) bản đồ khởi đầu coi vùng khuất là trống (`unknown = free`) và chỉ quét + lập lại kế hoạch mỗi `1,0 s` (giữa hai lần replan robot chạy tới `0,6 m`), nên khi vòng qua góc khuất vật cản, mặt bên bị che khuất chưa đủ hit LiDAR khiến đường A* cắt sát góc hơn bản đồ thật; (2) kết hợp với `l_d = 0,6 m` (ngay cả trên bản đồ hoàn hảo TN A đã có `min_clearance` sát ngưỡng `+0,006 m`) và sai lệch đo xa `±0,05 m` làm méo bề mặt vật cản, robot chỉ cần lệch vài mm khi cắt góc là chạm vật cản (`-0,0077 m`).
- **Ranh giới với đường A* (`phase --astar`, 5 seed tuning, `v_ref = 0,6 m/s`):**

| `W` (m) \ `l_d` (m) | 0,2 | 0,4 | 0,6 | 0,8 | 1,0 | 1,2 | 1,4 |
|---|---|---|---|---|---|---|---|
| 0,6 | 5 | 0 | 0 | 0 | 0 | 0 | 0 |
| 0,8 | 5 | 1 | 0 | 0 | 0 | 0 | 0 |
| 1,0 | 5 | 2 | 0 | 0 | 0 | 0 | 0 |
| 1,2 | 5 | 2 | 0 | 0 | 0 | 0 | 0 |
| 1,4 | 5 | 4 | 0 | 0 | 0 | 0 | 0 |
| 1,6 | 5 | 4 | 0 | 0 | 0 | 0 | 0 |

  So với mục 3 (bám tâm hành lang ở cùng `v_ref = 0,6 m/s`, ranh giới mở rộng tuyến tính `l_d ≲ W − 0,2 m` tới tận `l_d = 1,4 m` ở `W = 1,6 m`), khi đổi sang đường tham chiếu **A* trên lưới làm phồng**, ranh giới **dịch mạnh sang trái và hầu như không còn mở rộng theo `W`**: chỉ `l_d = 0,2 m` đạt `5/5` ở mọi bề rộng, `l_d = 0,4 m` chỉ đạt `0/5–4/5`, và từ `l_d ≥ 0,6 m` toàn bộ **0/5 ở mọi bề rộng `0,6 → 1,6 m`**. Cơ chế: A* tối ưu độ dài đường đi nên luôn **ôm sát mép tường trong** ở khoảng cách đúng bằng bán kính làm phồng `0,25 m` (chỉ dư `0,05 m` so với bán kính robot `0,20 m`), không tận dụng phần bề rộng `W` dư ra như đường tâm hành lang. Vì vậy chỉ cần `l_d ≥ 0,6 m` cắt góc vượt `0,05 m` là robot va chạm ngay cả ở hành lang rộng `1,6 m`.
- **Biểu đồ trình bày** (tạo tự động từ `results/*.csv` bằng script `src/robot/figures/plot.py`):

![Bản đồ pha tới đích theo bề rộng hành lang W và look-ahead l_d](../../src/robot/figures/phase_heatmap.png)

![So sánh khoảng hở TN A và tỉ lệ tới đích theo nhiễu LiDAR](../../src/robot/figures/matrix_and_noise.png)

## Ghi nhận hỗ trợ

- Sử dụng trợ lý AI (Antigravity) để hỗ trợ đọc hiểu cấu trúc bài lab, triển khai và kiểm thử các hàm TODO 1–7 cùng Bonus `navigate_replan` trong `src/robot/robot_lab/solution.py`, TODO 1–7 nhánh phụ trong `src/av/av_lab/solution.py`, viết script vẽ biểu đồ `src/robot/figures/plot.py` và rà soát trình bày báo cáo; toàn bộ code và số đo ở cả hai nhánh đã được kiểm chứng qua `pytest` và `verify.py --rerun`.

---

# Nhánh phụ: AV

Mọi số đo thực nghiệm trong mục này được trích trực tiếp từ `src/av/results.json` và `src/av/results/*.csv` (chạy trên mô phỏng AI20K-AV-SIM với lớp bọc trễ actuator `av_lab/delay.py`, không suy ra cho xe thật).

## 0. Dự đoán so với kết quả (AV)

| TN | Dự đoán (chép từ `results.json`) | Kết quả đo | Đúng / sai | Vì sao |
|---|---|---|---|---|
| C | Mình đoán trên 3 bãi đỗ cá nhân ở tốc độ 1.5 m/s, cả 3/3 bãi đều tìm được đường hợp lệ với độ cong cực đại <= 0.40 1/m và xe bám tới đích không va chạm, vì làm phồng lưới cộng cơ chế hạ dần margin giữ lối đi qua khe 5 ô của tường chắn, còn fillet bán kính 3 m giữ độ cong quanh 0.33 1/m giúp pure pursuit ở 1.5 m/s bám kịp. | Trên 3 bãi đỗ cá nhân ở tốc độ `1,5 m/s`: cả `3/3` bãi tìm được đường `valid = True` (`36,2–38,9 m`), nhưng chỉ **`2/3` bãi thành công** (`reached = True`, không va chạm). Độ cong lớn nhất lần lượt `0,712`, `0,514` và `0,332 1/m` (chỉ 1/3 bãi có `kappa_max ≤ 0,40 1/m`; bãi `3275658791231946861` có `kappa_max = 0,712 1/m` và va chạm tại `t = 14,25 s`). | Sai ở số bãi thành công (`2/3` thay vì `3/3`) và độ cong cực đại | Khi hai đoạn thẳng nối tiếp gần khe chắn hoặc cửa ô đỗ quá ngắn (hoặc cung tròn bán kính `3 m` chạm vật cản), hàm `fillet` buộc phải thu nhỏ bán kính bo cung `r` (hoặc giữ góc nhọn nếu `r < 1 m`), khiến độ cong đo trên dây cung 1 m vượt `0,40 1/m` (lên tới `0,712 1/m`), vượt xa khả năng bẻ lái của xe (`0,219 1/m`) và làm xe va chạm ở bãi `3275658791231946861`. |
| A | Mình đoán ở đường trống trên dải tốc độ 15-30 m/s và trễ 0-0.3 s, Stanley sẽ hỏng trước pure pursuit theo metric completed và CTE rms ở tốc độ cao 23-30 m/s và trễ >= 0.2 s, vì ở v 30 m/s và trễ 0.2 s xe đi được v*tau = 6 m trước khi lệnh lái tác dụng; Stanley đo sai số tại trục trước nên trễ pha dễ thành dao động văng khỏi đường, còn pure pursuit có look-ahead l_d = max(4, 0.5*v) = 15 m lọc trễ tốt hơn. | Trên đường trống (seed tuning đầu tiên): **`stanley` hỏng trước (`off_road`)** ở tốc độ `23 m/s` (`CTE rms = 0,326 m`) và `30 m/s` (`CTE rms = 0,382 m`) ngay từ trễ `τ = 0,2 s`; ở `15 m/s` vẫn hoàn thành tại `0,2 s` rồi hỏng ở `0,3 s`. Trong khi đó `pure_pursuit` hoàn thành ở cả `15 / 23 / 30 m/s` tới tận trễ `τ = 0,2 s` (`CTE rms = 0,015–0,027 m`) và chỉ hỏng `off_road` ở `τ = 0,3 s`. | Đúng hoàn toàn | Cơ chế trễ pha đúng như dự đoán: khi `v · τ` đạt `4,6–6,0 m` (`v = 23–30 m/s`, `τ = 0,2 s`), Stanley phản ứng mạnh theo sai số tức thời ngay trục trước nên lệnh lái trễ pha khuếch đại thành dao động lớn (`jerk_max_settled` vọt lên `449,6–466,6 m/s³`), còn pure pursuit nhìn trước `l_d = 11,5–15,0 m` (lớn gấp ~2,5 lần `v · τ`) nên vẫn giữ pha ổn định tới `τ = 0,2 s`. |
| B | Mình đoán tham số k_lat và k_soft chọn tối ưu trên seed tuning ở trễ 0.1 s sẽ có k_lat nhỏ-vừa và đạt 4/4 hoàn thành với CTE rms <= 0.30 m trên eval ở trễ 0-0.1 s, nhưng ở trễ 0.2-0.3 s tỉ lệ hoàn thành sẽ giảm mạnh hoặc CTE rms tăng vọt do Stanley trễ pha lớn ở 20-23 m/s (v*tau = 4.6-6.9 m) khi đổi làn và tránh xe khác. | `tune` ở trễ `0,1 s` chọn **`k_lat = 2,5`, `k_soft = 1,0`** (`4/4`, `CTE rms` trung vị `0,235 m`). Trên 4 seed eval: trễ `0 s` đạt `4/4` (`CTE rms = 0,236 m`), trễ `0,1 s` đạt `4/4` (`0,235 m`), còn ở trễ `0,2 s` và `0,3 s` đều tụt xuống **`0/4` (`off_road`)** với `CTE rms` trung vị tăng lên `0,346 m` và `0,364 m`. | Đúng kết quả eval ở mọi mức trễ; sai ở dự đoán `k_lat` chọn (`2,5` thay vì nhỏ-vừa) | Ở mức trễ `0,1 s`, cả 9 cặp `(k_lat, k_soft)` đều hoàn thành `4/4`, nên tiêu chí xếp hạng tiếp theo (`CTE rms` trung vị nhỏ nhất) chọn độ lợi lớn nhất `k_lat = 2,5` và `k_soft = 1,0` (`0,235 m` so với `0,249–0,254 m` ở `k_lat = 0,8`). Chính độ lợi lớn này khi mang sang trễ `0,2–0,3 s` làm biên độ dao động trễ pha bùng nổ mạnh hơn (`jerk_max_settled > 260 m/s³`), khiến `4/4` lượt eval đều văng khỏi đường. |

## 1. Động học và đỗ xe (TN C)

- **Bán kính quay tính tay** ở góc lái tối đa `δ_max = 0,55 rad` và trục cơ sở `L = 2,8 m`:
  $$R_{\min} = \frac{L}{\tan(\delta_{\max})} = \frac{2{,}8}{\tan(0{,}55)} \approx \frac{2{,}8}{0{,}6131} \approx \mathbf{4{,}567\text{ m}}$$
  tương ứng độ cong tối đa mà xe đạp thực hiện được là $\kappa_{\max,\text{xe}} = 1 / R_{\min} \approx \mathbf{0{,}219\text{ 1/m}}$.
- **So sánh với bán kính fillet `3 m` và giới hạn `0,40 1/m`:** Cung bo `radius = 3 m` của `plan_parking` có độ cong $\kappa = 1/3 \approx 0{,}333\text{ 1/m}$ — nằm dưới ngưỡng `0,40 1/m` của `check_path`, nhưng **lớn hơn** độ cong tối đa `0,219 1/m` của xe ở `δ_max = 0,55 rad`. Vì vậy ở tốc độ chậm `1,5 m/s`, bộ bám pure pursuit có thể cắt hơi rộng ra ngoài cung `3 m` (nếu xung quanh còn dư khoảng trống) để vẫn tới đích, nhưng nếu góc cua bị co bán kính dưới `3 m` khiến độ cong vọt lên `0,712 1/m` thì xe chắc chắn không quay kịp và va chạm.

| Seed | Hợp lệ (`valid`) | Độ cong lớn nhất (1/m) | Độ dài (m) | Tới đích (`reached` / không va chạm) |
|---|---|---|---|---|
| `3275658791231946861` | Có (`True`) | 0,712 | 36,19 | Không (`reached = False`, va chạm lúc `14,25 s`) |
| `123075986851998786` | Có (`True`) | 0,514 | 36,66 | Có (`True`, 0 va chạm, `24,50 s`, `max_cte = 0,347 m`) |
| `8675083087437002232` | Có (`True`) | 0,332 | 38,89 | Có (`True`, 0 va chạm, `26,00 s`, `max_cte = 0,350 m`) |

**Nhận xét:** Cả `3/3` bãi đỗ đều tìm được đường A* hợp lệ và không va chạm ở bước hình học (`length_m` từ `36,19` đến `38,89 m`), nhưng khi chạy vòng kín ở `1,5 m/s` chỉ có `2/3` bãi thành công (`ok = True`). Riêng seed `3275658791231946861` có độ cong cực đại `0,712 1/m` (gấp 3,25 lần khả năng quay `0,219 1/m` của xe) do một khúc cua sát vật cản không đủ không gian cho `fillet` giữ bán kính `3 m`, dẫn tới va chạm khi bám đường; điều này chứng minh đường A* hợp lệ trên lưới 2D chưa đủ bảo đảm xe phi toàn vẹn (non-holonomic) bám được nếu không tính ràng buộc bán kính quay tối thiểu (như Hybrid A*).

## 2. Trễ actuator (TN A)

Bảng `completed` / `CTE rms` (m) / `jerk_max_settled` (m/s³), đường trống không có xe khác, seed tuning đầu tiên (`4813700154882291626`).

| Luật | Tốc độ (m/s) | τ = 0 s | τ = 0,1 s | τ = 0,2 s | τ = 0,3 s |
|---|---|---|---|---|---|
| pure pursuit | 15 | ok · 0,015 m · 0,94 | ok · 0,015 m · 1,09 | ok · 0,015 m · 1,30 | off_road · 0,371 m · 161,91 |
| pure pursuit | 23 | ok · 0,023 m · 1,14 | ok · 0,023 m · 1,18 | ok · 0,023 m · 1,26 | off_road · 0,443 m · 302,71 |
| pure pursuit | 30 | ok · 0,028 m · 7,53 | ok · 0,027 m · 8,10 | ok · 0,027 m · 8,58 | off_road · 0,491 m · 412,08 |
| Stanley | 15 | ok · 0,056 m · 0,94 | ok · 0,056 m · 1,09 | ok · 0,056 m · 4,95 | off_road · 0,326 m · 145,97 |
| Stanley | 23 | ok · 0,080 m · 1,20 | ok · 0,080 m · 1,26 | off_road · 0,326 m · 449,65 | off_road · 0,325 m · 361,53 |
| Stanley | 30 | ok · 0,094 m · 7,53 | ok · 0,094 m · 8,10 | off_road · 0,382 m · 466,64 | off_road · 0,372 m · 583,89 |

- **Luật hỏng trước:** **`stanley` hỏng trước `pure_pursuit`** theo metric `completed` và `CTE rms`: tại tốc độ `23 m/s` và `30 m/s`, ở trễ `τ = 0,2 s`, `stanley` văng khỏi đường (`off_road`, `CTE rms = 0,326 m` và `0,382 m`, `jerk_max_settled = 449,65` và `466,64 m/s³`), trong khi ở cùng `23 m/s` và `30 m/s`, trễ `τ = 0,2 s`, `pure_pursuit` vẫn hoàn thành (`ok`) với `CTE rms` chỉ `0,023 m` và `0,027 m`. Ở cả `15 / 23 / 30 m/s`, `pure_pursuit` cũng đạt `CTE rms` thấp hơn `stanley` trong toàn bộ vùng ổn định (`0,015–0,028 m` so với `0,056–0,094 m` tại `τ = 0–0,1 s`).
- **Cơ chế:** Quãng xe đi được trong thời gian trễ actuator trước khi lệnh lái có tác dụng là $d_{\text{trễ}} = v \cdot \tau$: ví dụ ở `v = 23 m/s`, `τ = 0,2 s` thì $v \cdot \tau = 4{,}6\text{ m}$ (ở `30 m/s`, `τ = 0,2 s` là $6{,}0\text{ m}$; ở `30 m/s`, `τ = 0,3 s` là $9{,}0\text{ m}$). Khoảng nhìn trước của `pure_pursuit` tăng theo tốc độ $l_d = \max(4;\; 0{,}5 v)$ bằng `7,5 m` (`15 m/s`), `11,5 m` (`23 m/s`) và `15,0 m` (`30 m/s`), lớn hơn `2,5 lần` so với quãng trễ ở `τ = 0,2 s` nên lệnh lái có tác dụng sớm (bù pha tự nhiên) và độ lợi ngang giảm theo $1/l_d^2$, giúp hệ không quá điều chỉnh. Ngược lại, `stanley` đo sai số ngang $e$ và sai số hướng ngay tại **trục trước** (cách trọng tâm chỉ $L/2 = 1{,}4\text{ m}$ — nhỏ hơn nhiều so với $v \cdot \tau = 4{,}6\text{–}6{,}0\text{ m}$), nên lệnh lái tác dụng lên một sai số đã cũ hơn 4–6 m: khi xe đã quay về tâm làn thì lệnh bẻ lái cũ mới tới, đẩy xe vọt quá sang bên kia và tạo dao động phân kỳ (`off_road`).
- **Độ êm:** Cần so bằng `jerk_max_settled` (bỏ 1 s đầu) thay vì `jerk_max` toàn lượt, vì khi có trễ `τ > 0`, `n = round(τ / 0,05)` bước đầu tiên hàng đợi FIFO (`av_lab/delay.py`) chỉ phát lệnh `(0, 0)`, rồi lệnh thật đầu tiên ập tới như một hàm bước nhảy, khiến `jerk_max` ở giây đầu luôn nhảy lên ~`36–40 m/s³` ở mọi luật lái bất kể luật nào êm hơn về sau.

## 3. Controller cao tốc (TN B)

- **Tham số chọn trên 4 seed tuning ở trễ `0,1 s`:** **`k_lat = 2,5`, `k_soft = 1,0`**. Lý do (theo `results/tune.csv`): ở trễ `0,1 s` (`v_set = 23 m/s` mặc định), cả 9 tổ hợp `(k_lat, k_soft)` đều hoàn thành `4/4` (0 lượt hỏng), nên quy tắc chọn theo `CTE rms` trung vị nhỏ nhất đã chọn `(2,5; 1,0)` với `CTE rms` trung vị `0,235 m` (thấp hơn `0,238–0,240 m` ở `k_lat = 1,5` và `0,249–0,254 m` ở `k_lat = 0,8`).
- **Seed eval ở trễ `0 s`** (trung vị trên 4 seed eval, `k_lat = 2,5`, `k_soft = 1,0`, `v_set = 23 m/s`, từ `eval.quality.medians` trong `src/av/results.json`):

| Metric | Đo được | Ngưỡng | Đạt |
|---|---|---|---|
| Hoàn thành | 4/4 | 4/4 | Đạt |
| CTE rms (m) | 0,236 | ≤ 0,30 | Đạt |
| `jerk_max_settled` (m/s³) | 6,204 | ≤ 8,0 | Đạt |
| Gia tốc ngang lớn nhất (m/s²) | 1,152 | ≤ 3,0 | Đạt |
| Thời gian hoàn thành (s) | 55,025 | | |

- **Hiệu năng trên 4 seed eval ở các mức trễ `0,1 / 0,2 / 0,3 s`** (`k_lat = 2,5`, `k_soft = 1,0`, `v_set = 23 m/s`):
  - Trễ `0,1 s`: hoàn thành **`4/4`** (tiến độ TB `1,000`), `CTE rms` trung vị `0,235 m`, `jerk_max_settled` trung vị `6,19 m/s³`, `lat_acc_max` trung vị `1,155 m/s²` — giữ nguyên chất lượng như trễ `0 s`.
  - Trễ `0,2 s`: hoàn thành **`0/4`** (cả 4 lượt `off_road`, tiến độ TB `0,446`), `CTE rms` trung vị tăng lên `0,346 m`, `jerk_max_settled` vọt lên `261,93 m/s³`, `lat_acc_max` lên `65,78 m/s²`.
  - Trễ `0,3 s`: hoàn thành **`0/4`** (cả 4 lượt `off_road`, tiến độ TB `0,405`), `CTE rms` trung vị `0,364 m`, `jerk_max_settled` `263,85 m/s³`, `lat_acc_max` `65,45 m/s²`.
  - **Cơ chế:** `Controller` dùng Stanley để bám quỹ đạo đổi làn bậc 5. Ở `v ≈ 20–23 m/s`, việc tối ưu riêng trên trễ `0,1 s` chọn `k_lat = 2,5` và `k_soft = 1,0` (độ lợi ngang mạnh nhất trong lưới). Khi mang sang trễ `0,2–0,3 s` ($v \cdot \tau = 4{,}6\text{–}6{,}9\text{ m}$), độ lợi lớn kết hợp với sai số đo ngay trục trước và góc đổi làn khiến vòng kín mất dự trữ pha và dao động phân kỳ mạnh dẫn tới `off_road` ở cả `4/4` lượt.

## 4. Giới hạn (AV)

1. **Chỉ là mô phỏng xe đạp động học trong AI20K-AV-SIM và trễ bọc ngoài (`av_lab/delay.py`):** Không có động lực học lốp (góc trượt ngang động học lốp, mất bám mặt đường ướt), không có động lực học hệ treo, và trễ actuator là hàng đợi FIFO hằng số rời rạc bội số `0,05 s` thay vì động lực học cơ cấu chấp hành liên tục; không suy trực tiếp sang xe thật.
2. **TN A chỉ chạy trên một seed đường trống duy nhất (`4813700154882291626`) và không có xe khác:** Các ngưỡng hỏng (`τ = 0,2 s` cho Stanley, `0,3 s` cho pure pursuit) chỉ phản ánh hình học khúc cua của tuyến đường chuẩn này, chưa phản ánh ảnh hưởng của nhiễu cảm biến hay nhiễu loạn gió ngang.
3. **Lưới chỉnh tham số TN B nhỏ (`3 × 3 = 9` cặp trên 4 seed tuning ở một tốc độ `23 m/s`, một mức trễ `0,1 s`):** Không có cơ chế bù trễ (như Smith predictor hay dự đoán trạng thái qua hàng đợi lệnh đã gửi), nên tham số chọn tối ưu ở `0,1 s` không có khả năng tổng quát sang `0,2–0,3 s`.

**Thảo luận diffusion planner (AV):** Một diffusion planner học từ dữ liệu vẫn xuất ra quỹ đạo mong muốn cho tầng controller cấp thấp bám theo, nên **kết quả về ranh giới mất ổn định theo trễ actuator ở TN A không tự biến mất**: chừng nào lệnh lái từ controller tới bánh xe vẫn trễ `0,2–0,3 s` mà controller không có cơ chế dự đoán/bù trễ thì Stanley ở `23–30 m/s` vẫn sẽ dao động `off_road`. Ngược lại, quỹ đạo diffusion có thể mượt hơn hoặc tránh các khúc cua gắt tốt hơn, nhưng trước khi gửi cho xe phải luôn đi qua bộ kiểm tra tính khả thi vật lý (kiểm tra va chạm với dự đoán xe xung quanh, ràng buộc `|κ| ≤ κ_max`, `a_lat ≤ 3 m/s²`, `jerk`) hoặc một bộ lọc an toàn (CBF-QP).

---

# So sánh hai nhánh (Robot vs AV)

So sánh cách sai số bám đường (`CTE rms`) biến thiên theo điều kiện chạy ở hai nhánh cho thấy hai cơ chế vật lý hoàn toàn khác nhau:

- **Ở nhánh Robot (biến thiên theo khoảng nhìn trước `l_d` và bề rộng hành lang `W` ở `v_ref = 0,6 m/s`):** `CTE rms` tăng **liên tục, có kiểm soát** khi tăng `l_d` do hiệu ứng cắt dây cung hình học ở các góc cua. Cụ thể trong TN A với `astar_smooth` ở `v_ref = 0,6 m/s`, `CTE rms` trung vị tăng đều từ `0,032 m` (`l_d = 0,3 m`, `5/5`) → `0,070 m` (`l_d = 0,6 m`, `5/5`) → `0,140 m` (`l_d = 1,0 m`, `3/5` với `2` va chạm khi độ cắt góc vượt biên phồng `0,05 m`). Trong TN B trên tập eval ở `v_ref = 0,6 m/s`, khi hành lang mở rộng từ `W = 0,6 m` lên `W = 1,4 m`, `l_d` chọn tăng từ `0,4 m` lên `1,2 m` kéo `CTE rms` trung vị tăng từ `0,027 m` lên `0,152 m` nhưng robot vẫn an toàn `5/5` vì không gian hành lang cho phép đánh đổi `CTE` lấy quỹ đạo cắt góc ngắn và nhanh hơn (`18,56 s` giảm xuống `18,11 s`).
- **Ở nhánh AV (biến thiên theo trễ actuator `τ` và tốc độ `v`):** `CTE rms` có hành vi dạng **ngưỡng gãy mất ổn định (stability cliff)** chứ không tăng dần tuyến tính. Trong TN A đường trống ở `v = 23 m/s`, `pure_pursuit` giữ `CTE rms` gần như không đổi ở `0,023 m` suốt từ `τ = 0` đến `0,2 s` rồi vọt gấp ~19 lần lên `0,443 m` (`off_road`) tại `τ = 0,3 s`; `stanley` ở `v = 23 m/s` cũng giữ `0,080 m` tại `τ = 0–0,1 s` rồi nhảy vọt lên `0,326 m` (`off_road`, `jerk_max_settled = 449,65 m/s³`) ngay ở `τ = 0,2 s`. Tương tự ở TN B có xe khác (`v_set = 23 m/s`, `k_lat = 2,5`, `k_soft = 1,0`), `CTE rms` trung vị eval gần như phẳng từ `0,236 m` (`τ = 0 s`, `4/4`) sang `0,235 m` (`τ = 0,1 s`, `4/4`), nhưng sụp xuống `0/4` với `CTE rms = 0,346 m` ở `τ = 0,2 s` và `0,364 m` ở `τ = 0,3 s`.
- **Tổng kết cơ chế hai nhánh:** Cùng một tham số khoảng nhìn trước `l_d` của pure pursuit lại tạo ra hai đánh đổi đối lập giữa hai bài toán: trong không gian hẹp vận tốc thấp không trễ của **Robot** (`0,6 m/s`), `l_d` lớn là **nguyên nhân gây tăng `CTE` và va chạm** do cắt góc; còn trên cao tốc vận tốc cao có trễ actuator của **AV** (`15–30 m/s`, `τ = 0,2 s`), `l_d` lớn (`7,5–15 m`) lại đóng vai trò **bộ lọc bù pha giúp giữ ổn định** tốt hơn hẳn Stanley (vốn đo sai số tức thời ngay trục trước).

