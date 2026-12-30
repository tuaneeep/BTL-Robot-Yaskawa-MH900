# Cẩm Nang Siêu Chi Tiết Từ Con Số 0: BTL Robot Yaskawa MH900 (6-DOF)

> Tài liệu này được viết theo kiểu **"một người chưa từng học Robot đọc vào cũng hiểu và làm lại được từ đầu đến cuối"**. Mọi con số, công thức, dòng code và thao tác trên MATLAB đều được giải thích rõ: **lấy ở đâu? tính kiểu gì? nghĩa là gì? bấm chỗ nào để chạy?**

## Bảng phân công nhiệm vụ (Nhóm 8)

| STT | Họ và tên | MSSV | Nhiệm vụ được giao |
| :---: | :--- | :---: | :--- |
| 1 | **Nguyễn Thị Nhàn** | `20232591` | • **Phần 1:** Tìm hiểu tổng quan, ứng dụng, kết cấu cơ khí và thông số kỹ thuật Yaskawa MH900 (`MH900.pdf`).<br>• **Phần 2:** Xây dựng hệ trục & bảng D-H, tính toán Động học thuận (FK), lập trình [calc_FK_MH900.m](calc_FK_MH900.m) và giao diện [MH900_FK_App.m](MH900_FK_App.m). |
| 2 | **Hoàng Mai Trang** | `20232596` | • **Phần 3:** Tính toán ma trận Jacobi hình học $J_H$, phân tích điểm kỳ dị, lập trình [calc_Jacobian_MH900.m](calc_Jacobian_MH900.m) và kiểm thử.<br>• **Phần 5:** Quy hoạch quỹ đạo đa thức bậc 3 trong không gian khớp, lập trình [calc_CubicTraj_MH900.m](calc_CubicTraj_MH900.m), xuất đồ thị và dữ liệu `.mat`. |
| 3 | **Đỗ Hữu Tuấn** *(Nhóm trưởng)* | `20232600` | • **Phần 4:** Giải bài toán Động học đảo vị trí (phương pháp phân ly Pieper), lập trình [calc_IK_MH900.m](calc_IK_MH900.m) và kiểm chứng sai số IK → FK.<br>• **Phần 6:** Xây dựng mô hình URDF & Simscape Multibody, gắn CAD 3D thật Yaskawa MH900, chạy mô phỏng động lực học ngược ([build_Simscape_MH900.m](build_Simscape_MH900.m), [attach_CAD_MH900.m](attach_CAD_MH900.m), [run_MH900_3D.m](run_MH900_3D.m)) và phân tích momen xoắn 6 khớp. |

---

## BƯỚC 0: Làm quen với MATLAB & cách mở thư mục Project

Trước khi chạy bất kỳ file nào của bài tập lớn, bạn phải cho MATLAB biết **tất cả các file code nằm ở đâu**:

1. Mở phần mềm **MATLAB R2023a**.
2. Nhìn vào khung **Command Window** (ô có dấu `>> ` màu trắng ở dưới/giữa màn hình).
3. Copy nguyên dòng dưới đây dán vào sau dấu `>> `, rồi bấm phím **Enter**:
   ```matlab
   cd('C:\Users\ADMIN\Desktop\2026.1\Robot Công nghiệp\Project');
   ```
4. **Kiểm tra thành công:** Nhìn sang cột **Current Folder** bên trái — thấy danh sách các file `calc_FK_MH900.m`, `MH900_FK_App.m`, `run_MH900_3D.m`... hiện ra là **đã vào đúng thư mục**.

> [!TIP]
> Trong MATLAB có **2 cách chạy một file `.m`**, dùng cách nào cũng được:
> * **Cách 1 (gõ lệnh):** Gõ **tên file (không có `.m`)** vào Command Window rồi bấm **Enter**. Ví dụ muốn chạy `MH900_FK_App.m` thì gõ `MH900_FK_App` → Enter.
> * **Cách 2 (bấm nút):** Nhấp đúp mở file `.m` ở cột **Current Folder** bên trái → nhìn lên thanh menu tab **EDITOR** ở trên cùng → bấm nút **Run** (hình tam giác màu xanh lá cây).

---

## PHẦN 1: Tổng quan & Thông số Robot Yaskawa MH900

### 1.1. Robot Yaskawa MH900 trông như thế nào?
Nó là một cánh tay robot công nghiệp cỡ rất lớn gồm **7 khối thân (links)** nối với nhau bằng **6 khớp quay (joints)** — giống như cánh tay người:
* **Base (`link 0`)**: Đế bắt chặt xuống sàn nhà.
* **Khớp 1 — S (Swivel Base)**: Xoay cả thân robot sang trái/phải quanh trục đứng (như quay eo).
* **Khớp 2 — L (Lower Arm)**: Cánh tay dưới ngả ra trước / kéo về sau (như khớp vai).
* **Khớp 3 — U (Upper Arm)**: Cánh tay trên gập lên / duỗi xuống (như khuỷu tay).
* **Khớp 4 — R (Arm Roll)**: Xoay tròn dọc theo cẳng tay (như vặn cẳng tay).
* **Khớp 5 — B (Wrist Bend)**: Gập cổ tay lên/xuống (như gập cổ tay).
* **Khớp 6 — T (Tool Flange)**: Xoay tròn mặt bích ở đầu mút để gắn tay kẹp/công cụ.

> **Điểm cực kỳ quan trọng:** 3 khớp cuối (**R, B, T**) có 3 trục quay **giao nhau tại đúng 1 điểm** gọi là **P-POINT (tâm cổ tay cầu)**. Chính đặc điểm này giúp ta giải được bài toán ngược (Phần 4).

### 1.2. Các thông số lấy ở đâu?
**Tất cả lấy trực tiếp từ file datasheet chính hãng `MH900.pdf` (trang 2):**

| Thông số | Giá trị | Ý nghĩa thực tế |
| :--- | :--- | :--- |
| Tải trọng (`payload`) | `900 kg` | Nhấc tối đa 900 kg ở đầu tay máy |
| Khối lượng bản thân | `10.000 kg` | Nặng 10 tấn |
| Tầm với ngang | `4.683 mm` | Vươn ngang xa nhất ~4.68 m |
| Tầm với đứng | `6.209 mm` | Cao nhất ~6.21 m |
| Độ lặp lại | `±0.5 mm` | Quay đi quay lại 1 điểm sai tối đa nửa milimét |

| Khớp | Ký hiệu | Giới hạn góc quay (°) | Tốc độ max (°/s) | Momen cho phép (Datasheet) |
| :---: | :---: | :---: | :---: | :---: |
| 1 | S | `[-165, +165]` | `45` | `—` (hãng không ghi) |
| 2 | L | `[-60, +100]` | `30` | `—` (hãng không ghi) |
| 3 | U | `[-130, +35]` | `30` | `—` (hãng không ghi) |
| 4 | R | `[-360, +360]` | `36` | `14.700 N·m` |
| 5 | B | `[-120, +120]` | `37` | `14.700 N·m` |
| 6 | T | `[-360, +360]` | `70` | `4.900 N·m` |

---

## PHẦN 2: Động học thuận vị trí (Forward Kinematics — FK)

### 2.1. Bản chất bài toán: Đầu vào – Đầu ra là gì và lấy ở đâu?
* **Câu hỏi của bài toán FK:** *"Nếu tôi ra lệnh cho 6 động cơ quay tới 6 góc cụ thể `q1, q2, q3, q4, q5, q6`, thì **đầu mặt bích của robot đang nằm ở tọa độ `(X, Y, Z)` nào** và **đang chĩa theo hướng nào**?"*
* **Đầu vào:** 6 góc khớp `q_deg = [q1, q2, q3, q4, q5, q6]` (đơn vị: độ).
  * *Lấy ở đâu?* Do **người dùng tự nhập** (ví dụ kéo thanh trượt trên App, hoặc cho sẵn để test như `[0, 0, 0, 0, 0, 0]`).
* **Đầu ra:**
  1. Ma trận $^0T_6$ (kích thước `4×4`).
  2. Tọa độ vị trí `pos = [X; Y; Z]` (đơn vị: `mm`).
  3. 3 góc hướng `rpy_deg = [Roll; Pitch; Yaw]` (đơn vị: độ).

### 2.2. Bảng D-H: Tự lập hay lấy ở đâu? Tính từng con số kiểu gì?
**Trả lời:** Bảng D-H là do **mình tự lập** dựa trên bản vẽ kích thước ở **trang 2 của `MH900.pdf`** và quy tắc **Denavit–Hartenberg chuẩn** (đã học trong slide Chương III).

![Sơ đồ động học và hệ trục D-H Yaskawa MH900](MH900_DH_Diagram.png)

Trên bản vẽ trang 2 `MH900.pdf`, đọc đúng 6 kích thước hình học (mm):
* `d1 = 1300`: Khoảng cách thẳng đứng từ mặt sàn lên tâm khớp 2 (L).
* `a1 = 500`: Khoảng cách nằm ngang từ trục đứng S (khớp 1) ra phía trước tới tâm khớp 2 (L).
* `a2 = 1700`: Chiều dài thanh cánh tay dưới (từ khớp 2 L lên khớp 3 U).
* `a3 = 350`: Khoảng cách lệch đứng từ tâm khớp 3 (U) lên đường tâm cẳng tay (trục khớp 4 R).
* `d4 = 2480`: Chiều dài cẳng tay từ mặt phẳng vai (trục khớp 3) đến **P-POINT** (tâm cổ tay cầu, giao điểm J4-J5-J6).
* `d6 = 440`: Khoảng cách từ **P-POINT** ra đến mặt ngoài mặt bích gắn công cụ (End-Effector).

**Ý nghĩa 4 cột trong bảng D-H (quy tắc chuyển từ hệ trục `{i-1}` sang hệ trục `{i}`):**
1. **`θ_i` (theta)**: Góc **quay quanh trục `Z_{i-1}`** để trục `X_{i-1}` song song `X_i`. *(Với khớp quay, đây là biến góc khớp!)*
2. **`d_i`**: Khoảng cách **dịch dọc trục `Z_{i-1}`** từ gốc `O_{i-1}` đến đường `X_i`.
3. **`a_i`**: Khoảng cách **dịch dọc trục `X_i`** từ đường `Z_{i-1}` đến gốc `O_i` (luôn $\ge 0$).
4. **`α_i` (alpha)**: Góc **quay quanh trục `X_i`** để trục `Z_{i-1}` trùng hướng `Z_i`.

**Giải thích từng dòng bảng D-H của Yaskawa MH900:**

| Khâu $i$ | $\theta_i$ | $d_i$ (mm) | $a_i$ (mm) | $\alpha_i$ (rad) | Giải thích tại sao ra số này? |
| :---: | :---: | :---: | :---: | :---: | :--- |
| **1** | `q1` | `1300` | `500` | `-pi/2` (-90°) | Quay đế góc `q1` quanh `Z0` (thẳng đứng). Đi **lên** dọc `Z0` `1300 mm` (`d1`), đi **ra trước** dọc `X1` `500 mm` (`a1`). Trục quay tiếp theo `Z1` nằm ngang (vuông góc `Z0`) nên vặn `-90°` quanh `X1`. |
| **2** | `q2 - pi/2` | `0` | `1700` | `0` | Ở tư thế chuẩn Zero (`q2 = 0°`), cánh tay dưới `1700 mm` dựng **thẳng đứng hướng lên** (lệch `-90°` so với `X1` nằm ngang) nên phải trừ `pi/2`. Hai trục `Z1` và `Z2` song song nên `α2 = 0`, không lệch ngang nên `d2 = 0`. |
| **3** | `q3` | `0` | `350` | `-pi/2` (-90°) | Từ khớp 3 (U) nhô lên `350 mm` (`a3`) tới đường tâm cẳng tay (trục 4 R). Trục `Z3` (dọc cẳng tay) vuông góc `Z2` nên vặn `-90°`. |
| **4** | `q4` | `2480` | `0` | `+pi/2` (+90°) | Đi dọc cẳng tay `Z3` đúng `2480 mm` (`d4`) tới **P-POINT** (tâm cổ tay). Hai trục `Z3` (R) và `Z4` (B) cắt nhau vuông góc nên `a4 = 0`, vặn `+90°`. |
| **5** | `q5` | `0` | `0` | `-pi/2` (-90°) | Tâm khớp 5 và khớp 6 **trùng nhau tại P-POINT** nên `d5 = 0, a5 = 0`. Trục `Z4` (B) và `Z5` (T) vuông góc nên vặn `-90°`. |
| **6** | `q6` | `440` | `0` | `0` | Từ **P-POINT** đi thẳng dọc trục `Z5` đúng `440 mm` (`d6`) ra mặt bích công cụ. |

### 2.3. Công thức chuyển đổi `A_i` đã chuẩn chưa? Và `T06`, `R`, `p` là gì?
**Đã chuẩn 100% theo giáo trình Robot công nghiệp (D-H chuẩn):**

$$A_i = \text{Rot}(Z, \theta_i)\,\text{Trans}(Z, d_i)\,\text{Trans}(X, a_i)\,\text{Rot}(X, \alpha_i) = \begin{bmatrix} \cos\theta_i & -\sin\theta_i\cos\alpha_i & \sin\theta_i\sin\alpha_i & a_i\cos\theta_i \\ \sin\theta_i & \cos\theta_i\cos\alpha_i & -\cos\theta_i\sin\alpha_i & a_i\sin\theta_i \\ 0 & \sin\alpha_i & \cos\alpha_i & d_i \\ 0 & 0 & 0 & 1 \end{bmatrix}$$

*(Đã đối chiếu khớp từng dấu với slide Chương III trang 55.)*

**Nhân 6 ma trận lại với nhau:**
$$^0T_6 = A_1 \cdot A_2 \cdot A_3 \cdot A_4 \cdot A_5 \cdot A_6 = \left[\begin{array}{ccc|c} n_x & o_x & a_x & p_x \\ n_y & o_y & a_y & p_y \\ n_z & o_z & a_z & p_z \\ \hline 0 & 0 & 0 & 1 \end{array}\right] = \begin{bmatrix} R & p \\ 0_{1\times 3} & 1 \end{bmatrix}$$

* **`^0T_6` là gì?** Đọc là *"ma trận biến đổi thuần nhất từ hệ trục gốc `{0}` (dưới sàn) đến hệ trục `{6}` (trên mặt bích robot)"*. Nó gói gọn cả **hướng** và **vị trí** của đầu robot trong 1 bảng `4×4`.
* **`R` (3×3 góc trên bên trái) là gì?** Là **ma trận quay (Rotation Matrix)** cho biết **đầu robot đang chĩa hướng nào**:
  * Cột 1 `[nx; ny; nz]` = hướng của trục `X6`.
  * Cột 2 `[ox; oy; oz]` = hướng của trục `Y6`.
  * Cột 3 `[ax; ay; az]` = hướng của trục `Z6` (**mũi mặt bích chĩa đi đâu**).
* **`p` (3×1 góc trên bên phải) là gì?** Là **tọa độ `(X, Y, Z)`** của tâm mặt bích robot tính từ gốc `O0` dưới sàn (đơn vị `mm`).
* **Hàng cuối `[0 0 0 1]`:** Hàng chuẩn để có thể nhân các ma trận `4×4` liên tiếp nhau.
* **`Roll, Pitch, Yaw` là gì?** Là 3 góc quay dễ đọc của con người được đổi ra từ ma trận `R` (theo thứ tự Euler Z-Y-X):
  * `Roll` (nghiêng trái/phải quanh X) | `Pitch` (ngẩng/cúi quanh Y) | `Yaw` (quay trái/phải quanh Z).

**Tự nhẩm kiểm tra tại tư thế Zero `[0, 0, 0, 0, 0, 0]`:**
* Robot đứng thẳng, cánh tay dưới cao `1300 + 1700 = 3000 mm`, vai nhô lên `350 mm` → tổng độ cao **`Z = 3350 mm`**.
* Vươn ngang ra trước `a1 = 500` + cẳng tay `d4 = 2480` + cổ tay `d6 = 440` → tổng **`X = 3420 mm`**, không lệch trái phải → **`Y = 0 mm`**.
* Chạy hàm trên MATLAB cũng ra đúng `[3420, 0, 3350]`!

### 2.4. Code hoạt động ra sao & Cách mở App 3D (từng bước)

#### Nội dung file `calc_FK_MH900.m`
1. `q = deg2rad(q_deg);` — Đổi 6 góc từ độ sang radian (vì hàm `sin`, `cos` trong MATLAB tính theo radian).
2. Khai báo 6 hằng số `d1, a1, a2, a3, d4, d6` và lập ma trận `DH` (6 hàng × 4 cột).
3. Khởi tạo `T_curr = eye(4);` (ma trận đơn vị `4×4`).
4. Vòng lặp `for i = 1:6`: tính `Ti` theo đúng công thức D-H → nhân dồn `T_curr = T_curr * Ti;` → lưu vào `T_all{i}` (để Phần 3 lấy lại các ma trận trung gian `T01..T05`).
5. Xuất `pos = T06(1:3, 4);` và đổi `R = T06(1:3, 1:3)` sang 3 góc `rpy_deg`.

#### Nội dung file `MH900_FK_App.m`
Là **giao diện đồ họa (GUI)** được viết bằng code:
* Tạo cửa sổ `uifigure` chia 2 bên:
  * **Bên trái:** 6 cặp thanh trượt (`uislider`) + ô gõ số (`uispinner`) có sẵn giới hạn góc đúng datasheet, nút **Reset về Zero**, bảng `tblT06` hiện ma trận `4×4`, bảng `tblPose` hiện `X, Y, Z, Roll, Pitch, Yaw`.
  * **Bên phải:** Khung đồ thị 3D `uiaxes` vẽ các đoạn thẳng nối qua 7 điểm khớp `P0 → P1 → P2 → P3 → P3_off → P4 → P6` kèm 3 mũi tên X (đỏ), Y (lục), Z (lam) ở đầu robot.
* Mỗi khi bạn **kéo thanh trượt** hoặc **gõ số**, hàm `syncAndUpdate` tự gọi `calc_FK_MH900(q_deg)` và cập nhật lại bảng số + hình 3D ngay lập tức.

#### Cách mở App giao diện 3D (làm đúng 3 bước)
1. Đảm bảo đã chạy lệnh `cd(...)` ở **Bước 0**.
2. Trong khung **Command Window** (sau dấu `>> `), **gõ đúng 1 chữ này** (không có `.m`, không có ngoặc):
   ```matlab
   MH900_FK_App
   ```
   rồi bấm **Enter**.
   *(Hoặc nhấp đúp file `MH900_FK_App.m` bên trái rồi bấm nút **Run** tam giác xanh ở trên.)*
3. Một cửa sổ mới tên **Yaskawa MH900 - Dong hoc thuan (Nhom 8)** sẽ bật lên → bạn kéo thử thanh trượt các khớp để kiểm tra robot quay 3D và chụp ảnh dán vào báo cáo!

#### Cách gọi riêng hàm `calc_FK_MH900` để xem kết quả bằng số
```matlab
[T06, T_all, pos, rpy] = calc_FK_MH900([30, -20, -45, 15, 40, -60]);
disp('Ma tran 0T6:'); disp(round(T06, 4));
disp('Toa do [X Y Z] mm:'); disp(pos');
disp('Goc [Roll Pitch Yaw] do:'); disp(rpy');
```

---

## PHẦN 3: Ma trận Jacobi hình học $J_H$

### 3.1. Bản chất bài toán: Đầu vào – Đầu ra
* **Câu hỏi của bài toán Jacobi:** *"Nếu 6 động cơ đang quay với tốc độ `q_dot = [dq1..dq6]` (độ/s), thì **đầu mặt bích robot đang lao đi với vận tốc dài `(vx, vy, vz)` bao nhiêu mm/s và xoay với vận tốc góc `(wx, wy, wz)` bao nhiêu rad/s**?"*
* **Đầu vào:** 6 góc khớp hiện tại `q_deg` + (tùy chọn) 6 vận tốc khớp `q_dot_deg`.
* **Đầu ra:** Ma trận `JH` kích thước **`6×6`**, định thức `det_J`, và vector vận tốc đầu công cụ `v_end = [vx; vy; vz; wx; wy; wz]`.

### 3.2. Cách tính từng cột của `JH`
Vì cả 6 khớp của MH900 đều là **khớp quay**, cột thứ $i$ (từ 1 đến 6) có công thức cố định:

$$J_{H(:,i)} = \begin{bmatrix} z_{i-1} \times (p_6 - p_{i-1}) \\ z_{i-1} \end{bmatrix}$$

* Hiểu nôm na như môn Vật lý lớp 10 (`v = ω × r`):
  * **`z_{i-1}`** là hướng trục quay của khớp `i` (lấy từ **cột 3** của `T0_{i-1}`; riêng khớp 1 là `[0; 0; 1]`).
  * **`p_{i-1}`** là tọa độ tâm khớp `i` (lấy từ **cột 4** của `T0_{i-1}`; riêng khớp 1 là `[0; 0; 0]`).
  * **`p6 - p_{i-1}`** là cánh tay đòn `r` từ khớp `i` đến đầu robot `p6`.
  * Tích có hướng `z × r` chính là **vận tốc dài** mà khớp `i` gây ra cho đầu robot (3 hàng trên).
  * Chính vector `z` là **vận tốc góc** mà khớp `i` đóng góp cho đầu robot (3 hàng dưới).

### 3.3. Điểm kỳ dị (`det(JH) = 0`) nghĩa là gì?
Là những tư thế mà **2 hoặc nhiều trục quay trùng nhau / nằm trên cùng 1 mặt phẳng** khiến robot bị **"khóa" mất 1 hướng chuyển động**.
* Ví dụ ngay tại tư thế Zero (`q5 = 0°`), trục khớp 4 (R) và trục khớp 6 (T) **thẳng hàng nhau** → quay khớp 4 sang trái hay khớp 6 sang trái đều cho cùng 1 kiểu chuyển động → **`det(JH) ≈ 0`**!

### 3.4. Giải thích code & cách chạy
* **`calc_Jacobian_MH900.m`**:
  1. Gọi lại `calc_FK_MH900(q_deg)` để lấy `T06` và `T_all`.
  2. Lưu `z(:,1) = [0;0;1]`, `p(:,1) = [0;0;0]`, rồi lấy `z(:,2..6)` và `p(:,2..6)` từ `T_all{1..5}`.
  3. Vòng lặp `for i = 1:6`: điền `cross(z(:,i), p6 - p(:,i))` vào hàng `1:3`, điền `z(:,i)` vào hàng `4:6`.
  4. Tính `det_J = det(JH);` và `v_end = JH * deg2rad(q_dot_deg(:));`.
* **Cách chạy:** Gõ vào Command Window rồi Enter:
  ```matlab
  run('test_Part3_Jacobian.m');
  ```
  Bạn sẽ thấy ngay `det(JH)` tại Zero bằng `~0` (kỳ dị) và `det(JH)` + `vx, vy, vz, wx, wy, wz` tại cấu hình làm việc `[30, -20, -45, 15, 40, -60]`.

---

## PHẦN 4: Động học đảo vị trí (Inverse Kinematics — IK)

### 4.1. Bản chất bài toán
* Ngược hoàn toàn với Phần 2!
* **Đầu vào:** Ma trận tư thế đích `T06_target` (`4×4`) — *"Tôi muốn đầu robot nằm ở đây và chĩa hướng này"*.
* **Đầu ra:** Các bộ góc khớp `[q1, q2, q3, q4, q5, q6]` giúp robot với tới đúng tư thế đó **mà không vượt giới hạn góc của máy**.
* *Lấy `T06_target` ở đâu để test?* Trong `test_Part4_IK.m`, ta chọn trước `q_input = [35, -25, -40, 50, 60, -80]`, cho chạy FK để tạo ra `T06_target`, rồi đưa vào IK giải ngược lại xem có tìm lại đúng bộ góc đó (và các tư thế khác cùng chạm 1 điểm) không!

### 4.2. Giải thích phương pháp phân ly Pieper (tại sao có tối đa 8 nghiệm?)
Robot 6 khớp rất khó giải một lúc 6 ẩn, nhưng nhờ 3 trục cổ tay (J4, J5, J6) cắt nhau tại **P-POINT**, ta **chẻ đôi thành 2 bài toán nhỏ**:

1. **Bước 1 — Lùi lại tìm tâm cổ tay `pw` (P-POINT):**
   Vì mặt bích cách P-POINT đúng `d6 = 440 mm` dọc theo trục `Z6` (chính là cột 3 của `R`):
   $$p_w = p_6 - d_6 \cdot R(:, 3)$$
   *Từ đây `pw` chỉ phụ thuộc vào **3 khớp đầu `q1, q2, q3`**!*

2. **Bước 2 — Giải `q1, q2, q3` (cho ra tối đa `2 × 2 = 4` nghiệm):**
   * **`q1` có 2 nhánh:** Quay mặt robot thẳng về phía điểm `pw`, hoặc quay lưng `180°` ngược lại rồi gập tay ra sau → `2` giá trị `q1`.
   * **`q3` có 2 nhánh:** Đưa khuỷu tay **gập lên trên** hoặc **chúc xuống dưới** (như khuỷu tay người gập được 2 kiểu) → `2` giá trị `q3`.
   * Với mỗi cặp `(q1, q3)`, công thức lượng giác tính ra **1 giá trị `q2` duy nhất**.
   * → Tổng cộng **4 bộ `(q1, q2, q3)`** cho vị trí. (Nếu `|D| > 1` nghĩa là điểm đích nằm **xa hơn tầm với** của robot → bỏ qua.)

3. **Bước 3 — Giải `q4, q5, q6` (mỗi vị trí có thêm `2` nghiệm lật cổ tay):**
   * Biết `q1, q2, q3` thì tính được ma trận xoay của 3 khâu đầu `R03`.
   * Suy ra phần xoay còn lại do cổ tay đảm nhận: `R36 = R03' * R`.
   * Từ `R36` rút ra 2 nhánh lật cổ tay (`sin(q5) > 0` và `sin(q5) < 0`) → `4 × 2 = 8` bộ nghiệm hình học.
   * **Trường hợp đặc biệt (kỳ dị cổ tay `sin(q5) = 0`):** Khớp 4 và 6 trùng nhau nên ta tự chọn `q4 = 0`, rồi tính `q6` bằng `atan2(r21, r11)` (nếu `q5 = 0`) hoặc `atan2(r21, -r11)` (nếu `q5 = pi`).

4. **Bước 4 — Chuẩn hóa & Lọc giới hạn:**
   Đổi góc về `[-180°, 180°]`, rồi lọc bỏ những nghiệm vượt quá bảng giới hạn góc trong datasheet MH900 (`[-165..165]`, `[-60..100]`, `[-130..35]`, ...).

### 4.3. Cách chạy & kiểm chứng
Gõ vào Command Window rồi Enter:
```matlab
run('test_Part4_IK.m');
```
Kết quả in ra tất cả các bộ nghiệm hợp lệ và **tự thay ngược lại vào FK** để đo sai số:
* **Sai số vị trí:** cỡ `1e-12 mm` (bằng 0 về mặt kỹ thuật!).
* **Sai số hướng:** cỡ `1e-15`.

---

## PHẦN 5: Thiết kế quỹ đạo đa thức bậc 3

### 5.1. Tại sao lại dùng đa thức bậc 3?
Ta muốn khớp $i$ đi mượt từ góc đầu `q0` đến góc cuối `qf` trong thời gian `tf = 5 giây`, **xuất phát êm (vận tốc đầu = 0) và dừng êm (vận tốc cuối = 0)**:
* Có **4 điều kiện** cần thỏa mãn: `q(0) = q0`, `q(tf) = qf`, `qd(0) = 0`, `qd(tf) = 0`.
* Để giải được đúng 4 ẩn số `a0, a1, a2, a3` → ta chọn **đa thức bậc 3** (`4` hệ số):
  $$q(t) = a_0 + a_1 t + a_2 t^2 + a_3 t^3$$
  Đạo hàm 1 lần ra vận tốc (đường cong **Parabol**): $\dot{q}(t) = a_1 + 2a_2 t + 3a_3 t^2$.
  Đạo hàm 2 lần ra gia tốc (đường **thẳng**): $\ddot{q}(t) = 2a_2 + 6a_3 t$.
* Thay 4 điều kiện biên vào giải ra ngay:
  $$a_0 = q_0, \quad a_1 = 0, \quad a_2 = \frac{3(q_f - q_0)}{t_f^2}, \quad a_3 = -\frac{2(q_f - q_0)}{t_f^3}$$

### 5.2. Cách code `calc_CubicTraj_MH900.m` & `test_Part5_Trajectory.m` hoạt động
1. Chọn 2 tư thế làm việc trong vùng hoạt động:
   * Điểm A (gắp phôi): `qA_ref = [-30, 35, -55, 0, -70, 30]` → chạy FK lấy `TA`.
   * Điểm B (thả phôi): `qB_ref = [40, 25, -45, 20, -60, -45]` → chạy FK lấy `TB`.
2. Gọi `calc_IK_MH900` tìm nghiệm tại A (`q0_deg`) và chọn nghiệm tại B (`qf_deg`) có **tổng góc dịch chuyển nhỏ nhất** (để robot quay ít nhất, đỡ tốn năng lượng).
3. Chạy `calc_CubicTraj_MH900(q0_deg, qf_deg, 5.0, 0.01)` → chia `5.0 giây` thành từng bước `0.01 giây` → có **501 điểm thời gian** (`0, 0.01, 0.02, ..., 5.00`).
4. Kiểm tra tốc độ lớn nhất từng khớp `v_max` (`[21.0, 3.0, 3.0, 6.0, 3.0, 22.5]` °/s) so với giới hạn hãng (`[45, 30, 30, 36, 37, 70]` °/s) → **tất cả đều ĐẠT!**
5. Vẽ 2 cửa sổ đồ thị:
   * Hình 1: 3 biểu đồ `q(t)` (góc), `qd(t)` (vận tốc hình parabol), `qdd(t)` (gia tốc đường thẳng).
   * Hình 2: Đường cong 3D mà đầu công cụ vẽ ra khi đi từ A (chấm xanh) tới B (chấm đỏ).
6. **Chuyển dữ liệu sang radian** (vì Simscape dùng radian!) và lưu vào file **`MH900_Trajectory_Simscape.mat`** gồm 4 biến: `time_vec` (`501×1`), `q_rad` (`501×6`), `qd_rad` (`501×6`), `qdd_rad` (`501×6`).

### 5.3. Cách chạy Phần 5
```matlab
run('test_Part5_Trajectory.m');
```

---

## PHẦN 6: Động lực học ngược trên Simscape Multibody

### 6.1. Bản chất bài toán
* **Khác gì Phần 2–5?** Phần 2–5 chỉ xét hình học và chuyển động (không quan tâm nặng bao nhiêu kg). **Phần 6 xét cả khối lượng (10.000 kg), trọng lực (`9.81 m/s²`), và quán tính quay!**
* **Động lực học ngược (Inverse Dynamics):** Đưa quỹ đạo mong muốn `q(t)` (lấy từ file `.mat` ở Phần 5) vào 6 khớp của mô hình 3D → Simscape tự tính ra **cần cấp bao nhiêu momen xoắn `tau` (N·m) cho mỗi động cơ** để cánh tay đi đúng quỹ đạo đó.

### 6.2. Các file của Phần 6 & vai trò từng file
1. **`MH900_Group8.urdf`** *(file mô tả robot dạng văn bản XML)*:
   * Khai báo 7 khâu (`base_link` + `link1..link6`) với khối lượng phân bổ: `2500 + 2200 + 2300 + 1200 + 1300 + 350 + 150 = 10.000 kg`.
   * Khai báo đúng vị trí và trục quay 6 khớp (`J1` trục Z, `J2` trục Y, `J3` trục Y, `J4` trục X, `J5` trục Y, `J6` trục X).
2. **`build_Simscape_MH900.m`** *(file dựng mô hình vật lý từ con số 0)*:
   * Nạp `MH900_Trajectory_Simscape.mat`.
   * Dùng lệnh `smimport('MH900_Group8.urdf', 'ModelName', 'MH900_Dynamics')` để sinh ra sơ đồ Simulink `MH900_Dynamics.slx`.
   * Chuyển cả 6 khối `Revolute Joint` (`joint1..joint6`) sang chế độ **Inverse Dynamics**:
     * `TorqueActuationMode = 'ComputedTorque'` (*Torque tự động tính*)
     * `MotionActuationMode = 'InputMotion'` (*Góc quay đưa từ ngoài vào*)
     * `SenseTorqueForce = 'on'` (*Bật cổng đo momen xoắn `t`*)
   * Tự động nối dây:
     * **Đầu vào:** 6 khối `From Workspace` (`q1_in`..`q6_in`) → `Simulink-PS Converter` (lọc bậc 2 để tự tính đạo hàm $\dot{q}, \ddot{q}$) → cổng `q` của 6 khớp.
     * **Đầu ra:** cổng `t` của 6 khớp → `PS-Simulink Converter` (đơn vị `N*m`) → `Mux` (gom 6 đường thành 1) → `Scope` & `To Workspace` (lưu ra biến `tau_sim` kích thước `501×6`).
   * Chạy mô phỏng `5.0 giây`, in bảng đánh giá `|tau|_max`, lưu ảnh đồ thị **`MH900_Torque_Part6.png`** và file số liệu **`MH900_Dynamics_Results.mat`**.
3. **`attach_CAD_MH900.m`** *(file gắn vỏ 3D CAD thật)*:
   * Trong file `MH900_Dynamics.slx`, mỗi khâu ban đầu hiển thị là khối trụ/hộp đơn giản.
   * Script này **giữ nguyên 100% khối lượng/quán tính (`Inertia`)**, chỉ thay phần hình hiển thị bằng **6/7 file CAD STEP thật** tách từ `MH900 ROBOT.stp` (đặt `Mass = 0` để không bị cộng trùng khối lượng!) và nối thêm cẳng tay xanh dài `2.50 m` cho `link3` (vì phần vỏ cong gốc của `U-axis` trong file STEP có lỗi mặt B-Rep làm crash MATLAB).
4. **`run_MH900_3D.m`** *(file bấm chạy nhanh nhất hàng ngày)*:
   * Tự nạp `MH900_Trajectory_Simscape.mat`, tạo 6 biến `q1_in..q6_in` trong Workspace, mở `MH900_Dynamics.slx`, bật **Mechanics Explorer 3D**, chạy mô phỏng `5.0 s`, rồi mở kèm ảnh đồ thị momen xoắn.

### 6.3. Cách chạy Phần 6 trên MATLAB
* **Nếu chỉ muốn mở xem robot 3D chạy & lấy ảnh báo cáo (khuyên dùng):**
  ```matlab
  run('run_MH900_3D.m');
  ```
  Trong cửa sổ **Mechanics Explorer** hiện ra:
  * Bấm nút **Play** (tam giác xanh ở góc dưới trái) để xem robot chạy mượt từ điểm A tới B.
  * Giữ chuột trái/giữa để xoay góc nhìn 3D, lăn chuột để phóng to/thu nhỏ → chụp ảnh dán vào báo cáo.

* **Nếu muốn chạy lại hoàn toàn từ con số 0 (rebuild toàn bộ):**
  ```matlab
  run('build_Simscape_MH900.m');   % Bước A: Dựng từ URDF + tính tau_sim + lưu ảnh PNG
  run('attach_CAD_MH900.m');       % Bước B: Gắn vỏ CAD 3D thật của Yaskawa MH900
  run('run_MH900_3D.m');           % Bước C: Mở cửa sổ 3D chạy mô phỏng
  ```

### 6.4. Cách đọc bảng kết quả momen xoắn (khi cô hỏi!)

| Khớp | $\|\tau\|_{\max}$ (N·m) | Giải thích bằng ngôn ngữ dễ hiểu |
| :---: | :---: | :--- |
| **J1 (S)** | `5,620.87` | Khớp 1 xoay quanh trục thẳng đứng (giống xoay ghế văn phòng) nên **trọng lực không kéo nó xuống**. Momen chỉ tốn để **tăng tốc và phanh** nên đồ thị có dạng đường thẳng giảm dần giống gia tốc $\ddot{q}_1(t)$. |
| **J2 (L)** | `63,753.15` | **Lớn nhất** vì phải gánh toàn bộ hơn 5 tấn của các khâu 2–6 vươn xa ra phía trước (cánh tay đòn lớn). Ngoài đời thật, hãng Yaskawa gắn thêm **cơ cấu thanh song song + xi-lanh cân bằng lò xo** để đỡ phụ cho động cơ khớp L. |
| **J3 (U)** | `24,162.88` | Lớn thứ hai vì phải đỡ trọng lượng cẳng tay `link4` (`1300 kg`) và cổ tay (`500 kg`). |
| **J4 (R)** | `77.57` | Rất nhỏ (chưa tới `1%` giới hạn `14,700 N·m`) vì mô phỏng đang xét **không tải**. |
| **J5 (B)** | `54.54` | Rất nhỏ (so với giới hạn `14,700 N·m`). |
| **J6 (T)** | `0.04` | Gần như bằng 0 (so với giới hạn `4,900 N·m`) vì mặt bích trống chưa gắn phôi/công cụ. |

---

## TÓM TẮT 1 PHÚT: Muốn chạy phần nào gõ đúng lệnh đó!

```matlab
% Luôn chạy dòng này đầu tiên khi mới mở MATLAB:
cd('C:\Users\ADMIN\Desktop\2026.1\Robot Công nghiệp\Project');

% Phần 2: Mở App giao diện kéo thanh trượt 3D
MH900_FK_App

% Phần 3: Kiểm thử ma trận Jacobi & điểm kỳ dị
run('test_Part3_Jacobian.m');

% Phần 4: Kiểm thử Động học đảo & đo sai số IK -> FK
run('test_Part4_IK.m');

% Phần 5: Vẽ đồ thị quỹ đạo bậc 3 & xuất file .mat
run('test_Part5_Trajectory.m');

% Phần 6: Mở robot Yaskawa MH900 3D trong Mechanics Explorer & chạy mô phỏng
run('run_MH900_3D.m');
```
