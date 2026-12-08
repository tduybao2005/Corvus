# Cánh tay robot cờ vua 3 bậc tự do

Mọi chi tiết đều dựng bằng code: build123d cho CAD, FreeCAD + CalculiX cho FEA, Blender cho ảnh render. Thông số nằm trong
`robotarm/params.py` và `robotarm/specs.py`. Đổi một con số rồi xuất lại là STL, BOM và báo cáo đổi theo.

![Cánh tay ở tư thế nghỉ](arm/img/iso.png)

| Nhìn ngang (mặt phẳng tay) | Nhìn từ trên (+y hướng vào bàn cờ) |
|---|---|
| ![Nhìn ngang](arm/img/side.png) | ![Nhìn từ trên](arm/img/top.png) |

![Vươn tới ô h8 để gắp](arm/img/reach_iso.png)

## 1. Tổng quan

**Kiểu tay.** Palletizing 3 bậc tự do, tức là cả 3 động cơ bước nằm thấp và truyền lên khớp bằng đai GT2:

- **Khớp 1 (yaw)** xoay quanh trục đứng. Puly GT2 30T trên motor đế kéo vành 240T liền với mâm xoay, tỉ số 8.
- **Khớp 2 (vai, α)** và **khớp 3 (khuỷu, β)** quay quanh trục nằm ngang. Mỗi khớp có puly 20T trên motor kéo puly 230T,
  tỉ số 11,5.
  - Motor vai bắt vào tháp trái, motor khuỷu bắt vào tháp phải.
  - Khuỷu được kéo qua tay quay và thanh nối, nên cả hai motor tay đều đứng yên trên mâm xoay.
- **Hai hình bình hành** giữ cổ tay luôn thẳng đứng. Gripper vì thế không cần khớp xoay cổ tay.
- **Gripper:** servo MG90S quay bánh răng 20 răng, đẩy hai thanh răng đối nhau. Hàm kẹp trượt trên 2 thanh thép Ø4.

**Linh kiện chính:**

| Linh kiện | Số lượng |
|---|---|
| Động cơ bước Vexta **CO81H-9212P**, 0,9°/bước | 3 |
| Servo **MG90S** | 1 |
| Vòng bi **6010-2RS** cho mâm xoay | 2 |
| Vòng bi 608ZZ cho các khớp | 13 |
| Vòng bi 625ZZ trong đầu thanh nối | 6 |
| Công tắc hành trình KW11-3Z | 3 |

**Điều khiển** (thuộc plan sau):
- 3 driver **TB6600** + ESP32.
- Encoder **AS5600** gắn ở đuôi trục mỗi motor để phát hiện mất bước. Xem mục 9.

**Vật liệu.** Chính là **ASA**, và mọi ngưỡng cũng đạt với **PETG** (mục 8). Đệm ngón kẹp in TPU. Đầu thanh nối in PETG.

**Quy đổi bước.** Driver chạy 16 vi bước, motor 400 bước đủ mỗi vòng:

| Khớp | Vi bước cho 1° khớp | Vi bước cho 90° |
|---|---|---|
| Yaw | 142,2 | 12800 |
| Vai, khuỷu | 204,4 | — |

## 2. Hệ tọa độ, kích thước chính, tấm ván đế

**Hệ tọa độ:**
- Gốc nằm trên trục xoay đế, ở cao độ mặt chơi của bàn cờ (z = 0).
- +y hướng vào bàn cờ, +x là bên phải robot, z hướng lên.
- Đáy đế đặt trên tấm ván ở z = −15 (bằng độ dày bàn cờ).

**Kích thước cánh tay:**

| Thông số | Giá trị (mm) |
|---|---|
| Khâu trên L2 | 320 |
| Khâu dưới L3 | 320 |
| Độ cao trục vai | 240 |
| Độ lệch TCP so với cổ tay | 40 về phía trước, 140 xuống dưới |
| Tay quay khuỷu | 60 |
| Cần giữ thăng bằng | 45 |

**Giới hạn khớp:**
- yaw ±100°
- α 3…127°
- β −105…20°
- γ = 180 − α + β, giới hạn 27…160°

Các giới hạn này hẹp hơn bản thiết kế đầu, vì ngoài khoảng đó thanh nối chạm bạc lót vòng bi. Mọi ô cờ và chỗ để quân
vẫn với tới được, và các khớp còn cách giới hạn ≥ 5°.

**Tư thế nghỉ (park):** TCP tại (0, 180, 260), tức là ngay trước mép bàn cờ, không che camera.

**Độ cao TCP khi chạy:**

| Mức | z (mm) |
|---|---|
| Gắp | 30 |
| Di chuyển | 140 (vua cao 95 + chừa 15 + 30) |
| Kiểm tra tầm với | 220 |

**Vùng cấm cho phần mềm điều khiển.** Bộ lập quỹ đạo (firmware/mô phỏng ở plan sau) phải luôn giữ **TCP z ≥ 30 mm**.
- Dưới mức đó, ở một số tư thế cổ tay có thể đụng mâm xoay hoặc đế.
- Phép kiểm va chạm chỉ đảm bảo cánh tay không tự va vào chính nó trong toàn bộ dải khớp. Va chạm với mâm xoay hoặc đế
  thì chỉ được kiểm khi TCP ở cao độ ≥ 30 mm.

### Tấm ván đế (ván ép 18 mm)

Robot và bàn cờ bắt chung lên một tấm ván, nên không xê dịch với nhau. Kích thước lấy từ `baseplate_size`:

| Ô cờ | Rộng theo x | Sâu theo y | y từ … đến |
|---|---|---|---|
| 57 mm | 856 | 936 | −240 … 696 |
| 50 mm | 800 | 880 | −240 … 640 |

```
   y
   ▲  ┌───────────────────────────────────────────────────────────┐ y = 696 (ô 57)
   │  │                                                           │
   │  │  G14 G13 G12   ┌───────── viền bàn cờ ─────────┐  G27 G28 G29
   │  │  G11 G10 G09   │ a8                         h8 │  G24 G25 G26
   │  │  G08 G07 G06   │        vùng chơi 8×8          │  G21 G22 G23
   │  │  G05 G04 G03   │                               │  G18 G19 G20
   │  │  G02 G01 G00   │ a1                         h1 │  G15 G16 G17
   │  │                └───────────────────────────────┘          │ mép gần vùng chơi y = 190
   │  │                         ╭───────╮                         │
   │  │                         │  ⊕    │  đế Ø270, tâm (0, 0)    │
   │  │                         ╰───────╯                         │
   │  │                  (khoảng trống sau đế, 240)               │
   │  └───────────────────────────────────────────────────────────┘ y = −240
   └──────────────────────────────────────────────────────────────▶ x
      x = −428                                              x = 428
```

Hình vẽ cho trường hợp robot ngồi phía trắng (`robot_side = "w"`). Nếu robot ngồi phía đen, a8 nằm ở góc gần bên phải.

**Tọa độ để đánh dấu lên ván (mm):**

| Điểm | Ô 57 | Ô 50 |
|---|---|---|
| Tâm trục đế | (0, 0) | (0, 0) |
| 8 lỗ M6 bắt đế (tán cấy gỗ) | bán kính 120 quanh (0, 0), ở các góc 0°, 45°, 90°, … tính từ +x | như ô 57 |
| Vùng chơi | x −228…228, y 190…646 | x −200…200, y 190…590 |
| Mép viền bàn cờ (rộng 30) | x −258…258, y 160…676 | x −230…230, y 160…620 |
| Tâm a1 / h8 | (−199,5; 218,5) / (199,5; 617,5) | (−175; 215) / (175; 565) |
| Chỗ để quân G00 … G14 (trái) | tâm từ (−283; 215) đến (−383; 415), bước 50 | từ (−255; 215) đến (−355; 415) |
| Chỗ để quân G15 … G29 (phải) | tâm từ (283; 215) đến (383; 415), bước 50 | từ (255; 215) đến (355; 415) |

Mỗi bên có 3 cột × 5 hàng chỗ để quân. Cột c = 0 gần bàn cờ nhất, hàng k = 0 gần robot nhất. Slot thứ i ứng với
c = i mod 3 và k = (i mod 15) div 3.

Hộp điện đặt **ngoài** tấm ván, sau robot. Điểm gần nhất của hộp phải cách trục đế ≥ 700 mm (mục 9).

## 3. Danh sách linh kiện (BOM)

Bảng đầy đủ nằm trong `hardware/bom.csv`, sinh từ `robotarm.cad.assembly.bom_rows()`.

### Chi tiết in 3D

File STL nằm ở `hardware/stl/<tên>.stl`, đã xoay sẵn theo tư thế in và đặt trên z = 0.

Cột "Chịu lực" cho biết lực chính đi theo hướng nào so với lớp in:
- **z**: chi tiết in đứng, lực đi xuyên qua các lớp. Tính với E_z và σ_z.
- **xy**: chi tiết in nằm, lực nằm trong mặt lớp in. Tính với E_xy và σ_xy.

| Chi tiết | SL | Vật liệu | Nhóm | Chịu lực | Xoay khi in (°) |
|---|---|---|---|---|---|
| `base_housing` | 1 | ASA | base | z | (0, 0, 0) |
| `bearing_clamp_ring` | 1 | ASA | base | z | (0, 0, 0) |
| `base_motor_shelf` | 1 | ASA | base | z | (0, 0, 0) |
| `yaw_endstop_mount` | 1 | ASA | base | z | (0, 0, 0) |
| `turret_deck` | 1 | ASA | turret | z | (180, 0, 0) |
| `hub_preload_plate` | 1 | ASA | turret | z | (0, 0, 0) |
| `shoulder_tower_left` | 1 | ASA | turret | z | (0, 0, 0) |
| `shoulder_tower_right` | 1 | ASA | turret | z | (0, 0, 0) |
| `level_bracket` | 1 | ASA | turret | z | (0, 0, 0) |
| `arm_endstop_mount` | 2 | ASA | turret | z | (0, 0, 0) |
| `upper_arm` | 1 | ASA | upper_arm | xy | (0, 90, 0) |
| `shoulder_pulley` | 1 | ASA | upper_arm | xy | (0, 90, 0) |
| `forearm` | 1 | ASA | forearm | xy | (0, 90, 0) |
| `elbow_lever` | 1 | ASA | forearm | xy | (0, 90, 0) |
| `elbow_pulley` | 1 | ASA | elbow_drive | xy | (0, 90, 0) |
| `elbow_crank` | 1 | ASA | elbow_drive | xy | (0, 90, 0) |
| `belt_clamp` | 6 | ASA | turret | xy | (0, 0, 0) |
| `rod_end` | 6 | PETG | rod_elbow | xy | (0, 0, 0) |
| `elbow_triangle` | 1 | ASA | elbow_triangle | xy | (0, -90, 0) |
| `wrist_plate` | 1 | ASA | wrist | xy | (0, 0, 0) |
| `rod_jig` | 1 | ASA | — | xy | (0, 0, 0) |
| `gripper_housing` | 1 | ASA | wrist | xy | (180, 0, 0) |
| `pinion` | 1 | ASA | wrist | xy | (0, 0, 0) |
| `jaw_left` | 1 | ASA | wrist | xy | (0, 90, 0) |
| `jaw_right` | 1 | ASA | wrist | xy | (0, -90, 0) |
| `gripper_rack` | 2 | ASA | wrist | xy | (180, 0, 0) |
| `finger_pad` | 2 | TPU | wrist | xy | (0, 90, 0) |

`rod_jig` là đồ gá dán ống thanh nối, không lắp lên tay. Trong `hardware/stl/` còn có 6 coupon in thử (mục 5).

### Linh kiện mua và vật tư

| Hạng mục | SL | Quy cách | Ghi chú |
|---|---|---|---|
| stepper_motor | 3 | Vexta CO81H-9212P, 0.9°/bước, mặt bích 56.4 mm | đế, vai (tháp trái), khuỷu (tháp phải); 1115.0 g/cái |
| bearing_608 | 13 | 608ZZ 8×22×7 | 12.0 g/cái |
| bearing_625 | 6 | 625ZZ 5×16×5 | trong đầu thanh nối; 5.0 g/cái |
| bearing_6010 | 2 | 6010-2RS 50×80×16 | ổ mâm xoay; 240.0 g/cái |
| shaft_shoulder | 1 | Thép Ø8 h6, dài 162 mm | trục khớp; 63.9 g/cái |
| shaft_elbow | 1 | Thép Ø8 h6, dài 105 mm | trục khớp; 41.4 g/cái |
| shaft_wrist | 1 | Thép Ø8 h6, dài 57 mm | trục khớp; 22.5 g/cái |
| rod_tube | 3 | Ống nhôm 8×1, cắt 292 mm | dán vào 2 đầu thanh bằng rod_jig; 17.3 g/cái |
| pulley_20T | 2 | Puly GT2 20T lỗ 6.35, bản 10 mm | 4.4 g/cái |
| pulley_30T | 1 | Puly GT2 30T lỗ 6.35, bản 10 mm | 11.2 g/cái |
| servo | 1 | MG90S, bánh răng kim loại | cắt ngắn càng servo ≤ 15 mm; 13.4 g/cái |
| endstop_switch | 3 | Công tắc hành trình KW11-3Z | 2.0 g/cái |
| guide_rod | 2 | Thép Ø4, dài 86 mm | ray trượt hàm kẹp; 8.5 g/cái |
| bulong M6 | 8 | M6×30 lục giác chìm | bắt mặt bích đế xuống ván ép |
| tán cấy M6 cho gỗ | 8 | M6, loại vặn vào ván ép 18 mm | trong ván ép |
| vít M4 | 27 | M4 lục giác chìm, dài 12–30 mm theo bề dày | vòng kẹp 6, tấm ép hub 4, chân tháp/giá 12, kệ motor đế 4, vít căng đai 1 |
| tán cấy nhiệt M4 | 17 | M4 heat-set, Ø5.6 | mâm xoay, nắp đế, kệ motor |
| vít M5 | 18 | M5 lục giác chìm | 4 vít mỗi motor + 6 chốt thanh nối |
| tán cấy nhiệt M5 | 6 | M5 heat-set, Ø6.4 | chốt C, R, P1, Q1, Q2, W2 |
| vít M3 | 21 | M3 lục giác chìm, dài 8–20 mm | bắt puly 230T, cần khuỷu, gripper, giá công tắc hành trình |
| tán cấy nhiệt M3 | 17 | M3 heat-set, Ø4.2 | hub khâu trên, tay quay, khâu dưới, cầu cổ tay, nắp đế |
| vít trí M3 | 2 | M3×4 set screw | khóa trục vai ở 2 tháp |
| vít M2 | 13 | M2 tự ren / M2 + đai ốc | servo 2, thanh răng 4, bánh răng 1, công tắc 6 |
| đai ốc M2 | 6 | M2 | giá công tắc hành trình |
| đai GT2 đế | 1 | GT2 bản 10 mm, dài ≥ 560 mm | đai hở, kẹp 2 đầu trên vành 240T |
| đai GT2 vai/khuỷu | 2 | GT2 bản 10 mm, dài ≥ 587 mm | đai hở, kẹp 2 đầu trên puly 230T |

Đai, vít, tán cấy và chốt M5 không được dựng thành khối trong CAD, chỉ có trong BOM.
- Đai trong ảnh render chỉ để minh họa và được vẽ thành vòng kín.
- Đai thật là đai hở, kẹp hai đầu trên puly bị động bằng `belt_clamp`.
- Chiều dài đai trong BOM đã cộng thêm 30 mm mỗi đầu để kẹp và căng.

## 4. Đo trước khi in

Kích thước mặc định lấy từ datasheet và trang bán hàng, nên **phải đo linh kiện thật**. Sửa số trong `robotarm/specs.py`,
rồi chạy `python -m robotarm.cad.export --hardware hardware --viewer build/arm/viewer` để xuất lại.

| Linh kiện | Cần đo | Mặc định | Ảnh hưởng tới |
|---|---|---|---|
| Motor CO81H-9212P | Đường kính và độ dài trục trước | 6,35 / 20 | Puly 20T/30T, tấm gá |
| | Đường kính và độ dài trục sau | 8 / 15 | `magnet_holder`, vị trí giá encoder |
| | Bước lỗ mặt bích, đường kính lỗ | 47,14 / 5,2 | Tháp, kệ motor đế |
| | Lỗ định tâm và độ cao gờ | 38,1 / 1,6 | Tháp, kệ motor đế |
| | Cạnh mặt bích, chiều dài thân | 56,4 / 76 | Khe hở trong đế, giá encoder |
| Bo AS5600 | Kích thước bo, vị trí lỗ | 23 × 23 × 1,6 | `encoder_bridge` |
| Nam châm | Đường kính, dày (từ hóa theo đường kính) | 6 × 2,5 | `magnet_holder` |
| MG90S | Thân, khoảng tai bắt, bước lỗ tai | 22,8 × 12,2 × 28,5, tai 32,5, lỗ 27,8 | `gripper_housing` |
| KW11-3Z | Thân, bước 2 lỗ | 20 × 10 × 6,4, lỗ 9,5 | Giá công tắc |
| TB6600, nguồn 24 V | Kích thước ngoài | 96 × 71 × 37, 199 × 98 × 38 | Hộp điện (Task 10) |

## 5. In coupon trước

Coupon là các mẩu nhỏ in nhanh, dùng để thử độ vừa trước khi in chi tiết lớn. File nằm ở `hardware/stl/coupon_*.stl`.

| Coupon | Kiểm tra | Cách đọc kết quả |
|---|---|---|
| `coupon_motor_plate` | Lỗ định tâm và 4 lỗ M5 của motor | Motor phải lọt gờ định tâm và vít vào thẳng. Lệch thì sửa `MotorSpec` |
| `coupon_608`, `coupon_625`, `coupon_6010` | 3 ổ vòng bi, đường kính D − 0,1 / D / D + 0,1 | Chọn ổ ấn vừa tay. Nếu ổ khác "D" vừa hơn, sửa đường kính `Bearing` tương ứng |
| `coupon_servo` | Hốc MG90S và lỗ tai | Servo lọt hốc, tai nằm phẳng |
| `coupon_belt` | Một góc puly vai thật, có hốc kẹp đai, khe vít căng và vấu công tắc | Đai GT2 10 mm ăn răng, kẹp giữ chặt khi kéo |

Nên in coupon bằng đúng vật liệu và thông số sẽ dùng cho chi tiết thật.

## 6. Thông số in

**Thông số chung:**
- 5 vòng vách (0,45 mm, tổng 2,25 mm).
- Infill 40% gyroid.
- Lớp 0,2 mm.
- Khi tính khối lượng, phần nhựa được coi là đặc 75% (`StructureParams.fill`).

**Theo vật liệu:**

| Vật liệu | Ghi chú |
|---|---|
| ASA | Cần buồng in kín để khỏi cong vênh. Bàn 100–110 °C, đầu 240–260 °C |
| PETG | Không cần buồng kín. Bàn 70–80 °C, đầu 230–250 °C. Mọi ngưỡng vẫn đạt (mục 8) |
| TPU 95A | Chỉ dùng cho `finger_pad` |

- **Chiều đặt in** đã nằm sẵn trong STL (cột "Xoay khi in" ở mục 3).
- **Không xoay lại chi tiết** có cột "Chịu lực" là xy, như khâu tay, puly, tay quay và cầu cổ tay. Chúng được tính với
  E_xy và σ_xy, tức là in nằm, lực nằm trong mặt lớp.
- **Tán cấy nhiệt:**
  - Lỗ M3 Ø4,2, lỗ M4 Ø5,6, lỗ M5 Ø6,4.
  - Lỗ M4 trên mặt đế và mâm xoay là lỗ tịt sâu 8 mm, nên **chọn tán cấy M4 dài ≤ 8 mm**.
- **Càng servo:** cắt ngắn còn **≤ 15 mm** để lọt hốc trong `pinion`.
  - Servo quay 143° cho hết hành trình mở 0–50 mm, nằm trong 180° của MG90S.

## 7. Thứ tự lắp ráp

1. **Đế vào ván.** Bắt 8 tán cấy M6 vào ván ép. Đặt `base_housing` lên và siết 8 bulông M6×30.
2. **Motor đế.**
   - Bắt motor đế vào `base_motor_shelf` (4 vít M5), trục quay lên, puly 30T trên trục.
   - Bắt kệ vào đế bằng vít M4, nhưng chưa siết chặt vì kệ còn trượt theo lỗ oval để căng đai.
   - Gắn `yaw_endstop_mount` và công tắc yaw.
3. **Mâm xoay.**
   - Ấn 2 vòng bi 6010-2RS vào đế, rồi khóa bằng `bearing_clamp_ring` (6 vít M4).
   - Lồng hub của `turret_deck` qua 2 vòng bi. Siết `hub_preload_plate` từ dưới lên để ép dọc trục, khử rơ.
4. **Đai đế.**
   - Quấn đai GT2 quanh vành 240T và puly 30T. Kẹp 2 đầu đai trên vành bằng `belt_clamp`.
   - Căng đai bằng vít căng ở kệ motor, rồi siết kệ.
5. **Tháp vai.**
   - Bắt `shoulder_tower_left`, `shoulder_tower_right` và `level_bracket` lên mâm xoay (vít M4 từ trên xuống tán cấy).
   - Bắt motor vai vào tháp trái, motor khuỷu vào tháp phải. Mỗi motor có puly 20T, lỗ oval cho phép dịch ±6 mm để căng đai.
   - Motor tay được xoay 30° quanh trục của nó cho thẳng với khe căng đai. Lắp đúng theo lỗ trên tháp.
   - Gắn 2 `arm_endstop_mount` và công tắc.
6. **Trục vai và các hub.**
   - Luồn trục thép Ø8 qua tháp trái → `level_bracket` → hub khâu trên + `shoulder_pulley` → hub `elbow_crank` +
     `elbow_pulley` → tháp phải. Mỗi hub chạy trên 2 vòng bi 608.
   - Khóa trục bằng 2 vít trí M3.
7. **Khâu tay.**
   - Bắt `upper_arm`, rồi nối `forearm` ở khuỷu qua trục Ø8 và `elbow_triangle`.
   - Bắt `elbow_lever` vào hub khuỷu (vít M3).
   - Bắt `wrist_plate` vào đầu khâu dưới bằng trục cổ tay.
8. **Thanh nối.**
   - Dán ống nhôm vào 2 `rod_end` trên `rod_jig`, sao cho 2 tâm chốt cách đúng 320 mm. Làm 3 thanh.
   - Lắp vòng bi 625 vào đầu thanh, rồi bắt các chốt M5:
     - C–R: thanh kéo khuỷu.
     - P1–Q1: hình bình hành thứ nhất.
     - Q2–W2: hình bình hành thứ hai.
9. **Gripper.**
   - Lắp servo vào `gripper_housing`, rồi lắp `pinion` cùng càng servo đã cắt ngắn.
   - Lắp `jaw_left`/`jaw_right` trên 2 thanh Ø4, bắt `gripper_rack` vào hàm, dán `finger_pad`.
   - Bắt cụm gripper vào `wrist_plate`.
10. **Đai vai và khuỷu.**
    - Quấn đai quanh puly 230T và puly 20T, kẹp 2 đầu trên puly bằng `belt_clamp`.
    - Căng đai bằng cách dời motor theo lỗ oval.
    - Đai căng đủ khi ấn giữa nhịp đai thấy lún khoảng 2–3 mm.
11. **Công tắc hành trình.** Quay tay từng khớp tới giới hạn. Kiểm tra vấu chạm cần công tắc trước khi chạm điểm dừng cơ
    khí (có chừa 2° vượt).

## 8. Kết quả kiểm tra

### Tính toán giải tích (mọi ô cờ, mọi chỗ để quân, cả 3 độ cao)

Đây là trường hợp xấu nhất qua mọi tư thế, robot ngồi phía trắng. Khối lượng lấy từ thể tích CAD thật
(`hardware/mass.json`), quân cờ 80 g.

Ngưỡng phải đạt:
- Độ võng ≤ 2 mm.
- Tần số riêng đứng và ngang ≥ 10 Hz.
- Mô-men cần ở motor ≤ 0,4 N·m.
- Ứng suất ≤ ứng suất cho phép (σ chia hệ số chảy dão).
- Đế nghiêng ≤ 0,05°.

<!-- report:start -->
| Vật liệu | Ô (mm) | Võng (mm) | f đứng (Hz) | f ngang (Hz) | Mô-men motor (N·m) | Ứng suất (MPa) | Cho phép (MPa) | Nghiêng đế (°) | Kết quả |
|---|---|---|---|---|---|---|---|---|---|
| ASA | 50 | 1.39 | 14.82 | 11.78 | 0.33 | 0.94 | 7.50 | 0.010 | PASS |
| ASA | 57 | 1.51 | 14.23 | 11.29 | 0.35 | 1.00 | 7.50 | 0.011 | PASS |
| PETG | 50 | 1.64 | 13.62 | 10.82 | 0.36 | 1.03 | 6.80 | 0.011 | PASS |
| PETG | 57 | 1.77 | 13.12 | 10.40 | 0.38 | 1.10 | 6.80 | 0.012 | PASS |
<!-- report:end -->

Lệnh tạo lại bảng: `python -m robotarm.report --markdown --mass-json hardware/mass.json`

### FEA (FreeCAD + Gmsh + CalculiX)

Lưới tetra bậc 2, phân tích tĩnh tuyến tính, lực đã nhân hệ số động 2.

| Trường hợp | Mô tả | Điều kiện đạt |
|---|---|---|
| beam_check | Thanh chuẩn, dùng để kiểm chính quy trình FEA | Lệch ≤ 10% so với lời giải giải tích |
| upper_arm, forearm | Ngàm ở khớp gốc, tải ở khớp ngọn cộng trọng lượng bản thân | Chuyển vị ≤ 1,3 lần giải tích, ứng suất ≤ σ_xy/hệ số |
| towers_turret | Mâm xoay cùng 2 tháp, tải là trọng lượng tay và mô-men khớp | Ứng suất ≤ σ_z/hệ số |
| base_housing | Đế, tải là mô-men lật trường hợp xấu nhất | Nghiêng ≤ 0,05°, k ≥ 20000 N·m/rad, ứng suất ≤ σ_z/hệ số |

<!-- fea:start -->
| Trường hợp | Vật liệu | Nút lưới | Chuyển vị max (mm) | Giải tích (mm) | Von Mises max (MPa) | Cho phép (MPa) | Nghiêng đế (°) | k nghiêng (N·m/rad) | Kết quả |
|---|---|---|---|---|---|---|---|---|---|
| beam_check | PETG | 22694 | 5.673 | 5.714 | 3.03 | — | — | — | PASS |
| upper_arm | ASA | 122834 | 1.013 | 0.881 | 1.04 | 7.50 | — | — | PASS |
| upper_arm | PETG | 123092 | 1.267 | 1.101 | 1.14 | 6.80 | — | — | PASS |
| forearm | ASA | 109878 | 0.637 | 0.590 | 1.01 | 7.50 | — | — | PASS |
| forearm | PETG | 109974 | 0.795 | 0.738 | 1.10 | 6.80 | — | — | PASS |
| towers_turret | ASA | 291546 | 0.508 | — | 1.70 | 3.00 | — | — | PASS |
| towers_turret | PETG | 291255 | 0.558 | — | 1.86 | 4.00 | — | — | PASS |
| base_housing | ASA | 215859 | 0.030 | — | 0.55 | 3.00 | 0.0143 | 31057 | PASS |
| base_housing | PETG | 216017 | 0.032 | — | 0.61 | 4.00 | 0.0156 | 31060 | PASS |
<!-- fea:end -->

Lệnh chạy lại: `python -m robotarm.fea.run --material all --case all`. Mỗi trường hợp ghi kết quả vào
`build/fea/<case>_<vật liệu>/`.

**Các điểm đáng chú ý:**
- **Mỗi lần giải CalculiX chỉ chạy 1 luồng.**
  - Bộ giải SPOOLES chạy đa luồng từng cho kết quả sai mà không báo lỗi, ví dụ khâu trên ra 837 MPa trong khi đúng là
    1,05 MPa.
  - Mỗi kết quả còn được kiểm cân bằng lực và mô-men giữa tải đặt vào và phản lực ở ngàm, để bắt trường hợp tải không tới
    được lưới.
- **Đế đã được làm cứng thêm** sau lần FEA đầu: PETG nghiêng 0,064° với k chỉ 7524 N·m/rad, trượt ngưỡng. Đã sửa hình học,
  không nới ngưỡng:
  - Gân chạy suốt chiều cao ống vòng bi.
  - Thêm 2 gân ở hai bên motor.
  - Mặt trên dày 10 mm.
- **Motor tay xoay 30°** quanh trục của nó. Trước đó lỗ định tâm (khoét oval để căng đai) gần như chạm 2 lỗ vít M5, chỉ
  còn vách 0,06 mm, và ứng suất ở tháp lên 10 MPa. Sau khi xoay, vách còn 4,36 mm.
- **Tiết diện khâu và puly đã tăng** theo quy tắc của thiết kế: tăng tiết diện trước, puly sau. Không nới ngưỡng nào.
  - Khâu trên 44 × 32 → 48 × 36, khâu dưới 40 × 28 → 44 × 32 mm.
  - Puly vai/khuỷu 200T → 230T.
- **Bánh răng vành 240T** được cắt bỏ một dải ±1,5 mm quanh răng trong mô hình FEA, vì răng làm lưới quá nặng. Bỏ bớt vật
  liệu chỉ làm mâm mềm hơn, nên kết quả nghiêng về an toàn.

## 9. Hộp điện và encoder AS5600

*(Phần cơ khí hộp điện cho nguồn 24 V, 3× TB6600, ESP32, và giá gắn encoder AS5600 ở đuôi motor sẽ được bổ sung ở bước
tiếp theo.)*

## 10. Mô phỏng và camera

*(Trang mô phỏng 3D và bảng đánh giá các phương án gắn camera sẽ được bổ sung ở bước tiếp theo.)*

## 11. Các plan sau

- **Firmware ESP32:**
  - Phát xung STEP/DIR cho TB6600 qua 74HCT245.
  - Homing bằng công tắc KW11.
  - Đọc AS5600 (chân OUT) để phát hiện mất bước.
  - Điều khiển servo.
  - Nhận lệnh qua USB serial.
  - Bộ lập quỹ đạo phải giữ TCP z ≥ 30 mm (mục 2).
- **Giá camera thật** theo phương án bạn chọn sau khi xem mô phỏng.
- **Nối với `chessgame`:**
  - Viết `RobotViewer` theo protocol `Viewer` trong `chessgame/runner.py`.
  - Thêm chuỗi thao tác cho ăn quân, nhập thành, bắt tốt qua đường và phong cấp.
