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
| Kiểm tra tầm với | 200 |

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
| `belt_clamp` | 6 | ASA | turret, upper_arm, elbow_drive | xy | (0, 0, 0) |
| `rod_end` | 6 | PETG | rod_elbow, rod_level1, rod_level2 | xy | (0, 0, 0) |
| `elbow_triangle` | 1 | ASA | elbow_triangle | xy | (0, -90, 0) |
| `wrist_plate` | 1 | ASA | wrist | xy | (0, 0, 0) |
| `shaft_spacer_16_10` | 1 | ASA | turret | xy | (0, 0, 0) |
| `shaft_spacer_1_00` | 8 | ASA | turret, upper_arm, forearm | xy | (0, 0, 0) |
| `shaft_spacer_5_10` | 1 | ASA | turret | xy | (0, 0, 0) |
| `shaft_spacer_10_25` | 2 | ASA | upper_arm, forearm | xy | (0, 0, 0) |
| `pin_spacer` | 6 | ASA | rod_elbow, rod_level1, rod_level2 | xy | (0, 0, 0) |
| `rod_jig` | 1 | ASA | — | xy | (0, 0, 0) |
| `gripper_housing` | 1 | ASA | wrist | xy | (180, 0, 0) |
| `pinion` | 1 | ASA | wrist | xy | (0, 0, 0) |
| `jaw_left` | 1 | ASA | wrist | xy | (0, 90, 0) |
| `jaw_right` | 1 | ASA | wrist | xy | (0, -90, 0) |
| `gripper_rack` | 2 | ASA | wrist | xy | (180, 0, 0) |
| `finger_pad` | 2 | TPU | wrist | xy | (0, 90, 0) |
| `encoder_bridge` | 3 | ASA | base, turret | z | (0, 0, 0) |
| `magnet_holder` | 3 | ASA | base, turret | xy | (0, 0, 0) |
| `enclosure_tray` | 1 | ASA | — | z | (0, 0, 0) |
| `enclosure_lid` | 1 | ASA | — | xy | (0, 0, 0) |

`rod_jig` là đồ gá dán ống thanh nối, không lắp lên tay. `enclosure_tray` và `enclosure_lid` là hộp điện, đặt trên bàn
sau robot (mục 9). Mỗi motor có một bộ `encoder_bridge` + `magnet_holder`. Trong `hardware/stl/` còn có 6 coupon in thử (mục 5).

Các vòng đệm trục `shaft_spacer_<dài>` (Ø12/Ø8,2; tên là chiều dài, ví dụ `shaft_spacer_10_25` dài 10,25 mm) và
`pin_spacer` (Ø8/Ø5,3, dày 1,5 mm) chỉ tì lên vòng trong của vòng bi. Chiều dài được tính từ vị trí ổ 608 trong CAD,
xem thứ tự lắp ở mục 7, bước 6–8.

### Linh kiện mua và vật tư

| Hạng mục | SL | Quy cách | Ghi chú |
|---|---|---|---|
| stepper_motor | 3 | Vexta CO81H-9212P, 0.9°/bước, mặt bích 56.4 mm | đế, vai (tháp trái), khuỷu (tháp phải); 1115.0 g/cái |
| bearing_608 | 13 | 608ZZ 8×22×7 | 12.0 g/cái |
| bearing_625 | 6 | 625ZZ 5×16×5 | trong đầu thanh nối; 5.0 g/cái |
| rod_pin_screw | 6 | Vít M5×12 ISO 7380 lục giác đầu dù (đầu cao 2.75 mm, Ø9.5) | chốt thanh nối C, R, P1, Q1, Q2, W2; không thay bằng vít đầu trụ (đầu cao 5 mm sẽ chạm khâu dưới); 3.5 g/cái |
| bearing_6010 | 2 | 6010-2RS 50×80×16 | ổ mâm xoay; 240.0 g/cái |
| shaft_shoulder | 1 | Thép Ø8 h6, dài 162 mm | trục khớp; 63.9 g/cái |
| shaft_elbow | 1 | Nhôm 6061 Ø8 (thanh kéo), dài 125 mm | trục khớp, đứng yên với vòng trong 608; kẹp cụm bằng 2 vòng chặn; 16.9 g/cái |
| shaft_wrist | 1 | Nhôm 6061 Ø8 (thanh kéo), dài 77 mm | trục khớp, đứng yên với vòng trong 608; kẹp cụm bằng 2 vòng chặn; 10.5 g/cái |
| shaft_collar | 4 | Vòng chặn trục Ø8 bằng nhôm (shaft collar) OD16×9, vít trí M4 | 2 đầu trục khuỷu và trục cổ tay, sau vòng đệm 1 mm; 3.7 g/cái |
| rod_tube | 3 | Ống nhôm 8×1, cắt 292 mm | dán vào 2 đầu thanh bằng rod_jig; 17.3 g/cái |
| pulley_20T | 2 | Puly GT2 20T lỗ 6.35, bản 10 mm | 4.4 g/cái |
| pulley_30T | 1 | Puly GT2 30T lỗ 6.35, bản 10 mm | 11.2 g/cái |
| servo | 1 | MG90S, bánh răng kim loại | cắt ngắn càng servo ≤ 15 mm; 13.4 g/cái |
| endstop_switch | 3 | Công tắc hành trình KW11-3Z | 2.0 g/cái |
| guide_rod | 2 | Thép Ø4, dài 86 mm | ray trượt hàm kẹp; 8.5 g/cái |
| as5600 | 3 | Module AS5600 23×23 mm (bán kèm nam châm) | trong giá encoder_bridge, chip quay về nam châm; 2.0 g/cái |
| magnet | 3 | Nam châm NdFeB Ø6×2.5 từ hóa theo đường kính | trong magnet_holder, ở đầu trục sau; 0.5 g/cái |
| bulong M6 | 8 | M6×30 lục giác chìm | bắt mặt bích đế xuống ván ép |
| tán cấy M6 cho gỗ | 8 | M6, loại vặn vào ván ép 18 mm | trong ván ép |
| vít M4 | 27 | M4 lục giác chìm, dài 12–30 mm theo bề dày | vòng kẹp 6, tấm ép hub 4, chân tháp/giá 12, kệ motor đế 4, vít căng đai 1 |
| tán cấy nhiệt M4 | 17 | M4 heat-set, Ø5.6 | mâm xoay, nắp đế, kệ motor |
| vít M5 | 12 | M5 lục giác chìm | 4 vít mỗi motor (chốt thanh nối: rod_pin_screw) |
| tán cấy nhiệt M5 | 6 | M5 heat-set, Ø6.4 | chốt C, R, P1, Q1, Q2, W2 |
| vít M3 | 21 | M3 lục giác chìm, dài 8–20 mm | bắt puly 230T, cần khuỷu, gripper, giá công tắc hành trình |
| tán cấy nhiệt M3 | 17 | M3 heat-set, Ø4.2 | hub khâu trên, tay quay, khâu dưới, cầu cổ tay, nắp đế |
| vít trí M3 | 2 | M3×4 set screw | khóa trục vai ở 2 tháp |
| vít M2 | 13 | M2 tự ren / M2 + đai ốc | servo 2, thanh răng 4, bánh răng 1, công tắc 6 |
| đai ốc M2 | 6 | M2 | giá công tắc hành trình |
| đai GT2 đế | 1 | GT2 bản 10 mm, dài ≥ 560 mm | đai hở, kẹp 2 đầu trên vành 240T |
| đai GT2 vai/khuỷu | 2 | GT2 bản 10 mm, dài ≥ 587 mm | đai hở, kẹp 2 đầu trên puly 230T |

Linh kiện điện (nguồn, driver, ESP32, quạt, ổ IEC, dây…) và vít của giá encoder, hộp điện nằm ở cuối
`hardware/bom.csv` và được tóm tắt ở mục 9.

Đai, vít và tán cấy không được dựng thành khối trong CAD, chỉ có trong BOM. Riêng đầu 6 vít chốt thanh nối
(`rod_pin_screw`) có dựng khối, vì chúng nhô khỏi mặt phẳng thanh nối và quét sát khâu dưới khi β quay. Vòng đệm
trục, vòng đệm chốt và vòng chặn trục (`shaft_collar`) cũng có dựng khối, nên kiểm tra va chạm thấy được chúng.

Trục khuỷu và trục cổ tay dùng **nhôm** Ø8, vòng chặn trục cũng bằng nhôm. Lý do là mô-men motor vai: với trục và
vòng chặn bằng thép, PETG ô 57 cần 0,420 N·m, vượt ngưỡng 0,400. Trục vai nằm trên mâm xoay nên vẫn dùng thép.
- Đai trong ảnh render chỉ để minh họa và được vẽ thành vòng kín.
- Đai thật là đai hở, kẹp hai đầu trên puly bị động bằng `belt_clamp`.
- Chiều dài đai trong BOM đã cộng thêm 30 mm mỗi đầu để kẹp và căng.

## 4. Đo trước khi in

Kích thước mặc định lấy từ datasheet và trang bán hàng, nên **phải đo linh kiện thật**. Sửa số trong `robotarm/specs.py`,
rồi làm 2 bước:
1. Chạy test: `.venv/bin/python -m pytest tests -m "not slow" -q`, rồi `.venv/bin/python -m pytest tests/arm/cad -m slow -q`.
   Mọi test phải đạt. Test nào trượt thì nó chỉ ra chi tiết nào không còn vừa với số mới.
2. Xuất lại: `python -m robotarm.cad.export --hardware hardware --viewer build/arm/viewer`. Trước khi ghi file, lệnh này tự
   kiểm tra encoder đế và va chạm của các chi tiết encoder. Nếu không đạt, nó in lý do và **không ghi gì cả**.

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
| TB6600, nguồn 24 V | Kích thước ngoài | 96 × 71 × 37, 199 × 98 × 38 | Hộp điện (mục 9) |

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
- **Vòng đệm** `shaft_spacer_*` và `pin_spacer`: in 100% infill để không bị nén lún khi siết cụm trục.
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
6. **Trục vai và các hub.** Các ổ 608 đều mở ra phía ngoài, vai ổ ở phía trong. Vòng đệm ép vòng trong của ổ vào
   trong, nên mỗi thân bị kẹp giữa 2 ổ ngoài cùng của nó và không trượt dọc trục được.
   - Luồn trục thép Ø8, từ trái sang phải: tháp trái → `shaft_spacer_16_10` (đi qua lỗ Ø14 của `shoulder_pulley`) →
     hub khâu trên (2 ổ 608) → `shaft_spacer_1_00` → `level_bracket` → `shaft_spacer_1_00` → hub `elbow_crank` +
     `elbow_pulley` (2 ổ 608) → `shaft_spacer_5_10` → tháp phải.
   - Khóa trục bằng 2 vít trí M3.
7. **Khâu tay.**
   - Bắt `elbow_lever` vào hub khuỷu của `forearm` (vít M3).
   - **Khuỷu**, luồn trục nhôm Ø8 (`shaft_elbow`) từ trái sang phải: `shaft_collar` → `shaft_spacer_1_00` → đầu E
     của `upper_arm` (2 ổ 608) → `shaft_spacer_1_00` → `elbow_triangle` (608) → `shaft_spacer_10_25` → `forearm` +
     `elbow_lever` (2 ổ 608) → `shaft_spacer_1_00` → `shaft_collar`.
   - **Cổ tay**, luồn trục nhôm Ø8 (`shaft_wrist`): `shaft_collar` → `shaft_spacer_1_00` → má trái `wrist_plate` (608)
     → `shaft_spacer_10_25` → đầu W của `forearm` (2 ổ 608) → `shaft_spacer_1_00` → má phải `wrist_plate` (608) →
     `shaft_spacer_1_00` → `shaft_collar`.
   - Ép 2 vòng chặn vào cho cụm hết rơ dọc trục, nhưng các khớp vẫn quay nhẹ tay, rồi siết vít trí M4.
8. **Thanh nối.**
   - Dán ống nhôm vào 2 `rod_end` trên `rod_jig`, sao cho 2 tâm chốt cách đúng 320 mm. Làm 3 thanh.
   - Lắp vòng bi 625 vào đầu thanh, rồi bắt các chốt bằng vít M5×12 đầu dù (ISO 7380, đầu cao 2,75 mm). Không thay
     bằng vít đầu trụ: đầu cao 5 mm sẽ chạm khâu dưới trước khi β về tới công tắc hành trình.
   - Mỗi chốt có một `pin_spacer` (1,5 mm) nằm giữa vòng trong 625 và tấm được bắt chốt.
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
12. **Encoder.** Lắp nam châm và giá AS5600 vào đuôi cả 3 motor, xem mục 9. Ở motor đế nên lắp encoder **trước** bước 2,
    vì sau khi đặt mâm xoay sẽ khó với tay vào lòng đế.
13. **Hộp điện.** Lắp và đi dây theo mục 9, đặt hộp sau robot rồi luồn cáp qua các ốc siết cáp PG9.

## 8. Kết quả kiểm tra

### Tính toán giải tích (mọi ô cờ, mọi chỗ để quân, cả 3 độ cao)

Đây là trường hợp xấu nhất qua mọi tư thế, robot ngồi phía trắng. Khối lượng lấy từ thể tích CAD thật
(`hardware/mass.json`), quân cờ 80 g.

Ngưỡng phải đạt:
- Độ võng ≤ 2 mm.
- Tần số riêng theo phương đứng ≥ 10 Hz.
- Tần số riêng theo phương ngang ≥ 5 Hz. Mô hình ngang tính cả uốn lẫn xoắn của hai khâu, cánh tay đòn đo tới tận TCP
  (công thức ban đầu của spec bỏ qua xoắn nên cho số cao gần gấp đôi). Với khâu nhựa in dài 320 mm, kể cả mặt cắt lớn
  nhất cũng chỉ đạt khoảng 7 Hz, nên ngưỡng này được hạ từ 10 xuống 5 Hz (bạn duyệt ngày 08/12/2026). Firmware sẽ giới
  hạn gia tốc ngang để tay không rung.
- Mô-men cần ở motor ≤ 0,4 N·m.
- Ứng suất ≤ ứng suất cho phép (σ chia hệ số chảy dão).
- Đế nghiêng ≤ 0,05°.

<!-- report:start -->
| Vật liệu | Ô (mm) | Võng (mm) | f đứng (Hz) | f ngang (Hz) | Mô-men motor (N·m) | Ứng suất (MPa) | Cho phép (MPa) | Nghiêng đế (°) | Kết quả |
|---|---|---|---|---|---|---|---|---|---|
| ASA | 50 | 1.38 | 14.84 | 6.03 | 0.33 | 0.94 | 7.50 | 0.010 | PASS |
| ASA | 57 | 1.50 | 14.24 | 6.01 | 0.35 | 1.00 | 7.50 | 0.011 | PASS |
| PETG | 50 | 1.62 | 13.63 | 5.42 | 0.36 | 1.03 | 6.80 | 0.011 | PASS |
| PETG | 57 | 1.75 | 13.12 | 5.41 | 0.38 | 1.10 | 6.80 | 0.012 | PASS |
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

### Cảnh báo an toàn điện 220 V

> **Điện 220 V có thể gây chết người.** Nếu chưa từng tự đấu điện lưới, hãy nhờ người có kinh nghiệm kiểm tra trước lần
> cắm điện đầu tiên.

- Chỉ đấu dây khi đã **rút phích** khỏi ổ điện. Nguồn tổ ong còn tích điện trong tụ vài giây sau khi rút.
- Dây 220 V chỉ đi một đoạn: từ ổ IEC C14 (có công tắc và cầu chì 2 A) tới cực L, N của nguồn. Trong hộp không có dây
  220 V nào khác.
- **Nối dây tiếp địa** (vàng sọc xanh) từ chân E của ổ IEC vào cực FG (⏚) của nguồn.
- Dùng dây ≥ 0,75 mm², đầu cos bấm chặt, bọc co nhiệt mọi mối hở. Phải vặn tấm che cực của nguồn (nếu có).
- Luôn đóng nắp hộp trước khi cắm điện.
- Nút dừng khẩn chỉ ngắt 24 V cấp cho 3 driver. Khi nhấn, motor mất mô-men giữ nên **cánh tay có thể từ từ sụp xuống**:
  đừng để tay hay vật gì dưới cánh tay.

### Sơ đồ nguồn

```
220 V AC ─► ổ IEC C14 (công tắc + cầu chì 2 A) ─► nguồn S-150-24 (24 V, 6,5 A) ─┬─► nút dừng khẩn (NC) ─► cầu đấu 24 V ─► 3× TB6600 ─► 3 motor
                                                                                 ├─► LM2596 → 5 V ─► ESP32 (chân VIN), 74HCT245
                                                                                 │                    └─ chân 3V3 của ESP32 ─► 3× AS5600
                                                                                 ├─► XL4015 → 6 V ─► servo MG90S
                                                                                 └─► quạt 6015 24 V
```

- **Chỉnh áp trước khi nối tải.** Vặn biến trở của LM2596 ra **5,0 V** và XL4015 ra **6,0 V**, đo bằng đồng hồ, rồi mới
  nối ESP32 và servo.
- **Nối chung GND** của 24 V, 5 V và 6 V.
- **AS5600 chạy ở 3,3 V**, lấy từ chân 3V3 của ESP32 (3 con tốn khoảng 20 mA).
  - Lý do: chân OUT ra điện áp tương tự trong khoảng 0 đến điện áp nuôi, mà ADC của ESP32 chỉ chịu tối đa 3,3 V.
  - **Không** cấp 5 V cho AS5600 khi nối thẳng OUT vào ESP32.
- **Tín hiệu STEP, DIR, EN** đi từ ESP32 qua 74HCT245 (nuôi 5 V) để nâng 3,3 V lên 5 V.
  - Ngõ ra nối vào PUL+, DIR+, ENA+ của TB6600. Các chân PUL−, DIR−, ENA− nối GND.
- **Chọn nút dừng khẩn** có tiếp điểm NC chịu ≥ 10 A.
- **Chỉnh dòng TB6600** bằng công tắc DIP, không vượt dòng định mức của motor (đọc trên nhãn motor).

### Vật tư điện

Số lượng và ghi chú đầy đủ nằm ở cuối `hardware/bom.csv`.

| Hạng mục | SL | Quy cách |
|---|---|---|
| Nguồn tổ ong | 1 | S-150-24, 24 V 6,5 A, 199 × 98 × 38 mm |
| Driver | 3 | TB6600, 96 × 71 × 37 mm |
| Vi điều khiển | 1 | ESP32 DevKitC + IC đệm 74HCT245, hàn trên mạch đục lỗ 90 × 70 mm |
| Hạ áp | 2 | LM2596 24 → 5 V 3 A; XL4015 24 → 6 V 5 A |
| Cầu đấu, quạt | 1 + 1 | Cầu đấu 24 V 6 cực; quạt 6015 24 V |
| Ổ IEC C14 | 1 | Có công tắc và cầu chì 2 A, lỗ 48 × 28 mm, kèm dây nguồn đầu C13 |
| Nút dừng khẩn | 1 | Ø22, tiếp điểm NC |
| Ốc siết cáp | 4 | PG9, lỗ Ø15,5 |
| Cáp | 3 + 3 | Cáp motor 4 lõi 0,5 mm²; cáp encoder 4 lõi chống nhiễu; mỗi sợi khoảng 1,5 m |
| Vít | — | 6 vít M4×16 tự ren (giá encoder), 3 vít trí M3×6 (giữ nam châm), 12 vít M3×8 và 4 tán cấy nhiệt M3 (hộp) |

### Hộp điện in 3D

- **Kích thước.** Hộp gồm 2 mảnh `enclosure_tray` (khay) và `enclosure_lid` (nắp), ngoài **280 × 267 × 89 mm** (tính cả
  nắp), vừa bàn in 300.
  - Vách, đáy và nắp đều dày 3 mm.
  - Các module cách nhau và cách vách ≥ 8 mm.
- **Vị trí đặt.** Hộp đặt trên mặt bàn, ngoài tấm ván đế, sau robot. Tâm hộp ở (0; −843,5) theo hệ tọa độ mục 2.
  - Cạnh gần nhất cách trục đế **710 mm**, lớn hơn tầm với xa nhất L2 + L3 + e = 680 mm cộng 20 mm dự trữ.
  - Vì vậy cánh tay không chạm được hộp ở bất kỳ tư thế nào.
- **Hướng hộp.** Vách trước (lỗ cáp, USB) quay về phía robot.

**Bố trí bên trong** (nhìn từ trên xuống, vách trước ở dưới):

```
          vách sau: ổ IEC (phía trên mạch hạ áp)
 ┌───────────────────────────────────────────────┐
 │ [ nguồn tổ ong 199×98, nằm ngửa ] [6 V][5 V]   │
 │                                                │
 │ ║      ║ TB6600 #1 (đứng)  [cầu đấu 24 V]      │ ← khe
 │ ║ quạt ║ TB6600 #2 (đứng)  [ bo ESP32    ]     │   thoát
 │ ║      ║ TB6600 #3 (đứng)  [ + 74HCT245  ]     │   gió
 │                                                │
 └───────────────────────────────────────────────┘
   vách trước: 4 ốc siết cáp PG9 + lỗ USB  → về phía robot
```

- **Hàng sau:** nguồn tổ ong nằm ngửa. Bên cạnh là 2 mạch hạ áp, 6 V phía sau, 5 V phía trước.
- **Hàng trước:**
  - Quạt gắn trên vách trái, thổi vào.
  - 3 TB6600 **đứng trên cạnh 37 mm**, cách nhau 8 mm để gió đi qua tản nhiệt. Hai thanh lược trên đáy khay giữ chúng
    đứng.
  - Bo ESP32 đặt trên 4 cột cao 6 mm, cổng USB hướng ra vách trước. Cầu đấu 24 V nằm sau bo ESP32.
- **Gió:** khe thoát gió ở vách phải, đối diện quạt. Nắp có 6 khe ngay trên nguồn.
- **Cố định module:**
  - Đáy khay có các gờ chữ L để định vị nguồn, 2 mạch hạ áp và cầu đấu. Gờ chỉ để định vị, cần dán thêm băng keo 2 mặt
    chịu nhiệt (VHB) hoặc dây rút.
  - Bo mạch đục lỗ bắt bằng 4 vít M3 tự ren vào cột.
- **Nắp:** bắt bằng 4 vít M3 vào tán cấy nhiệt ở 4 cột góc khay. Nút dừng khẩn nằm trên nắp, ngay trên bo ESP32 (module
  thấp nhất). Phía dưới nút còn trống ≥ 45 mm cho khối tiếp điểm.

| Vị trí | Lỗ | Dùng cho |
|---|---|---|
| Vách trước (về phía robot) | 4 lỗ Ø15,5 | Ốc siết cáp PG9: cáp motor, encoder, công tắc hành trình, servo |
| Vách trước | 14 × 10 mm | Cổng USB của ESP32 |
| Vách sau | 48 × 28 mm | Ổ IEC C14 |
| Vách trái | Ø57 + 4 lỗ M3 cách nhau 50 mm | Quạt 6015 |
| Vách phải | 12 khe 4 × 40 mm | Thoát gió |
| Nắp | Ø22 | Nút dừng khẩn |
| Nắp | 6 khe 60 × 4 mm | Thoát nhiệt phía trên nguồn |

### Encoder AS5600 sau đuôi motor

Mỗi motor có một bộ encoder (`robotarm/cad/electronics.py`):
- **Nam châm** Ø6 × 2,5 mm, từ hóa theo đường kính, ép trong `magnet_holder`. Holder chụp lên đầu trục sau và khóa bằng
  vít trí M3.
- **Giá `encoder_bridge`** hình chữ U. Hai càng bắt vào 2 lỗ M4 riêng trên tấm gá motor, nằm ngoài ô vuông 4 vít motor,
  cách tâm ±36,2 mm. Thanh ngang ở cuối có hốc giữ bo AS5600, chip quay lên đối diện nam châm.

Mọi kích thước đều sinh từ `MotorSpec` và `AS5600Spec`. Với motor mặc định (thân 76 mm, trục sau 15 mm), các khoảng
cách tính từ mặt bích motor như sau:

| Điểm | Khoảng cách từ mặt bích (mm) |
|---|---|
| Đầu trục sau, cũng là mặt trên nam châm | 91,0 |
| Mặt dưới nam châm | 93,5 |
| Mặt chip AS5600 (khe 1,5 mm) | 95,0 |
| Lưng bo, cũng là đáy hốc của giá | 98,1 |
| Đáy giá | 100,1 |

- **Motor đế** quay trục lên, nên encoder nằm dưới motor, trong lòng đế. Chiều cao đế tự tính theo `MotorSpec`: đáy giá
  luôn cách mặt bích đáy ≥ 2 mm. Với motor mặc định, đáy giá ở 100,1 mm dưới mặt gá motor, đế giữ chiều cao tối thiểu
  115 mm. Nếu motor thật có thân hoặc trục sau dài hơn, đế tự cao lên. Ví dụ thân 81 mm + trục sau 20 mm thì đế cao
  122,1 mm. Khi đó phải in lại các chi tiết đế và mâm xoay.
- **Motor vai và khuỷu** nằm ngoài tháp, nên encoder chĩa ra hai bên. Bán kính quét của mâm xoay tăng lên 215 mm, cộng
  20 mm dự trữ vẫn ≤ 240 mm khoảng trống phía sau.

**Lắp:**
1. **Đo trục sau** (đường kính và độ dài) rồi sửa `MotorSpec` nếu khác 8 / 15 mm. Sau đó chạy test và xuất lại STL
   (mục 4).
2. **Lắp nam châm vào holder.** Ấn nam châm vào hốc dưới của `magnet_holder`, nhỏ một giọt keo 502. Nam châm từ hóa
   theo đường kính nên lật mặt nào cũng được.
3. **Lắp holder lên trục sau.** Đẩy holder vào trục tới khi đầu trục chạm nam châm, rồi siết vít trí M3.
   - Quay tay trục motor: nam châm phải quay tròn, không đảo.
   - Lệch tâm cho phép tối đa 0,25 mm.
4. **Lắp bo vào giá.** Đặt bo AS5600 vào hốc của `encoder_bridge`, chip quay lên, đầu dây quay về phía khe ở mép hốc.
   Giữ bằng vài chấm keo nóng ở mép bo.
5. **Bắt giá vào tấm gá motor.** Dùng 2 vít M4×16 tự ren, đi từ phía trục trước, xuyên qua tấm gá vào đầu càng.
   - Lỗ trên tấm gá là lỗ oval, nên giá dịch theo motor khi căng đai.
6. **Kiểm tra khe chip–nam châm.** Khe chuẩn 1,5 mm, chấp nhận 0,5–3 mm.
   - **Khe nhỏ hơn 0,5 mm:** kê long đền M4 giữa đầu càng và tấm gá. Mỗi long đền dày khoảng 1 mm, nới khe ra thêm
     chừng đó.
   - **Khe lớn hơn 3 mm:** trục sau thật ngắn hơn số đã nhập. Sửa `rear_shaft_len_mm` rồi in lại giá, khoảng 15 phút.
7. **Đi dây.** Nối chân DIR của AS5600 xuống GND ngay trên bo, không để hở. Cáp 4 lõi chống nhiễu về hộp điện:
   - 3,3 V, GND, OUT, cộng 1 lõi dự phòng.
   - Vỏ chống nhiễu chỉ nối GND ở đầu hộp.
   - Chân OUT nối vào một chân ADC1 của ESP32 (GPIO 32–39), vì ADC2 không dùng được khi bật WiFi.
   - Không dùng I²C, vì 3 con AS5600 trùng địa chỉ và I²C kéo dài 1,5 m không ổn định.

**Độ phân giải:** AS5600 có 12 bit, tức 4096 vạch mỗi vòng trục motor, khoảng 10 vạch cho mỗi bước 0,9°. Vậy là đủ để
phát hiện mất bước. Phần đọc encoder trong firmware nằm ở plan sau.

## 10. Mô phỏng và camera

**Trang mô phỏng 3D:** dựng từ chính các file GLB và động học của repo. Trên trang bạn có thể:
- kéo 3 khớp;
- bấm vào một ô để đưa đầu gắp tới;
- gõ nước đi (ví dụ `e2e4`) rồi bấm **Chạy mô phỏng**;
- chọn camera A, B, C hoặc C′ để xem khung hình camera đó thấy, hiện ở góc dưới bên phải.

Mở trang: https://claude.ai/artifact/JWvQjyuai9aq82BQurNW1T (chỉ tài khoản của bạn xem được cho tới khi bạn chia sẻ).

Chạy trên máy:
```bash
.venv/bin/python -m robotarm.cad.export --hardware hardware --viewer build/arm/viewer
.venv/bin/python -m http.server 8765 -d build/arm/viewer      # mở http://localhost:8765/
node viewer/fk_check.mjs build/arm/viewer/bundle.json          # bản JS phải khớp Python: "OK <n> samples"
```

### Bốn phương án gắn camera

- **A**: giá đứng rời. Cột đặt sau mép xa bàn cờ, camera cao 850 mm, nhìn thẳng xuống tâm vùng chơi.
- **B**: cột dựng trên mâm xoay, quay theo cánh tay, nhìn chéo xuống bàn.
- **C**: bo camera nhỏ gắn ở cổ tay, luôn nhìn thẳng đứng nhờ hình bình hành. Trước mỗi lần chụp, tay phải lên tư thế
  quét phía trên tâm bàn.
- **C′**: như C nhưng gắn webcam thường.

Bảng dưới do `robotarm.camera.camera_markdown` sinh ra, không sửa tay.

Cách đọc các cột:
- **Thấy đủ:** tỉ lệ trong 94 vị trí (64 ô và 30 chỗ để quân bị ăn) có cả 4 góc nằm trong khung hình.
- **px/ô:** cạnh ô nhỏ nhất trên ảnh 1920×1080.
- **Bóng vua:** = chiều cao vua × tan(góc xiên lớn nhất) / cạnh ô. Từ 1 trở lên nghĩa là quân vua che kín ô phía sau nó.
- **Vị trí bị tay che:** số vị trí mà tia nhìn từ camera tới tâm vị trí (ở độ cao gắp) cắt qua cánh tay lúc chụp.
- **Khe hở với tay:** khoảng cách nhỏ nhất giữa giá camera và cánh tay khi quét mọi tư thế. Phải từ 30 mm trở lên.

<!-- camera:start -->
| Ô (mm) | Phương án | Camera | Thấy đủ (%) | px/ô nhỏ nhất | Xiên lớn nhất (°) | Bóng vua (ô) | Vị trí bị tay che | Khe hở với tay (mm) | Thêm lên tay (kg) | Kết cấu ASA + PETG | Hiệu chuẩn |
|---|---|---|---|---|---|---|---|---|---|---|---|
| 57 | A · Giá đứng rời trên bàn cờ | webcam 1080p (C920-class) | 100.0 | 91.2 | 18.4 | 0.55 | không | 39.7 | 0.000 | Đạt | một lần |
| 57 | B · Cột trên mâm xoay | webcam 1080p (C920-class) | 93.6 | 70.7 | 44.7 | 1.65 | 26 | 31.3 | 0.000 | Đạt | theo góc yaw |
| 57 | C · Bo camera trên cổ tay | USB board camera 1080p 38x38 | 100.0 | 118.4 | 23.1 | 0.71 | 48 | 33.0 | 0.025 | Đạt | theo tư thế (FK) |
| 57 | C′ · Webcam trên cổ tay | webcam 1080p (C920-class) | 100.0 | 117.5 | 23.1 | 0.71 | 48 | 33.0 | 0.162 | Trượt | theo tư thế (FK) |
| 50 | A · Giá đứng rời trên bàn cờ | webcam 1080p (C920-class) | 100.0 | 80.0 | 16.2 | 0.55 | không | 39.7 | 0.000 | Đạt | một lần |
| 50 | B · Cột trên mâm xoay | webcam 1080p (C920-class) | 96.8 | 66.4 | 42.0 | 1.71 | 30 | 31.3 | 0.000 | Đạt | theo góc yaw |
| 50 | C · Bo camera trên cổ tay | USB board camera 1080p 38x38 | 100.0 | 103.9 | 20.6 | 0.71 | 42 | 33.0 | 0.025 | Đạt | theo tư thế (FK) |
| 50 | C′ · Webcam trên cổ tay | webcam 1080p (C920-class) | 100.0 | 103.1 | 20.6 | 0.71 | 42 | 33.0 | 0.162 | Trượt | theo tư thế (FK) |

**Khuyến nghị (ô 57): A · Giá đứng rời trên bàn cờ**

Camera cổ tay hết bị đầu gắp che khi đưa ra trước cổ tay (ô 50: 130 mm, ô 57: 130 mm); hiện đặt ở 110 mm.
<!-- camera:end -->

**Nhận xét theo số liệu:**
- **A, khuyến nghị.**
  - Phương án duy nhất vừa thấy đủ 94 vị trí vừa không vị trí nào bị tay che.
  - Ô nhỏ nhất vẫn đạt 91 px (ô 57) hoặc 80 px (ô 50), dư sức nhận quân.
  - Góc xiên lớn nhất chỉ 18°: vua che khoảng nửa ô phía sau nó, không che kín.
  - Hiệu chuẩn một lần là xong. Không thêm khối lượng lên tay.
  - Cột đứng ngoài tầm với, cách cánh tay ít nhất 39,7 mm khi quét mọi tư thế.
- **B: không nên dùng.**
  - Camera thấp và lệch bên nên nhìn rất xiên (≈45°). Vua che kín hơn một ô phía sau nó (bóng 1,65).
  - Ngay cả lúc tay ở tư thế nghỉ, cánh tay vẫn che 26–30 vị trí.
  - Một phần chỗ để quân nằm ngoài khung hình.
  - Hiệu chuẩn phải làm theo từng góc yaw.
- **C: nét nhất (118 px/ô) nhưng có ba điểm trừ.**
  - Ở vị trí hiện tại (110 mm trước cổ tay), đầu gắp che 42–48 vị trí. Phải đưa camera ra 130 mm mới hết bị che.
  - Mỗi lần chụp, tay phải lên tư thế quét. Vị trí camera tính từ góc khớp (FK), nên độ võng của tay đi thẳng vào sai
    số hiệu chuẩn.
  - Thêm 25 g ở đầu tay làm biên kết cấu còn rất mỏng. Với PETG ô 57: f ngang 5,28 Hz (ngưỡng ≥ 5), mô-men motor
    0,395 N·m (ngưỡng ≤ 0,4).
- **C′: loại.** Webcam 162 g ở cổ tay làm trượt ngưỡng kết cấu. Với PETG ô 57: f ngang 4,70 Hz < 5, mô-men motor
  0,456 N·m > 0,4, độ võng 2,22 mm > 2,0.

Đây mới là mô phỏng. Giá camera thật, theo phương án bạn chọn, sẽ được thiết kế trong plan sau.

![Camera A: giá đứng rời](arm/img/cam_A.png)
![Camera B: cột trên mâm xoay](arm/img/cam_B.png)
![Camera C: bo camera trên cổ tay, ở tư thế quét](arm/img/cam_C.png)
![Mô phỏng nước e2e4: tay mang tốt từ e2 tới phía trên e4; góc dưới phải là ảnh camera A](arm/img/sim_move.png)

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
