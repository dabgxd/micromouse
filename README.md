# Micromouse – firmware STM32F411

Xe 2 bánh N20 + TB6612, 5 cảm biến khoảng cách VL53L0X, MPU6050, giao tiếp UART (USB-TTL hoặc HC-05).
Vi điều khiển STM32F411CEU6 (Black Pill), build bằng PlatformIO + STM32Cube HAL.

## Cấu trúc thư mục

Ba nhóm, tách riêng:

- **[XE]** nạp vào robot khi thi (env `main`): chỉ những gì xe cần lúc chạy.
- **[TEST]** firmware test phần cứng (env `hwtest`): dùng chung driver với [XE], thêm ứng dụng test và các chế độ
  chuyển động chỉ để đo đạc. Không có trong firmware thi.
- **[PC]** chạy trên máy tính: web, lập quỹ đạo, mô phỏng, tài liệu. Không có trong firmware nào.

```
firmware_micromouse/
├── platformio.ini            2 môi trường build: main [XE] và hwtest [TEST]
├── firmware_micromouse.ioc   cấu hình CubeMX: chân, clock, ngoại vi
├── scripts/pio_fpu.py        script build: bật FPU (hard-float) - cần cho mọi env
├── src/                      [XE] code CubeMX sinh ra (main.c, ngắt, MSP...)
│   ├── app/                  [XE] firmware thi: khởi động, ngắt 1 kHz, KEY, LED, log, lệnh web
│   └── hwtest/               [TEST] ứng dụng test phần cứng + chế độ đi N xung / chạy thẳng / quay tại chỗ
│                                    (motion_ext.c, mx_*.c) - chỉ build trong env hwtest
├── Inc/                      [XE] header CubeMX (main.h chứa tên chân)
├── lib/                      [XE] driver và bộ điều khiển (env hwtest dùng chung)
│   ├── common/               robot_config.h (thông số cơ khí), timebase (đếm chu kỳ CPU)
│   ├── tb6612/               driver động cơ
│   ├── encoder/              đếm xung 2 bánh (TIM3, TIM4)
│   ├── tof/                  driver VL53L0X + dãy 5 cảm biến (hỏi trong ngắt, tự gỡ treo bus)
│   ├── mpu/                  driver MPU6050 + ước lượng góc (yaw, tự bù trôi, gỡ treo bus)
│   ├── pid/                  bù trước động cơ, PID vị trí bánh xe
│   ├── motion/               giữ vận tốc từng bánh (lõi chuyển động; chế độ test gắn thêm qua motion_set_ext)
│   ├── link/                 UART2 (dây TTL hoặc BLE) gửi/nhận bằng DMA
│   └── nav/                  THUẬT TOÁN điều hướng thuần C (không phụ thuộc HAL, chạy được cả trên PC)
│       ├── nav.c             máy trạng thái lượt thi, tầng ngắt 1 kHz + tầng nền
│       ├── ekf.c             định vị EKF: encoder + gyro + ToF đối chiếu box tĩnh
│       ├── detector.c        phát hiện box ngẫu nhiên, khớp tâm hình vuông 100 mm
│       ├── astar.c           Hybrid A* (né / cứu xe: lùi, xoay tại chỗ)
│       ├── smooth.c          làm mượt đường A*
│       ├── planner.c         lập nhánh né và quỹ đạo cứu, ghép quỹ đạo
│       ├── traj.c            spline, profile vận tốc (chạy nhanh đoạn thẳng, giảm tốc trước cua)
│       ├── tracker.c         bám quỹ đạo Kanayama, xoay tại chỗ
│       ├── course.c          vạch chia phần đã qua, pose chỉnh xe
│       ├── reloc.c           tự định vị khi chỉnh xe
│       ├── scanlog.c         ghi khung quét của lượt quét map (gửi lên web)
│       ├── scratch.c         vùng nhớ nháp dùng chung cho A*, làm mượt, spline, tự định vị, khớp box
│       ├── tofmodel.c, geom.c  mô hình ToF (raycast), trường khoảng cách, thân xe
│       ├── nav_host.c        [PC] hàm kiểm thử cho mô phỏng (rỗng khi build cho xe)
│       └── gen/              dữ liệu SINH TỰ ĐỘNG từ tools/planner (quỹ đạo, map, tham số) - không sửa tay
├── Drivers/                  [XE] HAL + CMSIS (CubeMX chép vào, không sửa tay)
├── tools/                    [PC]
│   ├── race_web/             web buổi thi (cho firmware [XE]): lượt 1 quét map, lượt 2 thi - xem README riêng
│   ├── hwtest_web/           web test phần cứng (cho firmware [TEST])
│   └── planner/              lập quỹ đạo, xuất lib/nav/gen + course.json, mô phỏng (Python, xem README riêng)
└── docs/                     [PC] luật thi, bản vẽ xe, bản đồ sân
```

### Bộ nhớ firmware thi (env main)

RAM 114,6 KB / 128 KB (87,4 %), Flash 165 KB / 512 KB. Phần lớn RAM là bộ nhớ làm việc của Hybrid A* (~60 KB, dùng
chung với làm mượt / spline / tự định vị / khớp box qua `lib/nav/scratch.c`), 2 quỹ đạo (23 KB), quỹ đạo chính lập
lại theo map đo được (3,8 KB, lưu gọn) và lưới ứng viên của map box sống (1,7 KB). Phần còn lại (~16 KB) cho stack +
heap; dòng log `SYS` báo khoảng trống nhỏ nhất từng có trên xe thật (nên luôn còn vài KB). Flash phần lớn là trường
khoảng cách sinh sẵn (76 KB).

## Sơ đồ chân

| Chức năng | Chân | Ngoại vi |
|---|---|---|
| Động cơ phải (TB6612 kênh A) | PWMA PA8, AIN1 PB12, AIN2 PB13 | TIM1_CH1 |
| Động cơ trái (TB6612 kênh B) | PWMB PA9, BIN1 PB14, BIN2 PB15 | TIM1_CH2 |
| TB6612 STBY | PA10 | GPIO |
| Encoder trái A / B | PA7 / PA6 | TIM3 |
| Encoder phải A / B | PB7 / PB6 | TIM4 |
| ToF (I2C1) SCL / SDA | PB8 / PB9 | I2C1 400 kHz |
| ToF XSHUT L90, L45, M0, R45, R90 | PA1, PA4, PA5, PB0, PB1 | GPIO |
| MPU6050 (I2C2) SCL / SDA, INT | PB10 / PB3, PB5 | I2C2 400 kHz |
| UART (TTL / HC-05) TX / RX | PA2 / PA3 | USART2 115200 8N1, DMA |
| LED | PC13 | xem bảng LED bên dưới |
| Nút KEY | PA0 (kéo lên) | bắt đầu / dừng / chạy tiếp |

Động cơ và encoder bên phải lắp đối xứng: thư viện đã đảo chiều bên trong, nên số dương luôn là chạy tiến.

## Build và nạp

```sh
pio run -e hwtest -t upload   # firmware test phần cứng
pio run -e main -t upload     # firmware thi đấu
```

Nạp bằng ST-Link (SWDIO PA13, SWCLK PA14). Nút Upload trong VS Code nạp env đang chọn ở thanh trạng thái;
mặc định là `main`, nên muốn test thì chọn `env:hwtest`.

## Firmware thi đấu (env main)

Quy trình dùng xe trong buổi thi (bản hình, in ra mang theo): [docs/quy_trinh_thi.png](docs/quy_trinh_thi.png).

### Chuẩn bị (mỗi khi đổi thông số)

1. Đo thông số trên web test (env hwtest), trang **Thông số** xuất đoạn mã C, dán vào **phần "Thông số đo"** của
   `lib/common/robot_config.h` (giữa 2 dòng `=====`), không thay cả file. Hai thông số ảnh hưởng định vị nhiều
   nhất, PHẢI đo (không để giá trị lý thuyết): **chu vi bánh** (trang chạy thẳng: cho xe chạy, đo quãng thật bằng
   thước, bấm *Tính lại chu vi bánh*) và **hệ số gyro** (trang MPU: xoay đúng N vòng). Mô phỏng: chu vi khai báo
   sai 3,6 % (140 thay vì 135 mm của bánh 43 mm) làm lượt sạch tụt từ 100 % xuống ~50 % nếu xe không tự bù. Firmware
   thi có tự học hai hệ số này khi chạy (xem dưới), web buổi thi đề xuất giá trị đúng sau một lượt.
2. Nếu đổi kích thước xe, vị trí ToF, tốc độ hoặc tham số thuật toán: sửa `tools/planner/config.json`
   (tốc độ: mục `speed`, hiện `v_max` 0,6 m/s trên đoạn thẳng, giảm tốc 1 m/s² trước cua). Sau đó chạy lại:
   ```sh
   tools/.venv/bin/python tools/planner/plan.py
   ```
   Lệnh này lập lại quỹ đạo chính, **quỹ đạo phụ** (mục `backup` trong `config.json`: điểm tách `branch_s_mm` trên
   quỹ đạo chính, các box ảo `blockers` chặn hành lang trái để A* đi vòng phía phải) và sinh `lib/nav/gen/` (quỹ đạo,
   map, trường khoảng cách, tham số), kèm bảng chỉnh xe `tools/planner/out/recovery_table.md` (in ra mang theo khi thi).
3. Nạp: `pio run -e main -t upload`.
4. Nếu đổi map / lập lại quỹ đạo: `tools/.venv/bin/python tools/planner/export_web.py` (dữ liệu sân cho web).

### Hai lượt và web buổi thi

Web: `tools/race_web/serve.sh` (Chrome, kết nối BLE `MICROMOUSE`). Chi tiết và giao thức: [tools/race_web/README.md](tools/race_web/README.md).

- **Lượt 1 – Quét map** (không tính điểm, chỉ có 17 box tĩnh): đặt xe sau vạch xuất phát, trên web nhập tốc độ
  (mặc định 0,15 m/s) rồi bấm **Chạy lượt 1**. Xe chạy theo quỹ đạo chính, gửi số đo ToF + vị trí EKF; web vẽ bản
  đồ và bảng 17 box (khớp / lệch bao nhiêu mm / không thấy). Hết lượt web tự xin lại khung bị rớt BLE.
- **Lượt 2 – Thi**: nhập v_max (mặc định 0,6 m/s, tối đa 0,75) và **v đoạn thoáng** (mặc định 0,8 m/s, tối đa
  bằng tốc độ bánh), bấm **Chạy lượt 2** trên web, hoặc bấm **Chọn chế độ** trên web trước rồi bấm **KEY trên xe**
  khi có hiệu lệnh (luật yêu cầu bấm nút trên xe). Ở READY, KEY chạy theo chế độ chọn gần nhất; vừa bật nguồn là
  chế độ thi, tốc độ mặc định.
  Ô **Gửi dữ liệu trong lượt 2 (kiểm thử)** trên web (lệnh `tx2`): tắt (mặc định, thi thật) = từ lúc đếm ngược tới
  khi về đích xe không gửi gì về web, CPU dành hết cho chạy; bật = xe vẫn gửi vị trí / sự kiện để xem khi thử.
- **Đoạn thoáng**: chỗ thân xe cách box xa (≥ 70 mm; 45–70 mm tăng dần, gần hơn chỉ v_max) được chạy tới v đoạn
  thoáng, nhưng chỉ khi M0 thấy phía trước trống đủ quãng phanh về v_max (+20 cm); giới hạn gia tốc ngang trong cua
  giữ nguyên. Sau khi cả xe đã qua vạch đích xe hãm mạnh hơn (2 m/s²) để qua vạch ở tốc độ cao. Mô phỏng (không box):
  qua vạch đích 5,23 s thay vì 5,43 s (+0,03 điểm); với box ngẫu nhiên tỉ lệ lượt sạch bằng lúc chạy đều 0,6. Đặt
  v đoạn thoáng = v_max để tắt.
- **Map đo được cho lượt 2**: box thật trên sân thường lệch map chuẩn vài cm, quỹ đạo lập sẵn khi đó đi sát / chạm
  box thật (đã gặp trên sân: box 9 lệch 45 mm về phía quỹ đạo, xe đâm box). Sau lượt quét, nút **Gửi map đo được cho
  xe** (tab lượt 1) gửi vị trí các box lệch rõ; xe dùng vị trí box thật cho EKF, phát hiện / né box, tự định vị, và
  **lập lại quỹ đạo chính ngay trên xe** (làm mượt lại quỹ đạo lập sẵn với box thật: giữ ngoài biên mềm 50 mm nếu
  đủ chỗ, khe hẹp thì đi giữa khe; khoảng ~1 s). Mô phỏng box thật dời ngẫu nhiên tới ±40 mm: dùng map chuẩn chỉ
  4/40 lượt sạch (định vị sai ~130 mm), gửi map đo được 40/40 (định vị ~19 mm). EKF cũng tính dung sai vị trí box
  (10 mm) vào nhiễu đo nên không bị một box lệch kéo sai vị trí xe.
- **Tự phát hiện box tĩnh lệch ngay trong lúc chạy** (mọi lượt, kể cả lượt quét khi xe chưa có map đo được,
  `lib/nav/mapfix.c`): số đo ToF trúng box tĩnh mà lệch map nhất quán (>= 25 mm, >= 16 số đo, nhìn từ nhiều chỗ) thì
  xe khớp lại tâm box đó, sửa map (sự kiện `MAPFIX`, web vẽ khung tím) và lập nhánh né nếu đoạn phía trước đi sát box
  đã sửa (< 20 mm). Hết lượt về READY, xe tự lập lại quỹ đạo chính theo map đã sửa cho lượt sau. Mô phỏng box lệch
  như sân thật (box 6, 7, 9, 10 lệch 40-50 mm): lượt quét sạch 0/8 -> 7/8, lượt thi sau đó 8/8; map đúng: 308/308,
  sửa nhầm 9 lần / 308 lượt (không gây lỗi).
- **Hiệu chỉnh** (nút trên web, ở READY): đặt xe ĐÚNG vị trí xuất phát, để yên, bấm. Xe đo lại bias gyro trong
  3 s (MPU đã ấm, chính xác hơn lúc bật nguồn) và kiểm tra 5 ToF so với map chuẩn (cảm biến sống, nhiễu, xe đặt
  đúng chỗ). Từ vạch xuất phát ToF chỉ thấy mép box nên không tự sửa hệ số ToF (hiệu chuẩn ToF bằng web test). Bảng
  kết quả còn hiện hệ số quãng đường / gyro EKF đã học và đề xuất `WHEEL_CIRC_MM` / `GYRO_SCALE` mới.
- Nút **DỪNG** trên web (hoặc phím Esc) tắt động cơ ngay như KEY; trong lúc đếm ngược / hiệu chỉnh thì huỷ.
- Nút **Reset xe** trên web: chạy lại từ đầu từ bất kỳ trạng thái nào (đang chạy, đang chỉnh xe, về đích, kẹt): xe
  dừng, về SẴN SÀNG, xoá map quét cũ trên xe và trên web. Giữ hiệu chỉnh gyro, hệ số xe đã học và tốc độ đang chọn
  (tắt nguồn mới xoá các giá trị này).

### Thao tác khi thi

| Bước | Làm gì | LED (PC13) |
|---|---|---|
| Bật nguồn | Đặt xe sau vạch xuất phát: tâm trục bánh x = 20 cm từ biên trái, sau vạch 9,5 cm, mũi xe hướng lên. **Giữ xe đứng yên** ~2 s (hiệu chuẩn gyro) | sáng liên tục |
| Sẵn sàng | Có thể khoá xe, chờ hiệu lệnh | nháy chậm 1 Hz (chớp nhanh liên tục = thiếu cảm biến, xem log) |
| Hiệu chỉnh (web) | Xe đặt đúng vị trí xuất phát, để yên ~3,5 s | sáng dài, tắt ngắn |
| Bấm KEY (hoặc Chạy trên web) | **Đếm ngược**: nhả KEY, rút tay ra. Xe chạy khi đã nhả KEY 1,5 s **và** đứng yên liên tục 1 s (gyro tự bù trôi lại sau cú chạm tay). Bấm KEY / DỪNG lần nữa = huỷ; xe bị cầm quá 6 s = tự huỷ | chớp ngắn 4 lần/giây |
| Đang chạy | Xe chạy tự động theo chế độ đang chọn (thi / quét) | sáng liên tục |
| Chỉnh xe | Bấm KEY (hoặc DỪNG trên web): động cơ tắt ngay (LED chớp nhanh tới khi xe vào chỉnh xe). Nhấc xe, đặt sát sau vạch vừa qua (nên theo bảng chỉnh xe). Xe tự định vị bằng ToF, LED nháy **k lần** = vạch xe nhận ra (thêm 1 chớp dài = chưa chắc). **Bấm** KEY: chạy tiếp từ vị trí tự định vị. **Giữ** KEY 1 s: dùng vạch xe tự đếm + vị trí trong bảng. Sau đó đếm ngược như lúc xuất phát (tự định vị được tính lại khi tay đã rút ra) | nháy k lần, rồi chớp ngắn khi đếm ngược |
| Về đích | Xe tự dừng sau vạch đích | chớp nhanh 5 Hz |
| Kẹt hẳn | Xe dừng (đã thử cứu tối đa) | nháy đôi |

Ở trạng thái về đích / kẹt, bấm KEY để về trạng thái sẵn sàng (chạy lại không cần reset).

### Xe làm gì trong lúc chạy

- Bám quỹ đạo lập sẵn (Kanayama, 200 Hz). Chạy tới v_max của lượt (mặc định 0,6 m/s), đoạn thoáng tới 0,8 m/s,
  giảm tốc dần trước cua theo profile vận tốc (trong cua v ≤ √(a_ngang / độ cong)); PID vận tốc từng bánh (1 kHz).
- Định vị EKF 5 trạng thái: vị trí, hướng, **hệ số quãng đường** và **hệ số gyro**. Dự đoán bằng encoder + gyro (đã
  nhân hai hệ số), sửa bằng ToF khi cả nón đo rơi trên một mặt box tĩnh đã biết; số đo được dự đoán tại vị trí xe
  LÚC ĐO (trễ ~25 ms, ở 0,8 m/s xe đi thêm 20 mm). Hai hệ số tự học qua sai số dọc đường / sai hướng, giữ qua các
  lượt tới khi tắt nguồn (lượt quét map cũng là lượt học). Mô phỏng chu vi khai báo sai 3,6 %: học ra hệ số đúng
  trong ±0,5 %, lượt sạch giữ 100 % (không học: ~50 %).
- ToF thấy vật ngắn hơn hẳn so với map (≤ 60 cm, trong ô 4/5) -> khớp tâm box ngẫu nhiên. Box cắt quỹ đạo
  -> lập nhánh né bằng Hybrid A* ngay trên xe (xe giảm tốc trong lúc lập). Không né được khi đi tiến, hoặc
  phanh khẩn cấp (M0 < 7 cm) quá 0,3 s -> dừng, lập quỹ đạo cứu cho phép lùi / xoay tại chỗ.
- **Quỹ đạo phụ** (lập sẵn trên máy tính, `NAV_BACKUP` trong Flash; lập lại trên xe khi gửi map đo được): tách khỏi
  quỹ đạo chính ở ô 3 trước box 14, đi lên khe giữa box 13 và 14, vòng phía trên box 14, xuống hành lang bên phải box
  15/16 về đích. Box ngẫu nhiên chắn quỹ đạo chính (dưới biên mềm) mà quỹ đạo phụ thoáng -> xe đổi sang quỹ đạo phụ
  (sự kiện `BACKUP`): xe còn trước điểm tách thì ghép sẵn (không cần tính), đã qua thì A* (chỉ đi tiến) nối vào quỹ
  đạo phụ, box ngay trước mặt thì quỹ đạo cứu (lùi / xoay) nhập vào quỹ đạo phụ.
- **Nhận box lạ từ xa** (từ lúc xuất phát, cả 5 ToF, tới 1 m): không chờ bộ phát hiện chính (cần nhiều số đo < 60 cm,
  nón nới 5° nên trong hành lang / sát box 14 mép box tĩnh che mất box lạ ở xa). Số đo trỏ vào ô 4/5 mà **ngắn hơn hẳn
  khoảng cách mong đợi theo map** (tia ngắn nhất tới box tĩnh trong nón thật của cảm biến + 1,5°, box tĩnh phóng to theo
  sai số vị trí EKF 2σ để tia sượt góc box không bị tính nhầm; ngắn hơn > 3σ nhiễu ToF + 10 mm) -> 3 số đo khớp nhau
  (giao các cung đo) là quyết định tuyến ngay (sự kiện `BOX_FAR`). Nhìn từ một hướng thì không biết box nằm đâu trên
  cung đo, nên chỉ đổi tuyến khi quỹ đạo phụ thoáng với mọi vị trí có thể. Box đã quá gần để nối đi tiến -> xe **dừng
  ngay lúc đó** và lập quỹ đạo cứu vào quỹ đạo phụ, không chạy tiếp tới sát box. Mô phỏng: box ở góc rẽ (quanh box 14)
  thấy ở 12-20 cm thay vì 7 cm (trước đó ToF bị box 14 che / nằm giữa khe hai nón: không cách nào thấy sớm hơn với 5
  cảm biến hiện tại); 120 lượt không box: không báo nhầm.
- **Vùng an toàn phanh khẩn cấp ở cả M0, L45 và R45**: phanh khi cảm biến đo vật gần hơn 70 mm (35 mm khi đang đi
  quỹ đạo cứu) 2 lần liên tiếp; nhả khi xa hơn ngưỡng + 40 mm. L45 / R45 bỏ qua số đo trúng **box tĩnh** theo map
  (quỹ đạo vốn đi cách box tĩnh 3-5 cm: không box lạ, L45 đọc 58-66 mm ở box 11, R45 62-73 mm ở box 3); box tĩnh được
  phóng to theo sai số vị trí EKF (2σ, 10-30 mm) vì tia sượt góc box rất nhạy với vài mm lệch (không phóng to: 11/120
  lượt không box phanh nhầm; phóng to: 0/120). Lưu ý: 70 mm là chỗ BẮT ĐẦU phanh; ở 0,4 m/s xe cần ~6-7 cm để dừng hẳn,
  ở 0,6 m/s ~12-14 cm (vẫn chạm). Box ngẫu nhiên đã biết KHÔNG được bỏ qua: đường né / quỹ đạo phụ đi cách nó 25-50
  mm có thể làm L45 / R45 phanh ngắn (mô phỏng: 1-2 lượt / vài trăm, vẫn sạch).
- **Giảm tốc dần trước vật lạ** (để không phải phanh gấp): M0 / L45 / R45 thấy vật lạ (không phải box tĩnh theo map,
  cách xét như vùng an toàn L45 / R45) trong 35 cm -> tốc độ cho phép v = sqrt(0,1² + 2·1,5·(d - ngưỡng phanh -
  quãng phản ứng)): xe giảm tốc êm (1,5 m/s²), tới mép vùng phanh 70 mm chỉ còn 0,1 m/s nên phanh ở đó dừng gần như
  tại chỗ. Nhả phanh cũng cần 2 lần đo trống liên tiếp như lúc phanh (một số đo nhiễu đột biến không làm xe nhả phanh
  rồi nhích vào vật). Mô phỏng tắt nhận box (272 lượt): va box 30 -> 4 lượt; lúc dừng thân xe cách box TB 11 -> 37
  mm (nhỏ nhất 0 -> 4 mm), tốc độ ngay trước phanh TB 0,53 -> 0,35 m/s. Chế độ bình thường: các bộ thử vẫn sạch như
  trước; lượt có box lạ chậm thêm ~0,1-0,3 s (xe cũng giảm tốc khi đi ngang box lạ đã biết). Đã thử đo ToF 20 ms
  cho M0 / L45 / R45 (phản ứng nhanh hơn): chỉ bớt thêm 1 lượt va mà lượt bình thường kém đi -> bỏ.
- **Sau phanh khẩn cấp: lùi theo đường vừa đi rồi vào quỹ đạo phụ**: M0 (hoặc L45 / R45) thấy vật cản quá 0,3 s (kể cả khi
  đang đi quỹ đạo cứu - trước đây trường hợp này xe đứng im mãi, không báo kẹt) -> xe dừng, lùi **đúng đường nó vừa đi**
  tối đa 20 cm (an toàn: thân xe vừa quét qua đó, phía sau không có cảm biến; ngắt ghi lại đường đã đi), rồi quỹ đạo
  cứu vòng qua vật cản vào **quỹ đạo phụ** (sự kiện `BRAKE_RCV`, rồi `BACKUP`). Vật cản: box bộ phát hiện đã thấy nếu
  khớp điểm chạm M0, không thì box suy từ điểm chạm (phóng to vì không biết lệch bên nào). Về quỹ đạo đang đi thay vì
  quỹ đạo phụ khi: vật cản là box tĩnh, xe còn xa quỹ đạo phụ (> 60 cm), hoặc quỹ đạo phụ cũng vướng vật cản. Mô
  phỏng tắt nhận box (xe chỉ biết box khi phanh), lưới 68 vị trí: trước 13 lượt có phanh thì 0 lượt sạch, 3 lượt đứng
  im mãi, 15 va chạm; sau: 6 lượt sạch, 11 lượt vào quỹ đạo phụ, không lượt nào đứng im, 9 va chạm đều xảy ra lúc
  đang phanh (trước khi xe dừng hẳn). 272 lượt (4 seed): 0 va chạm sau khi xe bắt đầu lùi. Chế độ bình thường không đổi.
- **Chạy nhanh khi đã biết box**: chỉ có một box ngẫu nhiên, nên khi đã biết nó và đường còn lại không vướng nó
  (trên quỹ đạo phụ, hoặc trên quỹ đạo chính sau khi đã qua box) xe chạy v đoạn thoáng mọi nơi (sự kiện `FAST`;
  vẫn giới hạn gia tốc ngang trong cua và M0 chốt quãng phanh; chỉ khi EKF chắc vị trí, σ < 20 mm).
  Mô phỏng 6 vị trí box trên sân thật (ô 5, hành lang trái): trước 6,1–16,5 s (cứu xe lâu), nay 6,3–9,5 s, đều sạch;
  quét lưới 68 vị trí: TB 6,17 -> 5,89 s, chậm nhất 14,7 -> 10,3 s, vẫn 100 % sạch.
- Chỉnh xe: khi đang dừng, xe so 5 số đo ToF với map để tìm vạch và vị trí đặt xe (thử 5 vạch quanh vạch tự
  đếm, mọi vị trí ngang, lệch góc ±4°), nên sửa được cả khi xe đếm nhầm vạch (`lib/nav/reloc.c`).

### Log qua UART / BLE (115200)

`INIT,tof=0x1F,imu=0x68,cal=1,...` lúc khởi động (tof = mặt nạ cảm biến chạy được, 0x1F = đủ 5),
`EV,<ms>,<sự kiện>,a,b,c` (LINE, BOX_NEW, BOX_FAR, DETOUR, BACKUP, FAST, BRAKE, HALT, BRAKE_RCV, RECOVERY, FINISH...),
`NS,t,trạng thái,chế độ,x,y,hướng,v,chỉ số,vạch,độ bất định,phanh,cứu,box x,box y,lượt,ms đếm ngược,tuyến` 10 lần/giây
khi chạy (trạng thái 5 = đang đếm ngược trước khi chạy, 6 = đang hiệu chỉnh; tuyến 0 chính, 1 phụ; lượt thi mặc định
không gửi gì, xem lệnh `tx2`),
`SYS,ngắt TIM2 dài nhất (µs),ngắt ToF dài nhất (µs),số lần gỡ bus ToF,số lần gỡ bus MPU,mặt nạ ToF mất số đo,RAM
trống nhỏ nhất (byte),hệ số quãng đường,hệ số gyro,độ bất định hai hệ số` mỗi giây (ngắt TIM2 phải luôn < 1000 µs; số lần gỡ bus tăng trong lúc chạy = dây I2C bị nhiễu; mặt nạ khác 0x00 = cảm
biến đó không có số đo mới > 200 ms, bit 0 = L90 ... bit 4 = R90).
Xem bằng `pio device monitor -b 115200` hoặc module BLE.

### Phân tầng thời gian thực

ToF (ngắt TIM5, 1 kHz, ưu tiên thấp) và nút KEY (trong ngắt TIM2) chạy trong ngắt, nên vẫn hoạt động khi vòng lặp
chính đang bận lập nhánh né / quỹ đạo cứu (vài trăm ms): phanh khẩn cấp bằng M0, EKF, phát hiện box không bị mù, và
bấm KEY là động cơ tắt ngay, LED chớp nhanh tới khi xe vào trạng thái chỉnh xe (vòng lặp chính rảnh thì chuyển).
Bus I2C của ToF tự gỡ ngay khi bị treo. Thứ tự ưu tiên ghi ở đầu `src/app/app.c`.

Firmware build hard-float (dùng FPU của Cortex-M4F) qua `scripts/pio_fpu.py` (khai báo trong `platformio.ini`).

### Mô phỏng chính code C của firmware

`tools/planner/sim_fw.py` biên dịch `lib/nav` cho máy tính và chạy nó với mô hình vật lý xe của planner
(trễ động cơ, trượt bánh, sai số encoder / gyro, ToF nhiễu + trễ + số đo đột biến), chấm điểm theo luật:

```sh
tools/.venv/bin/python tools/planner/sim_fw.py                       # không có box ngẫu nhiên
tools/.venv/bin/python tools/planner/sim_fw.py --box 1300 700 --plot # box ngẫu nhiên tại (x, y) mm
tools/.venv/bin/python tools/planner/sim_fw.py --sweep 100           # quét mọi vị trí box (lưới 100 mm)
tools/.venv/bin/python tools/planner/sim_fw.py --random 60 --noise 1.5
tools/.venv/bin/python tools/planner/sim_fw.py --pause 2.6 4.0       # giả lập chỉnh xe
tools/.venv/bin/python tools/planner/sim_fw.py --box 1300 700 --pause-event DETOUR_FAIL 1.5  # bấm KEY lúc đang lập đường
tools/.venv/bin/python tools/planner/sim_fw.py --vmax 0.7 --sweep 100  # lượt thi với v_max khác
tools/.venv/bin/python tools/planner/sim_fw.py --scan 0.15 --log tools/race_web/demo_scan.log  # lượt quét + log cho web
```

Trễ lập đường trên xe được giả lập bằng mô hình tất định theo số node A* (`--lat-model`), nên cùng lệnh luôn cho
cùng kết quả (so sánh được trước / sau khi sửa). `--latency k` dùng cách cũ: k lần thời gian tính trên PC.

Sửa thuật toán trong `lib/nav` thì chạy lại các lệnh này trước khi nạp xe.

## Test phần cứng bằng web

1. Nạp `hwtest`. Đèn PC13 nháy đều là firmware test đang chạy.
2. Nối USB-TTL (RX → PA2, TX → PA3, chung GND) hoặc ghép đôi HC-05.
3. Mở web:
   ```sh
   tools/hwtest_web/serve.sh
   ```
   Script tự bật server (nếu chưa chạy) và mở http://localhost:8000 trong Chrome. Chạy lại bao nhiêu lần
   cũng được: server đã chạy sẵn thì script chỉ mở trình duyệt. Trên Windows/Linux dùng
   `cd tools/hwtest_web && python3 -m http.server 8000`. Cần **Chrome** hoặc **Edge** (Web Serial).
4. Chọn baud 115200, bấm **Kết nối**, chọn cổng. Làm lần lượt theo menu, hoặc dùng **Khởi động nhanh**.

Không dây: module trên xe là bản clone "HC-05" chạy **BLE** (tên MICROMOUSE, kênh FFE0 / FFE1, UART 115200).
Bấm **Kết nối BLE** trên web rồi chọn MICROMOUSE, không cần ghép đôi trong cài đặt hệ thống. Qua BLE web tự
giảm telemetry xuống 10 Hz cho vừa băng thông. Kiểm tra module: `swift tools/hwtest_web/ble_check.swift scan`
(quét BLE) và `swift tools/hwtest_web/ble_check.swift gatt` (kết nối, liệt kê kênh, thử ping). Nối dây bắt chéo:
TXD module → PA3, RXD module → PA2.

Các trang của web: I2C (quét, kiểm tra ổn định), ToF (số đo, độ nhiễu, hiệu chuẩn), MPU (hiệu chuẩn,
góc thời gian thực, hệ số gyro), động cơ và encoder (lái tay, kiểm tra số xung/vòng), PID (đo đặc tính
động cơ, chạy vòng kín, test bậc thang), chạy thẳng, quay tại chỗ, quét bản đồ, và thông số (sao lưu
JSON, xuất mã C).

Trang **Quét bản đồ**: nhập vị trí xuất phát (nút nhanh "vạch xuất phát sân thi" = 200, −95, 90°), bấm
**Bắt đầu map mới**, lái xe bằng các nút ▲ 10 cm / ⟲ 90° (chạy kín vòng, odometry chuẩn hơn lái tay), dừng ở
mỗi chỗ cần quét rồi bấm **Quét 360°**. Nên quét cách nhau 30–50 cm, đứng cách box ít nhất 15 cm. Xong thì
bấm **Tìm box** và xuất **PNG** / **JSON** (lưới chiếm chỗ, đường đi, các điểm quét, tâm box kèm độ tin `conf`;
box có `conf` < 20 nên kiểm tra lại bằng mắt). Trước khi quét: hiệu chuẩn MPU (và hệ số gyro) để hướng không trôi.

Thông số và kết quả hiệu chuẩn được lưu trong trình duyệt. Mỗi lần kết nối, web gửi lại PID, bù trước
và hệ số gyro lên xe. Trang **Thông số** xuất được file JSON (mang sang máy khác) và đoạn mã C
(dán vào `lib/common/robot_config.h` khi viết code chính).

Giao thức lệnh và dữ liệu giữa web và xe được mô tả đầy đủ ở đầu `src/hwtest/hwtest.h`.

## Mô phỏng và lập quỹ đạo (Python)

Chạy từ thư mục gốc dự án. Môi trường Python nằm sẵn ở `tools/.venv` (đã có numpy, scipy, matplotlib).

```sh
cd ~/PlatformIO/firmware_micromouse

tools/.venv/bin/python tools/planner/sim_gui.py   # mô phỏng tương tác (cửa sổ đồ hoạ)
tools/.venv/bin/python tools/planner/plan.py      # lập quỹ đạo, ghi kết quả vào tools/planner/out/
```

Hoặc kích hoạt môi trường một lần rồi gọi `python` ngắn gọn:

```sh
source tools/.venv/bin/activate
python tools/planner/sim_gui.py
deactivate                                        # thoát môi trường khi xong
```

Nếu báo thiếu thư viện (ví dụ trên máy khác), cài lại môi trường:

```sh
python3 -m venv tools/.venv
tools/.venv/bin/pip install numpy scipy matplotlib
```

Cách dùng mô phỏng, ý nghĩa các file kết quả và cách sửa bản đồ / thông số xe: xem `tools/planner/README.md`.

## Sửa cấu hình bằng CubeMX

Mở `firmware_micromouse.ioc`, chỉnh rồi bấm **Generate Code**. CubeMX giữ nguyên phần code nằm giữa các
cặp `USER CODE BEGIN / END` (lời gọi `hwtest_run()` trong `main.c` nằm trong đó) và không đụng tới
`src/hwtest/`, `lib/`. CubeMX sẽ tạo lại vài file CMake ở thư mục gốc; PlatformIO không dùng chúng
và `.gitignore` đã bỏ qua.
