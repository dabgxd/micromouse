# Web điều khiển buổi thi (env `main`)

Web riêng cho firmware thi đấu (khác `tools/hwtest_web`, chỉ dùng với firmware test phần cứng).

- **Lượt 1 – Quét map:** xe tự chạy quỹ đạo chính ở tốc độ thấp, gửi số đo ToF + vị trí (EKF) lên web; web dựng
  bản đồ, tìm các box và so với map chuẩn.
- **Lượt 2 – Thi:** chọn v_max, bấm Chạy (trên web hoặc nút KEY trên xe), xem vị trí / sự kiện / thời gian.

Chạy web (máy Mac, Chrome hoặc Edge vì cần Web Bluetooth):

```sh
tools/race_web/serve.sh        # mở http://localhost:8001
```

Kết nối: bấm **Kết nối BLE**, chọn module `MICROMOUSE` (kênh FFE0 / FFE1, UART 115200). Không cần ghép đôi trong
cài đặt hệ thống. Dữ liệu map chuẩn (box, biên, vạch, quỹ đạo) nằm trong `course.json`, sinh bởi
`tools/planner/export_web.py` (chạy lại khi sửa `map.json` / lập lại quỹ đạo).

Thử web không cần xe: `tools/planner/sim_fw.py --scan 0.15 --log tools/race_web/demo_scan.log` tạo một file log
giống hệt dữ liệu xe gửi; trên web bấm **Mở log** để phát lại.

## Giao thức (UART / BLE, văn bản, mỗi dòng kết thúc bằng `\n`)

Số thực dùng dấu chấm. Toạ độ sân: mm, gốc tại góc dưới-trái ô 1 (vạch xuất phát), x sang phải, y lên trên;
hướng xe: 0 = trục x, dương = quay trái.

### Web → xe (lệnh)

| Lệnh | Khi nào | Tác dụng |
|---|---|---|
| `ping` | mọi lúc | xe trả `PONG,<ms>` |
| `info` | mọi lúc | xe trả `CFG,...` |
| `scan <v>` | READY | chọn chế độ **quét** (lượt 1), tốc độ `v` m/s (0.08–0.30); trả `CFG,...` |
| `race <v> [vf]` | READY | chọn chế độ **thi** (lượt 2), v_max `v` m/s (0.20–v_limit), v đoạn thoáng `vf` (v–tốc độ bánh tối đa; bỏ trống = giữ như cũ); trả `CFG,...` |
| `cal` | READY | **hiệu chỉnh** tại vị trí xuất phát: chờ xe yên 0,5 s, đo 3 s (bias gyro mới + kiểm tra ToF); trả `CALT` x5 rồi `CAL` |
| `go` | READY | bắt đầu **đếm ngược** rồi chạy theo chế độ đang chọn (giống bấm KEY) |
| `stop` | RUN, đếm ngược, hiệu chỉnh | RUN: tắt động cơ ngay (đọc trong ngắt), chuyển sang PAUSED (chỉnh xe) - giống bấm KEY. Đang đếm ngược / hiệu chỉnh: huỷ |
| `key` / `keylong` | PAUSED | đếm ngược rồi chạy tiếp từ vị trí tự định vị / từ vạch tự đếm + bảng (giống bấm / giữ KEY) |
| `ready` | FINISHED, STUCK | về READY để chạy lại |
| `reset` | mọi lúc | **reset xe**: đang chạy thì tắt động cơ ngay (đọc trong ngắt); huỷ đếm ngược / hiệu chỉnh; về READY từ bất kỳ trạng thái nào (kể cả PAUSED), vị trí về điểm xuất phát, xoá box ngẫu nhiên đã thấy và khung quét đã ghi. Giữ bias gyro, hệ số quãng / gyro đã học, lượt và tốc độ đang chọn. Trả `EV,..,RESET,<trạng thái trước>` + `NS` + `CFG` |
| `get <a> <b>` | mọi lúc | gửi lại khung quét số `a`..`b` (lấy lại khung bị rớt BLE) |
| `box <id> <x> <y>` | READY | vị trí THẬT của box tĩnh `id` (1..17, mm) đo ở lượt quét; lệch tối đa 120 mm so với map chuẩn, không chồng box khác. Sai: `ERR,box,<id>`; đúng: im lặng |
| `replan` | READY | lập lại quỹ đạo chính theo map đang dùng (làm mượt lại quỹ đạo lập sẵn với vị trí box thật, ~1 s); trả `MAP` + `CFG` + quỹ đạo `TR` |
| `mapreset` | READY | về map chuẩn + quỹ đạo lập sẵn; trả `MAP` + `CFG` + `TR` |
| `traj` | mọi lúc | gửi quỹ đạo chính đang dùng (`TR` ... `TRN`) rồi quỹ đạo phụ đang dùng (`TB` ... `TBN`) |
| `tx2 <0\|1>` | mọi lúc | lượt thi (lượt 2): `1` = xe vẫn gửi trạng thái / sự kiện về web (kiểm thử), `0` = từ lúc đếm ngược tới khi về đích / kẹt / reset xe không gửi gì (thi thật, mặc định khi bật nguồn). Lượt quét luôn gửi. Lệnh vẫn được nhận cả lúc im lặng. Trả `CFG,...` |

Lệnh sai / không đúng lúc: xe trả `ERR,<lệnh>,<lý do>`.

Nút KEY trên xe ở READY chạy theo chế độ đang chọn (mặc định sau khi bật nguồn: thi, v_max mặc định).

**Đếm ngược trước khi chạy** (bắt đầu lượt và chạy tiếp sau chỉnh xe, cả từ KEY lẫn từ web): xe chạy khi đã nhả KEY
(hoặc nhận lệnh) được 1,5 s **và** đứng yên liên tục 1 s (encoder không xê dịch, gyro < 2°/s). Trong lúc đó gyro tự
bù trôi lại, lúc chỉnh xe thì tự định vị ToF được tính lại khi tay đã rút ra. Bấm KEY / `stop` = huỷ; xe không đứng
yên được trong 6 s (đang bị cầm) = tự huỷ. Hằng số `START_*` ở đầu `src/app/app.c`.

### Xe → web

| Dòng | Ý nghĩa |
|---|---|
| `INIT,tof=0x1F,imu=0x68,cal=1,noise=..,vmax=..` | khởi động xong (tof = mặt nạ cảm biến chạy được) |
| `CFG,<mode>,<v_scan>,<v_race>,<v_limit>,<t_est>,<v_fast>,<v_fast_max>,<chu vi>,<hệ số gyro>,<tx2>` | `mode` = `scan`/`race` (chế độ sẽ chạy), `t_est` = thời gian ước tính (s) của quỹ đạo chính ở tốc độ của chế độ đó (tới lúc dừng hẳn), `v_fast` = v đoạn thoáng, `v_fast_max` = tốc độ bánh tối đa; chu vi bánh (mm) và hệ số gyro đang khai báo trong `robot_config.h`; `tx2` = 1 lượt thi vẫn gửi dữ liệu, 0 im lặng |
| `NS,<t>,<state>,<mode>,<x>,<y>,<hướng°>,<v>,<idx>,<vạch>,<σxy>,<phanh>,<cứu>,<box x>,<box y>,<run>,<đếm ms>,<tuyến>` | trạng thái: 10 Hz khi RUN / PAUSED / đếm ngược, 2 Hz lúc khác. `state` 0 READY, 1 RUN, 2 PAUSED, 3 FINISHED, 4 STUCK, 5 đang đếm ngược trước khi chạy, 6 đang hiệu chỉnh; `mode` 0 bám, 1 xoay, 2 dừng chờ lập; `run` 0 thi / 1 quét; box = 0,0 nếu chưa thấy box lạ; `đếm ms` = số ms còn lại của đếm ngược / hiệu chỉnh (0 khi không có); `tuyến` 0 quỹ đạo chính, 1 quỹ đạo phụ |
| `EV,<ms>,<tên>,a,b,c` | sự kiện: START, LINE, BOX_NEW, DETOUR, HALT, RECOVERY, PAUSE, RESUME, FINISH, STUCK, CAL_START...; `ARM,<giây>,<loại>` bắt đầu đếm ngược (loại 1 xuất phát, 2 chạy tiếp tự định vị, 3 chạy tiếp theo bảng), `ARM_CANCEL,<lý do>` huỷ (1 KEY / stop, 2 xe không đứng yên) |
| `SC,<seq>,<t_ms>,<x>,<y>,<th_mrad>,<r0..r4>,<a0..a4>` | khung quét (chỉ khi chạy chế độ quét): vị trí EKF lúc lấy khung; `r` = số đo ToF đã hiệu chuẩn (mm) của L90, L45, M0, R45, R90: `-1` = ngoài tầm, `-2` = không có số đo mới từ khung trước; `a` = tuổi số đo (ms) tính tới lúc lấy khung. Số đo thật được đo trước đó thêm ~25 ms (trễ cảm biến). |
| `SCN,<n>` | tổng số khung quét xe đang giữ (gửi khi lượt quét kết thúc / dừng) |
| `SYS,<isr µs>,<tof isr µs>,<gỡ bus ToF>,<gỡ bus MPU>,<mặt nạ ToF mất số đo>,<RAM trống>,<k quãng>,<k gyro>,<σ k quãng>,<σ k gyro>` | sức khoẻ, mỗi giây. RAM trống = khoảng trống nhỏ nhất từng có giữa heap và stack (byte); nên luôn còn vài KB. `k` = hệ số EKF tự học (quãng thật = k x quãng theo encoder; góc thật = k x góc gyro), σ = độ bất định |
| `CALT,<i>,<n>,<ngoài tầm>,<TB mm>,<nhiễu mm>,<mong đợi mm>` | kết quả hiệu chỉnh của ToF i (0 L90 ... 4 R90): số mẫu, số lần ngoài tầm, trung bình, độ lệch chuẩn, khoảng cách mong đợi từ vị trí xuất phát theo map chuẩn (-1 = map không có box trong tầm) |
| `CAL,<kết quả>,<n gyro>,<bias cũ>,<bias mới>,<nhiễu gyro>` | kết thúc hiệu chỉnh: 0 xong (bias mới đã áp dụng, °/s), 1 xe không đứng yên, 2 không có MPU, 3 huỷ |
| `MAP,<kết quả>,<số box dời>,<quỹ đạo lập lại>,<khoảng trống box>,<khoảng trống biên>,<khoảng trống quỹ đạo cũ>,<lệch max>,<t ước tính>,<quỹ đạo phụ>` | map xe đang dùng (trả lời `replan` / `mapreset` / `info`). Kết quả: 1 quỹ đạo mới giữ biên cứng (thân xe - box >= 25 mm), 2 khe giữa box thật hẹp hơn biên cứng nhưng tốt hơn quỹ đạo cũ (đã dùng, xe đi giữa khe), 0 không lập được (giữ quỹ đạo cũ), -1 chưa lập. Khoảng trống tính theo box thật (mm). `quỹ đạo phụ` 1 = dùng được (map đo được: đã lập lại theo box thật, tách từ quỹ đạo chính đang dùng), 0 = không đủ khoảng trống (xe không đổi tuyến) |
| `EV,<ms>,MAPFIX,<id>,<x>,<y>` | xe tự phát hiện box tĩnh `id` đặt lệch map (khớp lại từ số đo ToF trong lúc chạy) và sửa vị trí thành (x, y); né nếu cần. Hết lượt về READY xe tự lập lại quỹ đạo chính (gửi `MAP` + `TR`) |
| `TR,<i>,<x>,<y>` / `TRN,<n>` | quỹ đạo chính đang dùng: điểm thứ i (mỗi 3 điểm = 30 mm, kèm điểm cuối) / hết (n điểm) |
| `TB,<i>,<x>,<y>` / `TBN,<n>` | quỹ đạo phụ đang dùng (như `TR`). Map chuẩn: trùng `backup` trong `course.json` |
| `EV,<ms>,BOX_FAR,<x>,<y>,<tuyến>` | thấy box lạ từ xa (số đo ToF tới 1 m mà map không giải thích được, chưa đủ cho bộ phát hiện chính): tâm ước lượng thô |
| `EV,<ms>,BACKUP,<điểm tách>,<chỉ số xe>,<cách>` | box chắn quỹ đạo chính, quỹ đạo phụ thoáng: đã đổi sang quỹ đạo phụ. Cách: 0 ghép sẵn (xe còn trước điểm tách), 1 nối bằng A* (đã qua điểm tách), 2 qua quỹ đạo cứu (box ngay trước xe) |
| `EV,<ms>,BRAKE,<mm>,<cảm biến>` | phanh khẩn cấp: vật trong vùng an toàn (dưới 70 mm, 35 mm khi đang đi quỹ đạo cứu, 2 lần đo liên tiếp) của M0 (`cảm biến` 0), L45 (1) hoặc R45 (3). L45 / R45 bỏ qua số đo trúng box tĩnh theo map (quỹ đạo vốn đi cách box tĩnh 3-5 cm) |
| `EV,<ms>,BRAKE_RCV,<mm lùi>,<tuyến>,<vật cản>` | phanh khẩn cấp kéo dài (vật cản ngay trước mũi xe > 0,3 s), đã lập đường: lùi `mm lùi` theo đúng đường xe vừa đi (0 = đường đã đi quá ngắn / sau khi xoay: quỹ đạo cứu thường), rồi vòng qua vật cản; tuyến 1 = vào quỹ đạo phụ, 0 = về quỹ đạo đang đi; vật cản 0 = box tĩnh, 1 = suy từ điểm chạm M0, 2 = box bộ phát hiện đã thấy |
| `EV,<ms>,FAST,<chỉ số xe>,<số điểm>` | box đã biết, đường còn lại không vướng box (quỹ đạo phụ, hoặc quỹ đạo chính sau khi đã qua box): chạy v đoạn thoáng |
| `PONG,<ms>` / `ERR,...` | trả lời lệnh |

Khung quét được xe giữ trong RAM (tối đa 256 khung, chu kỳ khung tự chọn theo thời gian ước tính để đủ cả lượt),
nên web có thể xin gửi lại bằng `get` những khung bị rớt khi BLE chập chờn.

## Cách dùng web

1. Bật xe (đặt sau vạch xuất phát, đứng yên ~2 s để hiệu chuẩn gyro), chạy `tools/race_web/serve.sh`, bấm
   **Kết nối BLE**. Trước mỗi lượt: đặt xe đúng vị trí xuất phát, bấm **Hiệu chỉnh** (bias gyro + kiểm tra ToF, xem
   bảng kết quả; đỏ = sửa trước khi chạy). Bảng này cũng hiện hệ số quãng đường / gyro xe tự học và đề xuất
   `WHEEL_CIRC_MM` / `GYRO_SCALE` cho `robot_config.h`. Thanh trên cùng hiện trạng thái xe; thanh thứ hai hiện chế độ đang chọn và sức khoẻ cảm biến
   (đỏ = có ToF mất số đo hoặc ngắt quá 1 ms).
2. **Lượt 1**: tab *Lượt 1 – Quét map*, nhập tốc độ, bấm **Chạy lượt 1** (web gửi `scan v`, chờ xe xác nhận rồi
   gửi `go`). Bản đồ vẽ dần trong lúc xe chạy. Xe về đích -> web tự xin lại khung thiếu; bảng box cho biết từng box
   chuẩn đo được ở đâu (lệch x / y; "—" = trục đó không đo được vì ToF chỉ thấy một mặt box), box nào không thấy,
   và vật lạ nếu có. Bấm vào box trên bản đồ / trong bảng để đánh dấu. Lưu ảnh PNG / JSON nếu cần nộp.
   Dữ liệu quét được giữ trong trình duyệt (tải lại trang vẫn còn) tới khi bấm **Xoá map** hoặc chạy lượt quét mới.
3. **Lượt 2**: tab *Lượt 2 – Thi*, nhập v_max, bấm **Chạy lượt 2** (hoặc chọn chế độ rồi bấm KEY trên xe). Đồng hồ
   to là thời gian xe tự đo; khi cả xe qua vạch đích nó dừng ở mốc đó (giờ luật tính).
   Ô **Gửi dữ liệu trong lượt 2 (kiểm thử)**: bật = xe vẫn gửi vị trí / sự kiện trong lượt 2 để xem trên web; tắt
   (thi thật) = xe không gửi gì từ lúc đếm ngược tới khi về đích, CPU dành hết cho chạy. Web nhớ lựa chọn và gửi cho
   xe mỗi lần kết nối (bên cạnh ô hiện xe đang ở chế độ nào).
   Bản đồ vẽ **quỹ đạo phụ** màu cam (nét đứt; nét liền khi xe đang đi tuyến phụ): vòng phía trên box 14, xuống hành
   lang bên phải box 15/16. Box lạ chắn quỹ đạo chính mà quỹ đạo phụ thoáng thì xe đổi sang quỹ đạo phụ (sự kiện
   *đổi sang QUỸ ĐẠO PHỤ*), ô *Tuyến* hiện tuyến đang đi.
3b. **Map cho lượt 2** (tab lượt 1, sau khi quét xong): bảng box cho biết box thật lệch map chuẩn bao nhiêu. Bấm
   **Gửi map đo được cho xe**: web gửi vị trí các box đo lệch rõ (>= 15 mm, đo được cả trục, không chạm biên tìm
   ±80 mm; box không lệch giữ vị trí chuẩn - chính xác hơn số đo) rồi `replan`. Xe dùng vị trí box thật cho mọi
   thứ (EKF, phát hiện / né box, tự định vị) và **lập lại quỹ đạo chính** giữ ngoài biên mềm của box thật nếu đủ
   chỗ (khe hẹp: đi giữa khe, web báo đỏ). Quỹ đạo mới vẽ màu xanh lá. **Về map chuẩn** để bỏ. Xe giữ map đo được
   tới khi tắt nguồn (Reset xe không xoá).
4. Chỉnh xe: **DỪNG** (hoặc phím Esc, hoặc KEY) -> đặt lại xe -> **Chạy tiếp** / **Chạy tiếp theo bảng**.
   **Reset xe** (cạnh nút DỪNG): chạy lại từ đầu từ bất kỳ trạng thái nào - xe về SẴN SÀNG, map quét cũ bị xoá cả
   trên xe lẫn trên web (đường đi, sự kiện, đồng hồ). Đặt xe về vị trí xuất phát rồi chạy lại. **Xoá map** (tab
   lượt 1) chỉ xoá map trên web.
   Mọi lệnh chạy (cả KEY) qua đếm ngược: thanh trạng thái hiện **ĐẾM NGƯỢC x s**; rút tay ra, để xe đứng yên.
5. **Lưu log** tải về mọi dòng đã nhận (có mốc thời gian); **Mở log** phát lại file đó hoặc file từ mô phỏng.

Thử không cần xe: mở web rồi **Mở log** chọn `demo_scan.log` (lượt quét), `demo_race.log` (lượt thi có box
lạ) hoặc `demo_backup.log` (lượt thi, box lạ ở (1282, 526) chắn quỹ đạo chính: thấy từ xa, đổi sang quỹ đạo phụ;
tạo bằng `tools/planner/sim_fw.py --box 1282 526 --log tools/race_web/demo_backup.log`), hoặc mở thẳng
`http://localhost:8001/?demo=demo_scan.log`.
