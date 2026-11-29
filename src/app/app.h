/* Firmware thi đấu (env main): lượt chạy tự động theo luật thi xe dò mê cung.
 *
 * Thao tác trên xe (nút KEY = PA0, LED = PC13):
 *   1. Bật nguồn, đặt xe đứng yên sau vạch xuất phát đúng vị trí quỹ đạo (tâm trục bánh x = 200 mm,
 *      y = -95 mm, mũi xe hướng lên). Xe khởi động ToF, hiệu chuẩn gyro ~1,5 s (LED sáng liên tục).
 *   2. LED nháy chậm (1 Hz) = sẵn sàng. LED chớp nhanh liên tục = thiếu cảm biến (xem log), vẫn chạy được.
 *   3. Bấm KEY: xe chạy theo chế độ đang chọn (LED sáng liên tục). Mặc định lượt thi; web (tools/race_web) chọn được
 *      lượt quét map / v_max và cũng bắt đầu / dừng được.
 *   4. Chỉnh xe: bấm KEY -> xe tắt động cơ. Nhấc xe, đặt sát sau vạch chia phần vừa qua (nên theo vị trí trong
 *      bảng chỉnh xe tools/planner/out/recovery_table.md). Xe đứng yên trên sân thì tự định vị bằng ToF,
 *      LED nháy k lần = vạch xe nhận ra (thêm 1 chớp dài = chưa chắc chắn, xe sẽ dùng vạch tự đếm + vị trí bảng).
 *      Bấm KEY -> chạy tiếp từ vị trí tự định vị. Giữ KEY 1 s -> chạy tiếp từ vạch xe tự đếm + vị trí trong bảng.
 *   5. Về đích: LED chớp nhanh 5 Hz. Kẹt hẳn: LED nháy đôi. Bấm KEY để về trạng thái sẵn sàng (chạy lại).
 *
 * UART2 / BLE (115200): giao thức với web ở tools/race_web/README.md (lệnh ping, info, scan, race, go, stop, key,
 * keylong, ready, get; xe gửi CFG, NS, EV, SC, SCN, SYS). */
#ifndef APP_H
#define APP_H

void app_run(void); /* không trả về */

#endif /* APP_H */
