/* Dãy 5 cảm biến khoảng cách VL53L0X trên I2C1 (SCL PB8, SDA PB9).
 * Cả 5 cảm biến khởi động ở cùng địa chỉ 0x29, nên được bật lần lượt bằng chân XSHUT
 * và gán địa chỉ riêng 0x30..0x34 theo thứ tự L90, L45, M0, R45, R90. */
#ifndef TOF_H
#define TOF_H

#include <stdint.h>

#define TOF_COUNT     5
#define TOF_ADDR_BASE 0x30

enum { TOF_L90, TOF_L45, TOF_M0, TOF_R45, TOF_R90 };
extern const char *const TOF_NAME[TOF_COUNT];

/* Gọi sau khi khởi tạo xong mỗi cảm biến (để báo tiến độ ra ngoài). */
typedef void (*tof_init_cb)(int idx, uint8_t addr, int ok);

int tof_init_all(tof_init_cb cb); /* chặn ~0,5 s; trả về mặt nạ bit các cảm biến chạy được */
/* Không chặn: mỗi lần hỏi tối đa 1 cảm biến (lần lượt vòng tròn, bỏ qua cảm biến chưa tới chu kỳ đo).
 * Trả về chỉ số cảm biến vừa có số đo mới, -1 nếu không có. Bus I2C1 treo -> tự gỡ ngay; gỡ không được thì thưa
 * lần thử ra để không chiếm CPU. Có thể gọi trong ngắt (chỉ hàm này dùng I2C1 sau khi khởi tạo). */
int tof_poll_one(void);
int16_t tof_mm(int idx);          /* số đo mới nhất (mm), -1 = ngoài tầm / chưa có */
uint32_t tof_seq(int idx);        /* tăng 1 mỗi khi cảm biến idx có số đo mới */
int tof_ready_mask(void);
uint32_t tof_recover_count(void); /* số lần đã gỡ treo bus I2C1 */
int tof_stale_mask(uint32_t max_age_ms); /* bit i = cảm biến i không chạy / không có số đo mới quá max_age_ms */

#endif /* TOF_H */
