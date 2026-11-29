/* Thông số cơ khí và hằng số dùng chung cho firmware test (hwtest) và code chính.
 * Các giá trị đo trên xe thật bằng tools/hwtest_web; đo lại thì sửa ở đây.
 * Lưu ý: đoạn mã C web xuất ra chỉ dán thay vào phần "Thông số đo", KHÔNG thay cả file. */
#ifndef ROBOT_CONFIG_H
#define ROBOT_CONFIG_H

/* Chỉ số bánh / động cơ / encoder */
enum { SIDE_L = 0, SIDE_R = 1 };

#define CTRL_DT_S 0.001f /* chu kỳ vòng điều khiển (1 kHz) */

/* ===== Thông số đo bằng tools/hwtest_web – 14:52:34 6/11/2026 ===== */
#define ENC_CPR_WHEEL 1400.0f /* xung (đếm x4) trên 1 vòng bánh */
#define WHEEL_CIRC_MM 140.00f /* chu vi bánh (mm) */
#define TRACK_MM      68.0f   /* khoảng cách tâm 2 bánh (mm) */

/* PID bánh xe (pid_gains) */
#define PID_KP 0.400f
#define PID_KI 2.400f /* 3,0 đo bằng web test, giảm 20 % vì xe chạy thật hơi overshoot (2026-11-26) */
#define PID_KD 0.0200f

/* Bù trước (ff_model): PWM = dead + v / kv; stat = PWM khởi động khi bánh đứng yên */
#define FF_DEAD_L 1.943f
#define FF_KV_L   91.410f
#define FF_DEAD_R 1.535f
#define FF_KV_R   90.933f
#define FF_STAT_L 9.000f
#define FF_STAT_R 10.000f

/* MPU */
#define GYRO_SCALE 1.00000f

/* ToF: mm_thật = gain * mm_đo + off   (L90, L45, M0, R45, R90) */
#define TOF_GAIN {1.0368f, 1.0398f, 1.0544f, 0.9565f, 1.1352f}
#define TOF_OFF  {-8.4f, -42.6f, -30.1f, 4.2f, -50.6f}

/* Chạy thẳng / quay tại chỗ */
#define ST_KH   30.0f
#define ST_KG   3.0f
#define ST_KC   0.2f
#define ROT_KT  8.0f
#define ROT_KTD 0.5f
/* ===== hết phần thông số đo ===== */

#define MM_PER_COUNT (WHEEL_CIRC_MM / ENC_CPR_WHEEL)

#endif /* ROBOT_CONFIG_H */
