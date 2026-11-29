/* EKF định vị 5 trạng thái: x (mm), y (mm), th (rad), ks, kg.
 *   ks: hệ số quãng đường (quãng thật = ks * quãng tính từ encoder) - bù chu vi bánh / số xung khai báo sai
 *   kg: hệ số gyro (góc thật = kg * góc gyro) - bù GYRO_SCALE chưa hiệu chuẩn
 *   dự đoán : quãng đường từ encoder + góc quay từ gyro (1 kHz), đã nhân ks / kg
 *   cập nhật: số đo ToF đối chiếu box tĩnh đã biết, chỉ khi cả nón rơi trên cùng một mặt box (mô hình được
 *             chính xác); lọc số đo lạ bằng khoảng cách Mahalanobis (gate chi²). ks / kg được sửa qua tương quan
 *             với vị trí / hướng (sai số dọc đường tăng theo quãng đã đi, sai hướng tăng theo góc đã quay).
 * ks / kg học được giữ qua các lượt (ekf_reset chỉ đặt lại vị trí), nên lượt quét map cũng là lượt "hiệu chỉnh". */
#ifndef NAV_EKF_H
#define NAV_EKF_H

#include "nav_types.h"

#define EKF_N 5
enum { EKF_X = 0, EKF_Y, EKF_TH, EKF_KS, EKF_KG };

typedef struct {
  float x[EKF_N];
  float P[EKF_N][EKF_N]; /* hiệp phương sai */
} ekf_t;

enum { EKF_NONE = 0, EKF_ACCEPT, EKF_REJECT };

/* Khởi tạo hẳn (lúc bật nguồn): ks = kg = 1 với độ bất định ban đầu. */
void ekf_init(ekf_t *e, nav_pose_t p0, float sigma_xy, float sigma_th);
/* Đặt lại vị trí (xuất phát / chạy tiếp sau chỉnh xe): GIỮ ks, kg đã học (độ bất định của chúng không nhỏ hơn mức
 * sàn, để lượt sau vẫn học tiếp được). */
void ekf_reset(ekf_t *e, nav_pose_t p0, float sigma_xy, float sigma_th);
void ekf_predict(ekf_t *e, float ds, float dth, float dt);
/* Cập nhật bằng số đo r (mm) của cảm biến i. back (có thể NULL): số đo được lấy ở pose = trạng thái - back
 * (dx, dy, dth: quãng xe đã đi trong thời gian trễ của cảm biến); dự đoán tính tại pose đó. innov (có thể NULL) =
 * r - dự đoán. */
int ekf_update_tof(ekf_t *e, int i, float r, const float back[3], float *innov);
static inline nav_pose_t ekf_pose(const ekf_t *e) { return (nav_pose_t){e->x[0], e->x[1], e->x[2]}; }

#endif /* NAV_EKF_H */
