#include "ekf.h"

#include <math.h>
#include <string.h>

#include "gen/nav_params.h"
#include "geom.h"
#include "tofmodel.h"

/* Hệ số quãng đường / gyro (trạng thái 4, 5): độ lệch chuẩn ban đầu, mức sàn khi sang lượt mới, trôi chậm theo quãng
 * / góc (cho phép thay đổi nhẹ khi pin yếu, bánh mòn...), và giới hạn (ngoài khoảng này là lỗi cấu hình, không học). */
#define KS_SIGMA0   0.05f   /* chu vi bánh khai báo sai tới ~5 % */
#define KG_SIGMA0   0.03f   /* MPU6050 sai tỉ lệ ~3 % khi chưa hiệu chuẩn */
#define K_SIGMA_MIN 0.008f
#define KS_WALK     0.003f  /* / sqrt(m) */
#define KG_WALK     0.002f  /* / sqrt(rad) */
#define KS_MIN 0.85f
#define KS_MAX 1.15f
#define KG_MIN 0.90f
#define KG_MAX 1.10f

/* Độ bất định vị trí box tĩnh (mm): box thật đặt lệch map vài mm (dung sai đặt box / sai số đo của lượt quét) -> cộng
 * vào nhiễu đo, để EKF không tin một box lệch hơn mức đó và kéo vị trí xe theo nó. */
float ekf_map_sigma = 10.0f;

static void symmetrize(float P[EKF_N][EKF_N])
{
  for (int i = 0; i < EKF_N; i++)
    for (int j = i + 1; j < EKF_N; j++) P[i][j] = P[j][i] = 0.5f * (P[i][j] + P[j][i]);
}

static void set_pose(ekf_t *e, nav_pose_t p0, float sigma_xy, float sigma_th)
{
  e->x[EKF_X] = p0.x, e->x[EKF_Y] = p0.y, e->x[EKF_TH] = wrap_pi(p0.th);
  for (int i = 0; i < 3; i++)
    for (int j = 0; j < EKF_N; j++) e->P[i][j] = e->P[j][i] = 0;
  e->P[EKF_X][EKF_X] = e->P[EKF_Y][EKF_Y] = sigma_xy * sigma_xy;
  e->P[EKF_TH][EKF_TH] = sigma_th * sigma_th;
}

void ekf_init(ekf_t *e, nav_pose_t p0, float sigma_xy, float sigma_th)
{
  memset(e, 0, sizeof *e);
  e->x[EKF_KS] = e->x[EKF_KG] = 1.0f;
  e->P[EKF_KS][EKF_KS] = sqf(KS_SIGMA0);
  e->P[EKF_KG][EKF_KG] = sqf(KG_SIGMA0);
  set_pose(e, p0, sigma_xy, sigma_th);
}

void ekf_reset(ekf_t *e, nav_pose_t p0, float sigma_xy, float sigma_th)
{
  set_pose(e, p0, sigma_xy, sigma_th);
  for (int k = EKF_KS; k <= EKF_KG; k++)
    if (e->P[k][k] < sqf(K_SIGMA_MIN)) e->P[k][k] = sqf(K_SIGMA_MIN);
}

void ekf_predict(ekf_t *e, float ds_raw, float dth_raw, float dt)
{
  const float ks = e->x[EKF_KS], kg = e->x[EKF_KG];
  const float ds = ks * ds_raw, dth = kg * dth_raw;
  float thm = e->x[EKF_TH] + dth / 2, c = cosf(thm), s = sinf(thm);
  e->x[EKF_X] += ds * c;
  e->x[EKF_Y] += ds * s;
  e->x[EKF_TH] = wrap_pi(e->x[EKF_TH] + dth);

  /* F = d(trạng thái mới)/d(trạng thái cũ); G = d(trạng thái mới)/d(ds_raw, dth_raw) */
  float F[EKF_N][EKF_N] = {{0}};
  for (int i = 0; i < EKF_N; i++) F[i][i] = 1;
  F[EKF_X][EKF_TH] = -ds * s, F[EKF_X][EKF_KS] = ds_raw * c, F[EKF_X][EKF_KG] = -ds * s * dth_raw / 2;
  F[EKF_Y][EKF_TH] = ds * c, F[EKF_Y][EKF_KS] = ds_raw * s, F[EKF_Y][EKF_KG] = ds * c * dth_raw / 2;
  F[EKF_TH][EKF_KG] = dth_raw;
  const float G[3][2] = {{ks * c, -0.5f * ds * s * kg}, {ks * s, 0.5f * ds * c * kg}, {0, kg}};
  float sd = NAV_Q_DIST_REL * fabsf(ds) + 1e-3f;
  /* Sai số hệ số gyro còn lại (ngoài phần kg đã mô hình) tăng theo |dth|, chuẩn hoá để sau khi quay pi/2 thì
   * sigma = q*pi/2. */
  float var_th = sqf(NAV_Q_GYRO * dt) + sqf(NAV_Q_GYRO_SCALE) * fabsf(dth) * (NAV_PI / 2);
  const float Q[2] = {sd * sd, var_th};

  float FP[EKF_N][EKF_N], P[EKF_N][EKF_N];
  for (int i = 0; i < EKF_N; i++)
    for (int j = 0; j < EKF_N; j++) {
      float a = 0;
      for (int k = 0; k < EKF_N; k++) a += F[i][k] * e->P[k][j];
      FP[i][j] = a;
    }
  for (int i = 0; i < EKF_N; i++)
    for (int j = 0; j < EKF_N; j++) {
      float a = 0;
      for (int k = 0; k < EKF_N; k++) a += FP[i][k] * F[j][k];
      if (i < 3 && j < 3) a += G[i][0] * Q[0] * G[j][0] + G[i][1] * Q[1] * G[j][1];
      P[i][j] = a;
    }
  P[EKF_KS][EKF_KS] += sqf(KS_WALK) * fabsf(ds) * 1e-3f;
  P[EKF_KG][EKF_KG] += sqf(KG_WALK) * fabsf(dth);
  memcpy(e->P, P, sizeof P);
  symmetrize(e->P);
}

int ekf_update_tof(ekf_t *e, int i, float r, const float back[3], float *innov)
{
  /* pose lúc đo (trễ cảm biến); đạo hàm theo trạng thái hiện tại = đạo hàm tại pose đó (back gần như hằng) */
  const float m[3] = {e->x[0] - (back ? back[0] : 0), e->x[1] - (back ? back[1] : 0), e->x[2] - (back ? back[2] : 0)};
  float h0 = tof_predict(m[0], m[1], m[2], i, NAV_EKF_MAX_RANGE, NAV_EKF_MAX_INC);
  if (h0 < 0) return EKF_NONE;
  /* Jacobian bằng sai phân (mô hình raycast không có đạo hàm giải tích gọn); số đo không phụ thuộc ks, kg */
  float H[EKF_N] = {0};
  const float eps[3] = {1.0f, 1.0f, 1e-3f};
  for (int k = 0; k < 3; k++) {
    float xp[3] = {m[0], m[1], m[2]};
    xp[k] += eps[k];
    float p = tof_predict(xp[0], xp[1], xp[2], i, NAV_EKF_MAX_RANGE + 50, NAV_EKF_MAX_INC + 0.1f);
    if (p < 0) return EKF_NONE;
    H[k] = (p - h0) / eps[k];
  }
  float R = sqf(NAV_TOF_SIGMA_REL * h0 + NAV_TOF_SIGMA_MM) + sqf(ekf_map_sigma);
  float PH[EKF_N];
  for (int a = 0; a < EKF_N; a++) PH[a] = e->P[a][0] * H[0] + e->P[a][1] * H[1] + e->P[a][2] * H[2];
  float S = H[0] * PH[0] + H[1] * PH[1] + H[2] * PH[2] + R;
  float y = r - h0;
  if (innov) *innov = y;
  if (y * y / S > NAV_GATE_CHI2) return EKF_REJECT;

  float K[EKF_N];
  for (int a = 0; a < EKF_N; a++) K[a] = PH[a] / S;
  for (int a = 0; a < EKF_N; a++) e->x[a] += K[a] * y;
  e->x[EKF_TH] = wrap_pi(e->x[EKF_TH]);
  e->x[EKF_KS] = clampf(e->x[EKF_KS], KS_MIN, KS_MAX);
  e->x[EKF_KG] = clampf(e->x[EKF_KG], KG_MIN, KG_MAX);
  /* Dạng Joseph: P = (I-KH) P (I-KH)^T + K R K^T (ổn định số với float) */
  float A[EKF_N][EKF_N], AP[EKF_N][EKF_N];
  for (int a = 0; a < EKF_N; a++)
    for (int b = 0; b < EKF_N; b++) A[a][b] = (a == b ? 1.0f : 0.0f) - K[a] * H[b];
  for (int a = 0; a < EKF_N; a++)
    for (int b = 0; b < EKF_N; b++) {
      float v = 0;
      for (int k = 0; k < EKF_N; k++) v += A[a][k] * e->P[k][b];
      AP[a][b] = v;
    }
  for (int a = 0; a < EKF_N; a++)
    for (int b = 0; b < EKF_N; b++) {
      float v = K[a] * R * K[b];
      for (int k = 0; k < EKF_N; k++) v += AP[a][k] * A[b][k];
      e->P[a][b] = v;
    }
  symmetrize(e->P);
  return EKF_ACCEPT;
}
