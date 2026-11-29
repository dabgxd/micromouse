#include "smooth.h"

#include <math.h>
#include <string.h>

#include "astar.h"
#include "gen/nav_params.h"
#include "scratch.h"

#define ITERS     150
#define FD_H      0.05f /* mm: bước sai phân tính gradient */
#define MAX_MOVE  3.0f  /* mm: mỗi lần lặp một điểm dịch tối đa chừng này */

/* Mảng làm việc nằm trong vùng nháp dùng chung (scratch.h), chỉ hợp lệ trong một lần gọi smooth_path. */
typedef struct {
  float P0[SM_MAX][2], P[SM_MAX][2], Q[SM_MAX][2], G[SM_MAX][2];
  float cum[AS_PATH_MAX + 4];
} sm_ws_t;
_Static_assert(sizeof(sm_ws_t) <= NAV_SCRATCH_BYTES, "vùng nháp nhỏ hơn bộ nhớ làm việc của smooth");
static sm_ws_t *SW;
static int n;
static float w_soft = NAV_SM_W_SOFT;

/* Lấy mẫu lại đường gấp khúc thành n điểm cách đều. */
static int resample(const float (*in)[2], int n_in, float spacing, float (*out)[2])
{
  float *cum = SW->cum;
  if (n_in > AS_PATH_MAX + 4) n_in = AS_PATH_MAX + 4;
  cum[0] = 0;
  for (int i = 1; i < n_in; i++) cum[i] = cum[i - 1] + hypotf(in[i][0] - in[i - 1][0], in[i][1] - in[i - 1][1]);
  float L = cum[n_in - 1];
  int m = (int)lroundf(L / spacing) + 1;
  if (m < 3) m = 3;
  if (m > SM_MAX) m = SM_MAX;
  int j = 0;
  for (int i = 0; i < m; i++) {
    float s = L * i / (m - 1);
    while (j < n_in - 2 && cum[j + 1] < s) j++;
    float seg = cum[j + 1] - cum[j], f = seg > 1e-6f ? (s - cum[j]) / seg : 0;
    f = clampf(f, 0, 1);
    out[i][0] = in[j][0] + f * (in[j + 1][0] - in[j][0]);
    out[i][1] = in[j][1] + f * (in[j + 1][1] - in[j][1]);
  }
  return m;
}

static inline float pos2(float v) { return v > 0 ? v * v : 0; }

/* Chi phí gắn với điểm j (phụ thuộc các điểm j-1..j+1). */
static float term(const float (*P)[2], int j, const nav_xbox_t *xb)
{
  const float sp = NAV_SM_SPACING, kmax = 1.0f / NAV_R_MIN;
  float t = 0;
  if (j > 0 && j < n - 1) {
    float lx = P[j + 1][0] - 2 * P[j][0] + P[j - 1][0], ly = P[j + 1][1] - 2 * P[j][1] + P[j - 1][1];
    t += NAV_SM_W_SMOOTH * (lx * lx + ly * ly) / (sp * sp);
    /* độ cong qua 3 điểm (Menger) */
    float ax = P[j][0] - P[j - 1][0], ay = P[j][1] - P[j - 1][1], bx = P[j + 1][0] - P[j][0], by = P[j + 1][1] - P[j][1];
    float den = hypotf(ax, ay) * hypotf(bx, by) * hypotf(P[j + 1][0] - P[j - 1][0], P[j + 1][1] - P[j - 1][1]);
    float k = den > 1e-9f ? fabsf(2 * (ax * by - ay * bx) / den) : 0;
    t += NAV_SM_W_CURV * pos2((k - 0.8f * kmax) / kmax);
  }
  int a = j > 0 ? j - 1 : 0, b = j < n - 1 ? j + 1 : n - 1;
  float th = atan2f(P[b][1] - P[a][1], P[b][0] - P[a][0]), db, dw;
  body_clear_fast(P[j][0], P[j][1], th, xb, &db, &dw);
  t += w_soft * pos2((NAV_BOX_SOFT - db) / NAV_BOX_SOFT) + NAV_SM_W_HARD * pos2((NAV_BOX_HARD + 5 - db) / 10);
  t += w_soft * pos2((NAV_WALL_SOFT - dw) / NAV_WALL_SOFT) + NAV_SM_W_HARD * pos2((NAV_WALL_HARD + 5 - dw) / 10);
  t += NAV_SM_W_DEV * (sqf(P[j][0] - SW->P0[j][0]) + sqf(P[j][1] - SW->P0[j][1]));
  return t;
}

static float total(const float (*P)[2], const nav_xbox_t *xb)
{
  float s = 0;
  for (int j = 0; j < n; j++) s += term(P, j, xb);
  return s;
}

static int smooth_run(const float (*in)[2], int n_in, const nav_xbox_t *xb, float (*out)[2])
{
  float(*P)[2] = SW->P, (*Q)[2] = SW->Q, (*G)[2] = SW->G;
  n = resample(in, n_in, NAV_SM_SPACING, SW->P0);
  memcpy(P, SW->P0, sizeof(float) * 2 * n);
  if (n < 5) { /* quá ngắn để có điểm tự do */
    memcpy(out, P, sizeof(float) * 2 * n);
    return n;
  }
  float F = total((const float (*)[2])P, xb), alpha = 1.0f;
  for (int it = 0; it < ITERS; it++) {
    /* gradient sai phân: dịch điểm i chỉ ảnh hưởng chi phí của các điểm i-1..i+1 */
    float g2 = 0;
    memset(G, 0, sizeof(float) * 2 * n);
    for (int i = 2; i < n - 2; i++)
      for (int d = 0; d < 2; d++) {
        float base = term((const float (*)[2])P, i - 1, xb) + term((const float (*)[2])P, i, xb) +
                     term((const float (*)[2])P, i + 1, xb);
        float keep = P[i][d];
        P[i][d] = keep + FD_H;
        float pert = term((const float (*)[2])P, i - 1, xb) + term((const float (*)[2])P, i, xb) +
                     term((const float (*)[2])P, i + 1, xb);
        P[i][d] = keep;
        G[i][d] = (pert - base) / FD_H;
        g2 += G[i][d] * G[i][d];
      }
    if (g2 < 1e-10f) break;
    /* line search Armijo, giới hạn độ dịch mỗi bước */
    int accepted = 0;
    for (int tries = 0; tries < 12; tries++) {
      float gmax = 0;
      for (int i = 2; i < n - 2; i++) gmax = fmaxf(gmax, hypotf(G[i][0], G[i][1]) * alpha);
      float sc = gmax > MAX_MOVE ? MAX_MOVE / gmax : 1.0f;
      memcpy(Q, P, sizeof(float) * 2 * n);
      for (int i = 2; i < n - 2; i++) Q[i][0] -= alpha * sc * G[i][0], Q[i][1] -= alpha * sc * G[i][1];
      float Fq = total((const float (*)[2])Q, xb);
      if (Fq < F - 1e-4f * alpha * sc * g2) {
        memcpy(P, Q, sizeof(float) * 2 * n);
        F = Fq;
        alpha *= 1.5f;
        accepted = 1;
        break;
      }
      alpha *= 0.4f;
    }
    if (!accepted) break;
  }
  memcpy(out, P, sizeof(float) * 2 * n);
  return n;
}

int smooth_path(const float (*in)[2], int n_in, const nav_xbox_t *xb, float soft_gain, float (*out)[2])
{
  if (n_in < 2) return 0;
  w_soft = NAV_SM_W_SOFT * soft_gain;
  SW = (sm_ws_t *)scratch_take(SCR_SMOOTH);
  int r = smooth_run(in, n_in, xb, out);
  SW = NULL;
  scratch_release(SCR_SMOOTH);
  return r;
}
