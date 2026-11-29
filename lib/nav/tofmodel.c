#include "tofmodel.h"

#include <math.h>

#include "gen/nav_data.h"
#include "gen/nav_params.h"

float tof_ray_off[NAV_TOF_RAYS];
static const float MOUNT[NAV_TOF_N][3] = NAV_TOF_MOUNT;

void tofmodel_init(void)
{
  for (int k = 0; k < NAV_TOF_RAYS; k++) tof_ray_off[k] = -NAV_TOF_FOV / 2 + NAV_TOF_FOV * k / (NAV_TOF_RAYS - 1);
}

void tof_sensor_pose(float x, float y, float th, int i, float *sx, float *sy, float *sa)
{
  float c = cosf(th), s = sinf(th);
  *sx = x + c * MOUNT[i][0] - s * MOUNT[i][1];
  *sy = y + s * MOUNT[i][0] + c * MOUNT[i][1];
  *sa = th + MOUNT[i][2];
}

/* Giao tia (o, d) với hình vuông tâm (cx, cy), nửa cạnh h. Trả về t >= 0 và pháp tuyến mặt đi vào, hoặc -1. */
static float ray_box(float ox, float oy, float dx, float dy, float cx, float cy, float h, float *nx, float *ny)
{
  float tmin = -NAV_INF, tmax = NAV_INF;
  *nx = *ny = 0;
  if (fabsf(dx) < 1e-9f) {
    if (ox < cx - h || ox > cx + h) return -1;
  } else {
    float t1 = (cx - h - ox) / dx, t2 = (cx + h - ox) / dx, n = -1;
    if (t1 > t2) {
      float t = t1;
      t1 = t2, t2 = t, n = 1;
    }
    tmin = t1, tmax = t2, *nx = n;
  }
  if (fabsf(dy) < 1e-9f) {
    if (oy < cy - h || oy > cy + h) return -1;
  } else {
    float t1 = (cy - h - oy) / dy, t2 = (cy + h - oy) / dy, n = -1;
    if (t1 > t2) {
      float t = t1;
      t1 = t2, t2 = t, n = 1;
    }
    if (t1 > tmin) tmin = t1, *nx = 0, *ny = n;
    if (t2 < tmax) tmax = t2;
  }
  if (tmin < 0 || tmax < tmin) return -1;
  return tmin;
}

/* Tia gần nhất trong số các box (box tĩnh có chỉ số 0..N-1, box thêm có chỉ số N). Trả về t, hoặc -1. */
static float raycast(float ox, float oy, float ang, const nav_xbox_t *xb, float max_r, int *idx, float *nx,
                     float *ny)
{
  float dx = cosf(ang), dy = sinf(ang), best = -1;
  const float h = NAV_BOX_HALF;
  for (int i = 0; i <= NAV_BOX_N; i++) {
    float cx, cy, hh = h;
    if (i < NAV_BOX_N) {
      cx = g_boxes[i][0], cy = g_boxes[i][1];
    } else {
      if (!xb || !xb->on) break;
      cx = xb->x, cy = xb->y, hh = xb->half;
    }
    float rx = cx - ox, ry = cy - oy;
    if (rx * dx + ry * dy < -hh * 1.5f || rx * rx + ry * ry > sqf(max_r + 1.5f * hh)) continue; /* loại nhanh */
    float bx, by, t = ray_box(ox, oy, dx, dy, cx, cy, hh, &bx, &by);
    if (t >= 0 && t <= max_r && (best < 0 || t < best)) {
      best = t;
      if (idx) *idx = i, *nx = bx, *ny = by;
    }
  }
  return best;
}

float tof_expected(float x, float y, float th, int i, const nav_xbox_t *xb, float max_r)
{
  float sx, sy, sa, best = -1;
  tof_sensor_pose(x, y, th, i, &sx, &sy, &sa);
  for (int k = 0; k < NAV_TOF_RAYS; k++) {
    float t = raycast(sx, sy, sa + tof_ray_off[k], xb, max_r, 0, 0, 0);
    if (t >= 0 && (best < 0 || t < best)) best = t;
  }
  return best;
}

float tof_expected_box(float x, float y, float th, int i, float max_r, int *box)
{
  float sx, sy, sa, best = -1, nx, ny;
  *box = -1;
  tof_sensor_pose(x, y, th, i, &sx, &sy, &sa);
  for (int k = 0; k < NAV_TOF_RAYS; k++) {
    int b;
    float t = raycast(sx, sy, sa + tof_ray_off[k], 0, max_r, &b, &nx, &ny);
    if (t >= 0 && (best < 0 || t < best)) best = t, *box = b;
  }
  return best;
}

float tof_ray_box(float ox, float oy, float a, float cx, float cy, float h)
{
  float nx, ny;
  return ray_box(ox, oy, cosf(a), sinf(a), cx, cy, h, &nx, &ny);
}

float tof_expected_wide(float x, float y, float th, int i, float widen, float max_r)
{
  enum { N = 9 };
  float sx, sy, sa, best = -1, half = NAV_TOF_FOV / 2 + widen;
  tof_sensor_pose(x, y, th, i, &sx, &sy, &sa);
  for (int k = 0; k < N; k++) {
    float t = raycast(sx, sy, sa - half + 2 * half * k / (N - 1), 0, max_r, 0, 0, 0);
    if (t >= 0 && (best < 0 || t < best)) best = t;
  }
  return best;
}

float tof_predict(float x, float y, float th, int i, float max_r, float max_inc)
{
  float sx, sy, sa, best = NAV_INF, fnx = 0, fny = 0;
  int face_box = -1;
  tof_sensor_pose(x, y, th, i, &sx, &sy, &sa);
  for (int k = 0; k < NAV_TOF_RAYS; k++) {
    int b;
    float nx, ny, t = raycast(sx, sy, sa + tof_ray_off[k], 0, max_r, &b, &nx, &ny);
    if (t < 0) return -1;
    if (face_box < 0) {
      face_box = b, fnx = nx, fny = ny;
    } else if (b != face_box || nx != fnx || ny != fny) {
      return -1; /* nón rơi trên 2 mặt / 2 box: số đo không mô hình được chính xác */
    }
    if (t < best) best = t;
  }
  float inc = acosf(fminf(1.0f, fabsf(cosf(sa) * fnx + sinf(sa) * fny)));
  return inc > max_inc ? -1 : best;
}
