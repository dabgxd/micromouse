#include "geom.h"

#include <math.h>

#include "gen/nav_data.h"
#include "gen/nav_params.h"
#include "nav_port.h"

#define PERIM_SPACING 10.0f /* mm giữa 2 điểm trên chu vi thân xe */
#define PERIM_MAX     64
#define N_CIRCLE      3

/* ---- map box tĩnh đang dùng ---- */
float g_boxes[NAV_BOX_N][2];
static int n_moved;
/* lưới ứng viên cho trường khoảng cách giải tích: mỗi ô CG_RES mm giữ tối đa CG_K box có thể là box gần nhất */
#define CG_STEP 10                         /* ô lưới ứng viên = 10 ô của bảng trường khoảng cách (100 mm) */
#define CG_RES  (CG_STEP * NAV_FIELD_RES)
#define CG_NX   (NAV_FIELD_NX / CG_STEP + 2)
#define CG_NY   (NAV_FIELD_NY / CG_STEP + 2)
#define CG_K   4
#define CG_NONE 0xFF
static uint8_t cand[CG_NY][CG_NX][CG_K];

static float perim[PERIM_MAX][2];
static int n_perim;
static float circ_x[N_CIRCLE], circ_r;

float wrap_pi(float a)
{
  if (a > NAV_PI || a < -NAV_PI) a = a - NAV_2PI * floorf((a + NAV_PI) / NAV_2PI);
  return a;
}

float box_sdf(float px, float py, float cx, float cy, float half)
{
  float qx = fabsf(px - cx) - half, qy = fabsf(py - cy) - half;
  float ox = qx > 0 ? qx : 0, oy = qy > 0 ? qy : 0;
  float in = qx > qy ? qx : qy;
  return sqrtf(ox * ox + oy * oy) + (in < 0 ? in : 0);
}

static float field_lookup(const int8_t *f, float x, float y)
{
  float gx = (x - NAV_FIELD_X0) / NAV_FIELD_RES, gy = (y - NAV_FIELD_Y0) / NAV_FIELD_RES;
  if (gx < 0 || gy < 0 || gx > NAV_FIELD_NX - 1 || gy > NAV_FIELD_NY - 1) return -1000.0f;
  int ix = (int)gx, iy = (int)gy;
  if (ix > NAV_FIELD_NX - 2) ix = NAV_FIELD_NX - 2;
  if (iy > NAV_FIELD_NY - 2) iy = NAV_FIELD_NY - 2;
  float fx = gx - ix, fy = gy - iy;
  const int8_t *r0 = f + iy * NAV_FIELD_NX + ix, *r1 = r0 + NAV_FIELD_NX;
  float a = r0[0] + fx * (r0[1] - r0[0]);
  float b = r1[0] + fx * (r1[1] - r1[0]);
  return (a + fy * (b - a)) * NAV_FIELD_UNIT;
}

/* Box i có thể là box gần nhất ở đâu đó trong ô (x0, y0)-(x0+CG_RES, y0+CG_RES) khi khoảng cách ngắn nhất của nó tới ô
 * không lớn hơn khoảng cách XA nhất của box tốt nhất (SDF của hình lồi là hàm lồi: lớn nhất ở một góc ô). */
static void build_candidates(void)
{
  const float h = NAV_BOX_HALF, r = CG_RES / 2;
  for (int iy = 0; iy < CG_NY; iy++)
    for (int ix = 0; ix < CG_NX; ix++) {
      float cx = NAV_FIELD_X0 + (ix + 0.5f) * CG_RES, cy = NAV_FIELD_Y0 + (iy + 0.5f) * CG_RES;
      float dmin[NAV_BOX_N], best_max = NAV_INF;
      for (int b = 0; b < NAV_BOX_N; b++) {
        float gx = fabsf(g_boxes[b][0] - cx) - h - r, gy = fabsf(g_boxes[b][1] - cy) - h - r;
        dmin[b] = sqrtf(sqf(gx > 0 ? gx : 0) + sqf(gy > 0 ? gy : 0));
        float dmax = -NAV_INF;
        for (int k = 0; k < 4; k++)
          dmax = fmaxf(dmax, box_sdf(cx + (k & 1 ? r : -r), cy + (k & 2 ? r : -r), g_boxes[b][0], g_boxes[b][1], h));
        if (dmax < best_max) best_max = dmax;
      }
      uint8_t *c = cand[iy][ix];
      for (int k = 0; k < CG_K; k++) c[k] = CG_NONE;
      for (int k = 0; k < CG_K; k++) { /* tối đa CG_K box có dmin nhỏ nhất trong số các box đủ điều kiện */
        int bi = -1;
        for (int b = 0; b < NAV_BOX_N; b++)
          if (dmin[b] <= best_max + 1e-3f && (bi < 0 || dmin[b] < dmin[bi])) bi = b;
        if (bi < 0) break;
        c[k] = (uint8_t)bi;
        dmin[bi] = NAV_INF;
      }
    }
}

static float field_box_live(float x, float y)
{
  float gx = (x - NAV_FIELD_X0) / NAV_FIELD_RES, gy = (y - NAV_FIELD_Y0) / NAV_FIELD_RES;
  if (gx < 0 || gy < 0 || gx > NAV_FIELD_NX - 1 || gy > NAV_FIELD_NY - 1) return -1000.0f; /* như bảng Flash */
  const uint8_t *c = cand[(int)((y - NAV_FIELD_Y0) / CG_RES)][(int)((x - NAV_FIELD_X0) / CG_RES)];
  float d = 127.0f * NAV_FIELD_UNIT; /* bão hoà như bảng Flash */
  for (int k = 0; k < CG_K && c[k] != CG_NONE; k++) {
    float e = box_sdf(x, y, g_boxes[c[k]][0], g_boxes[c[k]][1], NAV_BOX_HALF);
    if (e < d) d = e;
  }
  return d;
}

float field_box(float x, float y) { return n_moved ? field_box_live(x, y) : field_lookup(NAV_FIELD_BOX, x, y); }

void map_reset(void)
{
  for (int i = 0; i < NAV_BOX_N; i++) g_boxes[i][0] = NAV_BOXES[i][0], g_boxes[i][1] = NAV_BOXES[i][1];
  n_moved = 0;
}

int map_set_box(int i, float x, float y)
{
  if (i < 0 || i >= NAV_BOX_N || hypotf(x - NAV_BOXES[i][0], y - NAV_BOXES[i][1]) > MAP_MAX_SHIFT) return 0;
  for (int j = 0; j < NAV_BOX_N; j++) /* không chồng box khác (box đo lệch quá nhiều) */
    if (j != i && fabsf(x - g_boxes[j][0]) < 2 * NAV_BOX_HALF && fabsf(y - g_boxes[j][1]) < 2 * NAV_BOX_HALF) return 0;
  {
    NAV_CRIT_ENTER(); /* ngắt 1 kHz đọc g_boxes (mô hình ToF / EKF) khi xe đang chạy: ghi cả cặp toạ độ một lần */
    g_boxes[i][0] = x, g_boxes[i][1] = y;
    NAV_CRIT_EXIT();
  }
  n_moved = 0; /* phần dưới chỉ tầng nền dùng (trường khoảng cách) */
  for (int j = 0; j < NAV_BOX_N; j++)
    n_moved += hypotf(g_boxes[j][0] - NAV_BOXES[j][0], g_boxes[j][1] - NAV_BOXES[j][1]) > 0.5f;
  if (n_moved) build_candidates();
  return 1;
}

int map_moved_count(void) { return n_moved; }
float field_wall(float x, float y) { return field_lookup(NAV_FIELD_WALL, x, y); }

int in_rtiles(float x, float y)
{
  for (int i = 0; i < NAV_RTILE_N; i++)
    if (x >= NAV_RTILES[i][0] - 1e-3f && x <= NAV_RTILES[i][2] + 1e-3f && y >= NAV_RTILES[i][1] - 1e-3f &&
        y <= NAV_RTILES[i][3] + 1e-3f)
      return 1;
  return 0;
}

int rbox_fits(float x, float y)
{
  const float h = NAV_BOX_HALF;
  for (int sx = -1; sx <= 1; sx++)
    for (int sy = -1; sy <= 1; sy++)
      if (!in_rtiles(x + sx * h, y + sy * h)) return 0;
  for (int i = 0; i < NAV_BOX_N; i++)
    if (fabsf(x - g_boxes[i][0]) < 2 * h && fabsf(y - g_boxes[i][1]) < 2 * h) return 0;
  return 1;
}

int near_static_box(float x, float y, float margin)
{
  const float h = NAV_BOX_HALF + margin;
  for (int i = 0; i < NAV_BOX_N; i++)
    if (fabsf(x - g_boxes[i][0]) < h && fabsf(y - g_boxes[i][1]) < h) return 1;
  return 0;
}

void geom_init(void)
{
  map_reset(); /* bật nguồn: map chuẩn */
  const float c[4][2] = {{NAV_CAR_FRONT, NAV_CAR_HW},
                         {-NAV_CAR_REAR, NAV_CAR_HW},
                         {-NAV_CAR_REAR, -NAV_CAR_HW},
                         {NAV_CAR_FRONT, -NAV_CAR_HW}};
  n_perim = 0;
  for (int i = 0; i < 4; i++) {
    const float *a = c[i], *b = c[(i + 1) % 4];
    float len = hypotf(b[0] - a[0], b[1] - a[1]);
    int n = (int)ceilf(len / PERIM_SPACING);
    if (n < 2) n = 2;
    for (int k = 0; k < n && n_perim < PERIM_MAX; k++) {
      float t = (float)k / n;
      perim[n_perim][0] = a[0] + t * (b[0] - a[0]);
      perim[n_perim][1] = a[1] + t * (b[1] - a[1]);
      n_perim++;
    }
  }
  /* 3 hình tròn, mỗi hình phủ một phần ba chiều dài thân xe (bán kính = nửa đường chéo phần đó) */
  float len = NAV_CAR_FRONT + NAV_CAR_REAR, seg = len / N_CIRCLE;
  for (int i = 0; i < N_CIRCLE; i++) circ_x[i] = -NAV_CAR_REAR + seg * (i + 0.5f);
  circ_r = sqrtf(sqf(seg / 2) + sqf(NAV_CAR_HW));
}

static inline float xbox_d(const nav_xbox_t *xb, float px, float py)
{
  return (xb && xb->on) ? box_sdf(px, py, xb->x, xb->y, xb->half) : NAV_INF;
}

void body_clear_exact(float x, float y, float th, const nav_xbox_t *xb, float *d_box, float *d_wall)
{
  float c = cosf(th), s = sinf(th), db = NAV_INF, dw = NAV_INF;
  for (int i = 0; i < n_perim; i++) {
    float px = x + c * perim[i][0] - s * perim[i][1], py = y + s * perim[i][0] + c * perim[i][1];
    float b = field_box(px, py), e = xbox_d(xb, px, py), w = field_wall(px, py);
    if (e < b) b = e;
    if (b < db) db = b;
    if (w < dw) dw = w;
  }
  *d_box = db;
  *d_wall = dw;
}

void body_clear_fast(float x, float y, float th, const nav_xbox_t *xb, float *d_box, float *d_wall)
{
  float c = cosf(th), s = sinf(th), db = NAV_INF, dw = NAV_INF;
  for (int i = 0; i < N_CIRCLE; i++) {
    float px = x + c * circ_x[i], py = y + s * circ_x[i];
    float b = field_box(px, py), e = xbox_d(xb, px, py), w = field_wall(px, py);
    if (e < b) b = e;
    if (b < db) db = b;
    if (w < dw) dw = w;
  }
  *d_box = db - circ_r;
  *d_wall = dw - circ_r;
}

float body_clear_xbox(float x, float y, float th, const nav_xbox_t *xb)
{
  if (!xb || !xb->on) return NAV_INF;
  float c = cosf(th), s = sinf(th), d = NAV_INF;
  for (int i = 0; i < n_perim; i++) {
    float e = box_sdf(x + c * perim[i][0] - s * perim[i][1], y + s * perim[i][0] + c * perim[i][1], xb->x, xb->y,
                      xb->half);
    if (e < d) d = e;
  }
  return d;
}

void body_corners(float x, float y, float th, float out[4][2])
{
  const float c4[4][2] = {{NAV_CAR_FRONT, NAV_CAR_HW},
                          {-NAV_CAR_REAR, NAV_CAR_HW},
                          {-NAV_CAR_REAR, -NAV_CAR_HW},
                          {NAV_CAR_FRONT, -NAV_CAR_HW}};
  float c = cosf(th), s = sinf(th);
  for (int i = 0; i < 4; i++) {
    out[i][0] = x + c * c4[i][0] - s * c4[i][1];
    out[i][1] = y + s * c4[i][0] + c * c4[i][1];
  }
}
