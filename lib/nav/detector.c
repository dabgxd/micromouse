#include "detector.h"

#include <math.h>
#include <string.h>

#include "gen/nav_data.h"
#include "gen/nav_params.h"
#include "scratch.h"

#define READS_MAX   48   /* số đo bất thường chưa thuộc box nào (trong cửa sổ 2*decay) */
#define CLUSTER_MAX 24   /* số đo gần nhất của box đang theo dõi dùng để khớp */
#define FIT_TOL     8.0f /* mm: điểm "trống" được phép lấn vào box chừng này (sai số đo) */
#define FIT_CAP     (40.0f * 40.0f)
#define COARSE_SPAN 160.0f
#define COARSE_STEP 20.0f
#define FINE_SPAN   15.0f
#define FINE_STEP   3.0f
#define NEAR_MM     (1.5f * 2 * NAV_BOX_HALF) /* hai số đo cùng một box nếu tâm cách < 1.5 cạnh box */
#define FIT_MIN_DT  0.1f                      /* khớp lại tối đa 10 lần/giây */
#ifndef DET_ANG_MIN
#define DET_ANG_MIN DEG2RAD(15.0f)            /* box mới: số đo từ >= 2 hướng lệch nhau chừng này (xem det_add) */
#endif

static const float FREE_F[3] = {0.3f, 0.6f, 0.85f};

typedef struct {
  float ox, oy, r, t, cx, cy;
  float d[NAV_TOF_RAYS][2]; /* hướng từng tia */
} read_t;

static read_t reads[READS_MAX];
static int n_reads;
static read_t cluster[CLUSTER_MAX];
static int n_cluster, cl_head, cl_total; /* vòng tròn: giữ CLUSTER_MAX số đo mới nhất; cl_total = tổng đã thêm */
static det_est_t est;
static float t_fit = -1e9f;

void det_reset(void)
{
  n_reads = n_cluster = cl_head = cl_total = 0;
  memset(&est, 0, sizeof est);
  t_fit = -1e9f;
}

det_est_t det_estimate(void) { return est; }

float det_uncertainty(void)
{
  if (!est.valid) return 0;
  int n = cl_total > 1 ? cl_total : 1;
  return fminf(NAV_DET_INFLATE_MAX, est.spread + NAV_DET_INFLATE_K / sqrtf((float)n));
}

static void cluster_push(const read_t *r)
{
  cluster[cl_head] = *r;
  cl_head = (cl_head + 1) % CLUSTER_MAX;
  if (n_cluster < CLUSTER_MAX) n_cluster++;
  cl_total++;
}

/* Điểm hợp lệ để là mặt box ngẫu nhiên: trong ô 4/5, không nằm (sát) box tĩnh (do sai số định vị). */
static int plausible(float px, float py) { return in_rtiles(px, py) && !near_static_box(px, py, 20.0f); }

/* Chi phí khớp của một số đo với box tâm (cx, cy). */
static float read_cost(const read_t *q, float cx, float cy)
{
  const float h = NAV_BOX_HALF;
  float dmin = NAV_INF, pen = 0;
  for (int k = 0; k < NAV_TOF_RAYS; k++) {
    float dx = q->d[k][0], dy = q->d[k][1];
    float d = box_sdf(q->ox + q->r * dx, q->oy + q->r * dy, cx, cy, h);
    if (d < dmin) dmin = d;
    if (-d - FIT_TOL > 0) pen += sqf(-d - FIT_TOL);
    for (int f = 0; f < 3; f++) {
      float df = box_sdf(q->ox + FREE_F[f] * q->r * dx, q->oy + FREE_F[f] * q->r * dy, cx, cy, h);
      if (-df - FIT_TOL > 0) pen += sqf(-df - FIT_TOL);
    }
  }
  float c = dmin * dmin + 4 * pen;
  return c < FIT_CAP ? c : FIT_CAP;
}

static float total_cost(const read_t *const *rs, int n, float cx, float cy)
{
  if (!rbox_fits(cx, cy)) return NAV_INF;
  float s = 0;
  for (int i = 0; i < n; i++) s += read_cost(rs[i], cx, cy);
  return s;
}

/* Khớp hình vuông: tìm thô (lưới COARSE_STEP) rồi tinh chỉnh (FINE_STEP). Trả về 0 nếu không có tâm hợp lệ. */
enum { NC = (int)(2 * COARSE_SPAN / COARSE_STEP) + 1 };
_Static_assert(sizeof(float) * NC * NC <= NAV_SCRATCH_BYTES, "vùng nháp nhỏ hơn bảng chi phí khớp box");

static int fit_run(float *cost, const read_t *const *rs, int n, float gx, float gy, float *ox, float *oy, float *spread)
{
  float best = NAV_INF;
  int bi = -1;
  for (int a = 0; a < NC; a++)
    for (int b = 0; b < NC; b++) {
      float c = total_cost(rs, n, gx - COARSE_SPAN + a * COARSE_STEP, gy - COARSE_SPAN + b * COARSE_STEP);
      cost[a * NC + b] = c;
      if (c < best) best = c, bi = a * NC + b;
    }
  if (bi < 0) return 0;
  float bx = gx - COARSE_SPAN + (bi / NC) * COARSE_STEP, by = gy - COARSE_SPAN + (bi % NC) * COARSE_STEP;
  float lim = best + n * 36.0f, sp = 0; /* các tâm gần tối ưu (mỗi số đo lệch thêm <= 6 mm) */
  for (int i = 0; i < NC * NC; i++)
    if (cost[i] <= lim) {
      float d = hypotf(gx - COARSE_SPAN + (i / NC) * COARSE_STEP - bx, gy - COARSE_SPAN + (i % NC) * COARSE_STEP - by);
      if (d > sp) sp = d;
    }
  float fb = NAV_INF, fx = bx, fy = by;
  for (float a = -FINE_SPAN; a <= FINE_SPAN + 1e-3f; a += FINE_STEP)
    for (float b = -FINE_SPAN; b <= FINE_SPAN + 1e-3f; b += FINE_STEP) {
      float c = total_cost(rs, n, bx + a, by + b);
      if (c < fb) fb = c, fx = bx + a, fy = by + b;
    }
  *ox = fx, *oy = fy, *spread = sp;
  return 1;
}

/* Bảng chi phí lưới thô nằm trong vùng nháp dùng chung (scratch.h). */
static int fit(const read_t *const *rs, int n, float gx, float gy, float *ox, float *oy, float *spread)
{
  float *cost = (float *)scratch_take(SCR_DETECT);
  int r = fit_run(cost, rs, n, gx, gy, ox, oy, spread);
  scratch_release(SCR_DETECT);
  return r;
}

static int fit_cluster(float *x, float *y, float *sp)
{
  const read_t *rs[CLUSTER_MAX];
  for (int i = 0; i < n_cluster; i++) rs[i] = &cluster[i];
  return fit(rs, n_cluster, est.x, est.y, x, y, sp);
}

int det_add(float sx, float sy, float sa, float r, float t)
{
  read_t q = {.ox = sx, .oy = sy, .r = r, .t = t};
  float cx = 0, cy = 0;
  int n_ok = 0;
  for (int k = 0; k < NAV_TOF_RAYS; k++) {
    float a = sa + tof_ray_off[k];
    q.d[k][0] = cosf(a), q.d[k][1] = sinf(a);
    float px = sx + (r + 25) * q.d[k][0], py = sy + (r + 25) * q.d[k][1]; /* điểm hơi sâu sau mặt đo */
    if (plausible(px, py)) cx += px, cy += py, n_ok++;
  }
  if (!n_ok) return DET_NONE;
  q.cx = cx / n_ok, q.cy = cy / n_ok;

  /* 1. Số đo của box đang theo dõi: tinh chỉnh ước lượng */
  if (est.valid && hypotf(q.cx - est.x, q.cy - est.y) < NEAR_MM) {
    cluster_push(&q);
    est.n = cl_total;
    if (t - t_fit < FIT_MIN_DT) return DET_NONE;
    t_fit = t;
    float x, y, sp;
    if (fit_cluster(&x, &y, &sp) && sp <= fmaxf(NAV_DET_MAX_SPREAD, est.spread)) {
      est.x = x, est.y = y, est.spread = sp;
      return DET_UPDATE;
    }
    return DET_NONE;
  }

  /* 2. Số đo ở chỗ khác. Box đã được xác nhận bằng nhiều số đo thì khoá: cụm khác là nhiễu. */
  if (est.valid && cl_total >= NAV_DET_LOCK_READS) return DET_NONE;
  int w = 0; /* bỏ số đo quá cũ */
  for (int i = 0; i < n_reads; i++)
    if (t - reads[i].t < 2 * NAV_DET_DECAY_S) reads[w++] = reads[i];
  n_reads = w;
  if (n_reads == READS_MAX) { /* đầy: bỏ số đo cũ nhất */
    memmove(reads, reads + 1, (READS_MAX - 1) * sizeof reads[0]);
    n_reads--;
  }
  reads[n_reads++] = q;

  const read_t *near[READS_MAX];
  int nn = 0;
  float mx = 0, my = 0, ox0 = NAV_INF, ox1 = -NAV_INF, oy0 = NAV_INF, oy1 = -NAV_INF;
  for (int i = 0; i < n_reads; i++) {
    const read_t *p = &reads[i];
    if (hypotf(p->cx - q.cx, p->cy - q.cy) >= NEAR_MM) continue;
    near[nn++] = p;
    mx += p->cx, my += p->cy;
    ox0 = fminf(ox0, p->ox), ox1 = fmaxf(ox1, p->ox), oy0 = fminf(oy0, p->oy), oy1 = fmaxf(oy1, p->oy);
  }
  float baseline = nn > 1 ? fmaxf(ox1 - ox0, oy1 - oy0) : 0; /* phải nhìn từ >= 2 vị trí khác nhau */
  int need = NAV_DET_HIT * (est.valid ? 2 : 1); /* thay ước lượng cũ cần nhiều bằng chứng hơn */
  if (nn < need || baseline < 20) return DET_NONE;
  /* Nhìn từ >= 2 hướng (khác cảm biến / khác góc >= DET_ANG_MIN): một hướng chỉ thấy một mặt box, tâm box theo chiều
   * sâu không xác định (đã gặp: chốt sai 140 mm). Đủ nhiều số đo (2 x need) thì thôi đòi. */
  if (DET_ANG_MIN > 0 && nn < 2 * need) {
    float a0 = atan2f(near[0]->d[NAV_TOF_RAYS / 2][1], near[0]->d[NAV_TOF_RAYS / 2][0]), lo = 0, hi = 0;
    for (int k = 1; k < nn; k++) {
      float da = wrap_pi(atan2f(near[k]->d[NAV_TOF_RAYS / 2][1], near[k]->d[NAV_TOF_RAYS / 2][0]) - a0);
      lo = fminf(lo, da), hi = fmaxf(hi, da);
    }
    if (hi - lo < DET_ANG_MIN) return DET_NONE;
  }

  /* dùng tối đa CLUSTER_MAX số đo mới nhất của cụm */
  const read_t **use = near + (nn > CLUSTER_MAX ? nn - CLUSTER_MAX : 0);
  int nu = nn > CLUSTER_MAX ? CLUSTER_MAX : nn;
  float x, y, sp;
  if (!fit(use, nu, mx / nn, my / nn, &x, &y, &sp)) return DET_NONE;
  if (!(sp <= NAV_DET_MAX_SPREAD || nn >= 3 * NAV_DET_HIT)) return DET_NONE;

  int kind = est.valid ? DET_UPDATE : DET_NEW;
  n_cluster = cl_head = cl_total = 0;
  for (int i = 0; i < nu; i++) cluster_push(use[i]);
  cl_total = nn;
  /* bỏ các số đo đã dùng khỏi danh sách chờ */
  w = 0;
  for (int i = 0; i < n_reads; i++)
    if (hypotf(reads[i].cx - q.cx, reads[i].cy - q.cy) >= NEAR_MM) reads[w++] = reads[i];
  n_reads = w;
  est = (det_est_t){.valid = 1, .x = x, .y = y, .spread = sp, .n = cl_total};
  t_fit = t;
  return kind;
}
