#include "traj.h"

#include <math.h>
#include <string.h>

#include "gen/nav_data.h"
#include "gen/nav_params.h"
#include "scratch.h"

#define SPL_MAX 160 /* số điểm điều khiển tối đa của spline */

/* Mảng làm việc của spline trong vùng nháp dùng chung (scratch.h), chỉ hợp lệ trong một lần gọi traj_spline. */
typedef struct {
  float u[SPL_MAX], px[SPL_MAX], py[SPL_MAX], Mx[SPL_MAX], My[SPL_MAX];
  float a[SPL_MAX], b[SPL_MAX], c[SPL_MAX], d[SPL_MAX];
} spl_ws_t;
_Static_assert(sizeof(spl_ws_t) <= NAV_SCRATCH_BYTES, "vùng nháp nhỏ hơn bộ nhớ làm việc của spline");
static spl_ws_t *PW;

/* Quỹ đạo chính / quỹ đạo phụ lập lại trên xe theo map đo được (traj_store_*), lưu gọn: x, y (0,25 mm), hướng
 * (1e-4 rad), độ cong (1e-6 / mm); s và v tính lại khi nạp. n = 0: dùng bản lập sẵn trong Flash. */
#define NR_XY 4.0f
#define NR_TH 10000.0f
#define NR_K  1e6f
#define NOM_RAM_MAX 320 /* quỹ đạo chính lập sẵn 268 điểm, lập lại lệch vài % */
#define BAK_RAM_MAX 240 /* quỹ đạo phụ lập sẵn 180 điểm */
typedef struct {
  int16_t x, y, th, k;
} qpt_t;
static struct {
  int n;
  qpt_t p[NOM_RAM_MAX];
} nom_ram;
static struct {
  int n, branch;
  qpt_t p[BAK_RAM_MAX];
} bak_ram;

static int16_t q16(float v) { return (int16_t)lroundf(clampf(v, -32767.0f, 32767.0f)); }
static qpt_t qpack(const nav_pt_t *p)
{
  return (qpt_t){q16(p->x * NR_XY), q16(p->y * NR_XY), q16(wrap_pi(p->th) * NR_TH), q16(p->k * NR_K)};
}
static nav_pt_t qunpack(const qpt_t *q)
{
  return (nav_pt_t){.x = q->x / NR_XY, .y = q->y / NR_XY, .th = q->th / NR_TH, .k = q->k / NR_K, .v = 0};
}

void traj_load_nominal(traj_t *t)
{
  if (!nom_ram.n) {
    t->n = NAV_NOM_N;
    memcpy(t->p, NAV_NOMINAL, sizeof(nav_pt_t) * NAV_NOM_N);
    return;
  }
  t->n = nom_ram.n;
  for (int i = 0; i < t->n; i++) t->p[i] = qunpack(&nom_ram.p[i]);
  traj_recompute_s(t);
}

int traj_store_nominal(const traj_t *t)
{
  if (t->n < 2 || t->n > NOM_RAM_MAX) return 0;
  for (int i = 0; i < t->n; i++) nom_ram.p[i] = qpack(&t->p[i]);
  nom_ram.n = t->n;
  return 1;
}

void traj_reset_nominal(void) { nom_ram.n = 0; }
int traj_nominal_custom(void) { return nom_ram.n > 0; }

int traj_nominal_xy(int i, float *x, float *y)
{
  int n = nom_ram.n ? nom_ram.n : NAV_NOM_N;
  if (i < 0 || i >= n) return 0;
  if (nom_ram.n) *x = nom_ram.p[i].x / NR_XY, *y = nom_ram.p[i].y / NR_XY;
  else *x = NAV_NOMINAL[i].x, *y = NAV_NOMINAL[i].y;
  return 1;
}

int traj_backup_n(void) { return bak_ram.n ? bak_ram.n : NAV_BAK_N; }
int traj_backup_branch(void) { return bak_ram.n ? bak_ram.branch : NAV_BAK_BRANCH; }

int traj_backup_pt(int i, nav_pt_t *p)
{
  if (i < 0 || i >= traj_backup_n()) return 0;
  *p = bak_ram.n ? qunpack(&bak_ram.p[i]) : NAV_BACKUP[i];
  return 1;
}

int traj_load_backup(nav_pt_t *dst, int max)
{
  int n = traj_backup_n();
  if (n > max) return 0;
  for (int i = 0; i < n; i++) traj_backup_pt(i, &dst[i]);
  dst[0].s = 0;
  for (int i = 1; i < n; i++) dst[i].s = dst[i - 1].s + hypotf(dst[i].x - dst[i - 1].x, dst[i].y - dst[i - 1].y);
  return n;
}

int traj_store_backup(const traj_t *t, int branch)
{
  if (t->n < 2 || t->n > BAK_RAM_MAX) return 0;
  for (int i = 0; i < t->n; i++) bak_ram.p[i] = qpack(&t->p[i]);
  bak_ram.n = t->n, bak_ram.branch = branch;
  return 1;
}

void traj_reset_backup(void) { bak_ram.n = 0; }

void traj_recompute_s(traj_t *t)
{
  if (!t->n) return;
  t->p[0].s = 0;
  for (int i = 1; i < t->n; i++)
    t->p[i].s = t->p[i - 1].s + hypotf(t->p[i].x - t->p[i - 1].x, t->p[i].y - t->p[i - 1].y);
}

void traj_recompute_heading(traj_t *t, int i0, int i1)
{
  if (i0 < 0) i0 = 0;
  if (i1 > t->n) i1 = t->n;
  if (t->n < 2) return;
  for (int i = i0; i < i1; i++) {
    int a = i > 0 ? i - 1 : 0, b = i < t->n - 1 ? i + 1 : t->n - 1;
    t->p[i].th = atan2f(t->p[b].y - t->p[a].y, t->p[b].x - t->p[a].x);
  }
  for (int i = i0; i < i1; i++) {
    int a = i > 0 ? i - 1 : 0, b = i < t->n - 1 ? i + 1 : t->n - 1;
    float ds = t->p[b].s - t->p[a].s;
    t->p[i].k = ds > 1e-3f ? wrap_pi(t->p[b].th - t->p[a].th) / ds : 0;
  }
}

/* Điểm mà cả thân xe đã qua vạch đích (đi xuống, trong ô 5): từ đây hãm mạnh hơn. */
static int past_finish(const nav_pt_t *q)
{
  return q->y <= NAV_FINISH_Y - NAV_CAR_REAR && q->x >= NAV_FINISH_X0 && q->x <= NAV_FINISH_X1;
}

float traj_profile(nav_pt_t *p, int n, const traj_speed_t *sp)
{
  if (n < 2) return 0;
  const float fast = sp->v_fast > sp->v_max ? sp->v_fast - sp->v_max : 0;
  for (int i = 0; i < n; i++) {
    float cap = sp->v_max;
    if (fast > 0) { /* đoạn nhanh: theo khoảng trống thân xe tới box (cách tính nhanh, bi quan hơn vài mm) */
      float db, dw;
      body_clear_fast(p[i].x, p[i].y, p[i].th, sp->xb, &db, &dw);
      cap += fast * clampf((db - TRAJ_FAST_CLEAR_LO) / (TRAJ_FAST_CLEAR_HI - TRAJ_FAST_CLEAR_LO), 0, 1);
    }
    float k = fabsf(p[i].k) * 1000.0f; /* 1/m */
    float vl = k > 1e-6f ? sqrtf(NAV_A_LAT / k) : NAV_INF;
    p[i].v = fminf(cap, vl);
  }
  p[0].v = 0;
  p[n - 1].v = 0;
  for (int i = 1; i < n; i++) /* duyệt xuôi: giới hạn tăng tốc */
    p[i].v = fminf(p[i].v, sqrtf(sqf(p[i - 1].v) + 2 * NAV_A_ACC * (p[i].s - p[i - 1].s) / 1000.0f));
  for (int i = n - 2; i >= 0; i--) { /* duyệt ngược: giảm tốc kịp trước cua / trước điểm dừng */
    float a = past_finish(&p[i]) ? TRAJ_A_DEC_FINISH : NAV_A_DEC;
    p[i].v = fminf(p[i].v, sqrtf(sqf(p[i + 1].v) + 2 * a * (p[i + 1].s - p[i].s) / 1000.0f));
  }
  float T = 0;
  for (int i = 1; i < n; i++) T += (p[i].s - p[i - 1].s) / 1000.0f / fmaxf(0.5f * (p[i].v + p[i - 1].v), 1e-3f);
  return T;
}

float traj_speed_profile(traj_t *t, const traj_speed_t *sp) { return traj_profile(t->p, t->n, sp); }

int traj_nearest(const traj_t *t, float x, float y, int i0, int win)
{
  if (i0 < 0) i0 = 0;
  int i1 = win > 0 ? i0 + win : t->n;
  if (i1 > t->n) i1 = t->n;
  int best = i0 < t->n ? i0 : t->n - 1;
  float bd = NAV_INF;
  for (int i = i0; i < i1; i++) {
    float d = sqf(t->p[i].x - x) + sqf(t->p[i].y - y);
    if (d < bd) bd = d, best = i;
  }
  return best;
}

/* Đạo hàm bậc 2 (M) của spline not-a-knot cho 1 toạ độ. u: tham số (độ dài dây cung tích luỹ). */
static void spline_m(const float *u, const float *y, int n, float *M)
{
  float *a = PW->a, *b = PW->b, *c = PW->c, *d = PW->d;
  if (n < 4) { /* quá ít điểm: spline tự nhiên (n = 3) hoặc đường thẳng (n = 2) */
    for (int i = 0; i < n; i++) M[i] = 0;
    if (n == 3) {
      float h0 = u[1] - u[0], h1 = u[2] - u[1];
      M[1] = 6 * ((y[2] - y[1]) / h1 - (y[1] - y[0]) / h0) / (2 * (h0 + h1));
    }
    return;
  }
  int m = n - 2; /* ẩn M[1..n-2] */
  for (int i = 1; i <= n - 2; i++) {
    float h0 = u[i] - u[i - 1], h1 = u[i + 1] - u[i];
    a[i - 1] = h0, b[i - 1] = 2 * (h0 + h1), c[i - 1] = h1;
    d[i - 1] = 6 * ((y[i + 1] - y[i]) / h1 - (y[i] - y[i - 1]) / h0);
  }
  /* not-a-knot: M0 = M1 (1 + h0/h1) - M2 h0/h1, tương tự ở cuối */
  float h0 = u[1] - u[0], h1 = u[2] - u[1];
  b[0] += h0 * (1 + h0 / h1);
  c[0] -= h0 * h0 / h1;
  float hn = u[n - 1] - u[n - 2], hm = u[n - 2] - u[n - 3];
  b[m - 1] += hn * (1 + hn / hm);
  a[m - 1] -= hn * hn / hm;
  /* Thomas */
  for (int i = 1; i < m; i++) {
    float w = a[i] / b[i - 1];
    b[i] -= w * c[i - 1];
    d[i] -= w * d[i - 1];
  }
  M[m] = d[m - 1] / b[m - 1];
  for (int i = m - 2; i >= 0; i--) M[i + 1] = (d[i] - c[i] * M[i + 2]) / b[i];
  M[0] = M[1] * (1 + h0 / h1) - M[2] * h0 / h1;
  M[n - 1] = M[n - 2] * (1 + hn / hm) - M[n - 3] * hn / hm;
}

/* Giá trị, đạo hàm bậc 1 và 2 của spline tại tham số v trong khoảng [u_i, u_i+1]. */
static void spline_eval(const float *u, const float *y, const float *M, int i, float v, float *f, float *f1, float *f2)
{
  float h = u[i + 1] - u[i], A = u[i + 1] - v, B = v - u[i];
  float ca = y[i] / h - M[i] * h / 6, cb = y[i + 1] / h - M[i + 1] * h / 6;
  *f = M[i] * A * A * A / (6 * h) + M[i + 1] * B * B * B / (6 * h) + ca * A + cb * B;
  *f1 = -M[i] * A * A / (2 * h) + M[i + 1] * B * B / (2 * h) - ca + cb;
  *f2 = M[i] * A / h + M[i + 1] * B / h;
}

static int spline_run(const float (*P)[2], int n, float step, nav_pt_t *out, int max_out)
{
  float *u = PW->u, *px = PW->px, *py = PW->py, *Mx = PW->Mx, *My = PW->My;
  if (n > SPL_MAX) n = SPL_MAX;
  /* bỏ điểm trùng (dây cung ~0 làm hỏng tham số hoá) */
  int m = 0;
  for (int i = 0; i < n; i++) {
    if (m && hypotf(P[i][0] - px[m - 1], P[i][1] - py[m - 1]) < 0.5f) continue;
    px[m] = P[i][0], py[m] = P[i][1];
    u[m] = m ? u[m - 1] + hypotf(px[m] - px[m - 1], py[m] - py[m - 1]) : 0;
    m++;
  }
  if (m < 2 || max_out < 1) return 0;
  spline_m(u, px, m, Mx);
  spline_m(u, py, m, My);

  /* đi dọc tham số với bước du nhỏ, tích luỹ độ dài cung thật; mỗi khi vượt mốc step mm thì nội suy tham số
   * đúng tại mốc đó rồi tính điểm (vị trí, hướng, độ cong từ đạo hàm spline) */
  const float du = step / 4;
  int cnt = 0, seg = 0;
  float v = 0, arc = 0, next = 0, sp_prev = -1;
  for (;;) {
    float v_new = v, arc_new = arc, sp;
    if (sp_prev < 0) {
      float x, x1, x2, y, y1, y2;
      spline_eval(u, px, Mx, 0, 0, &x, &x1, &x2);
      spline_eval(u, py, My, 0, 0, &y, &y1, &y2);
      sp = sqrtf(x1 * x1 + y1 * y1);
    } else {
      v_new = fminf(v + du, u[m - 1]);
      while (seg < m - 2 && v_new > u[seg + 1]) seg++;
      float x, x1, x2, y, y1, y2;
      spline_eval(u, px, Mx, seg, v_new, &x, &x1, &x2);
      spline_eval(u, py, My, seg, v_new, &y, &y1, &y2);
      sp = sqrtf(x1 * x1 + y1 * y1);
      arc_new = arc + 0.5f * (sp + sp_prev) * (v_new - v);
    }
    while (arc_new >= next - 1e-4f && cnt < max_out) {
      float f = arc_new > arc ? (next - arc) / (arc_new - arc) : 0, vs = v + clampf(f, 0, 1) * (v_new - v);
      int sg = 0;
      while (sg < m - 2 && vs > u[sg + 1]) sg++;
      float x, x1, x2, y, y1, y2;
      spline_eval(u, px, Mx, sg, vs, &x, &x1, &x2);
      spline_eval(u, py, My, sg, vs, &y, &y1, &y2);
      float q = fmaxf(powf(x1 * x1 + y1 * y1, 1.5f), 1e-9f);
      out[cnt++] = (nav_pt_t){.s = next, .x = x, .y = y, .th = atan2f(y1, x1), .k = (x1 * y2 - y1 * x2) / q, .v = 0};
      next += step;
    }
    sp_prev = sp;
    v = v_new;
    arc = arc_new;
    if (v >= u[m - 1] || cnt >= max_out) break;
  }
  return cnt;
}

int traj_spline(const float (*P)[2], int n, float step, nav_pt_t *out, int max_out)
{
  PW = (spl_ws_t *)scratch_take(SCR_SPLINE);
  int r = spline_run(P, n, step, out, max_out);
  PW = NULL;
  scratch_release(SCR_SPLINE);
  return r;
}

void traj_clearance(const traj_t *t, int i0, int i1, int reverse, const nav_xbox_t *xb, float *d_box, float *d_wall)
{
  float db = NAV_INF, dw = NAV_INF;
  if (i0 < 0) i0 = 0;
  if (i1 > t->n) i1 = t->n;
  for (int i = i0; i < i1; i++) {
    float b, w;
    body_clear_exact(t->p[i].x, t->p[i].y, t->p[i].th + (reverse ? NAV_PI : 0), xb, &b, &w);
    if (b < db) db = b;
    if (w < dw) dw = w;
  }
  *d_box = db;
  *d_wall = dw;
}
