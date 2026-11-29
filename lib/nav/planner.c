#include "planner.h"

#include <math.h>
#include <string.h>

#include "gen/nav_data.h"
#include "gen/nav_params.h"
#include "smooth.h"

#define KEEP_BACK 20    /* giữ lại chừng này điểm phía sau xe khi ghép quỹ đạo mới */
#define RCV_NEAR_MM 120.0f        /* quỹ đạo cứu: bán kính quanh chỗ xe đứng được dùng biên nới */
#define RCV_FAR_HARD NAV_BOX_HARD /* quỹ đạo cứu: biên cứng tới box ngoài vùng đó */
#define JOIN_TOL  30.0f /* mm: đầu cuối A* coi như đã nhập lại quỹ đạo nền */
#define BRK_PT_MIN_MM  12.0f          /* đoạn lùi theo đường vừa đi: bỏ điểm sát điểm trước hơn chừng này */
#define BRK_REV_MIN_MM 60.0f          /* đường đã đi ngắn hơn chừng này: không lùi theo nó */
#define BRK_DIR_MAX    DEG2RAD(35.0f) /* đường đã đi phải nằm ngay sau xe (lệch hướng tối đa) */

static as_result_t res;
static float seg_in[AS_PATH_MAX + 4][2], sm[SM_MAX][2];
static float plan_vmax = NAV_V_MAX, plan_vfast = NAV_V_MAX; /* tốc độ của lượt đang chạy (planner_set_speed) */

void planner_set_speed(float v_max, float v_fast) { plan_vmax = v_max, plan_vfast = v_fast; }

static inline int imax(int a, int b) { return a > b ? a : b; }
static inline int imin(int a, int b) { return a < b ? a : b; }

void plan_from_nominal(plan_t *p)
{
  traj_load_nominal(&p->t);
  p->nseg = 1;
  p->seg[0] = (plan_seg_t){.kind = SEG_FWD, .i0 = 0, .i1 = (int16_t)p->t.n, .th = 0};
}

const plan_seg_t *plan_base_seg(const plan_t *p)
{
  for (int i = p->nseg - 1; i >= 0; i--)
    if (p->seg[i].kind == SEG_FWD) return &p->seg[i];
  return &p->seg[p->nseg - 1];
}

/* =========================== nhánh né =========================== */
int plan_detour(const plan_t *base, int car_idx, int has_box, float bx, float by, float inflate, float static_trig,
                int min_split, plan_t *out, plan_info_t *info)
{
  const plan_seg_t *bs = plan_base_seg(base);
  const traj_t *T = &base->t;
  const int b0 = bs->i0, b1 = bs->i1;
  const float step = NAV_SAMPLE_MM;
  memset(info, 0, sizeof *info);
  if (car_idx < b0) car_idx = b0;
  nav_xbox_t xb = {has_box, bx, by, NAV_BOX_HALF + inflate}, xr = {has_box, bx, by, NAV_BOX_HALF};

  /* đoạn quỹ đạo (từ vị trí xe trở đi) đi quá gần box ngẫu nhiên (< biên mềm), hoặc quá gần box tĩnh của map đang
   * dùng (< static_trig: box tĩnh vừa được sửa vị trí trong lúc chạy, xem mapfix.h) */
  int i0 = -1, i1 = -1;
  float dmin = NAV_INF;
  for (int i = car_idx; i < b1; i++) {
    const nav_pt_t *p = &T->p[i];
    int hit = 0;
    if (has_box) {
      hit = body_clear_xbox(p->x, p->y, p->th, &xb) < NAV_BOX_SOFT;
      dmin = fminf(dmin, body_clear_xbox(p->x, p->y, p->th, &xr));
    }
    if (!hit && static_trig > 0) {
      float db, dw;
      body_clear_exact(p->x, p->y, p->th, 0, &db, &dw);
      hit = db < static_trig;
      if (!has_box) dmin = fminf(dmin, db);
    }
    if (hit) {
      if (i0 < 0) i0 = i;
      i1 = i;
    }
  }
  info->clear_box = dmin;
  if (i0 < 0) return PLAN_NOT_NEEDED;

  static const float EXTRA[5] = {0, 250, 500, 800, -150};
  for (int e = 0; e < 5; e++) {
    int i_split = imax(imax(min_split, i0 - (int)((NAV_DET_SPLIT_BACK + EXTRA[e]) / step)), b0 + 4);
    int i_join_min = imin(b1 - 6, i1 + (int)(NAV_DET_JOIN_AHEAD / step));
    if (i_split >= i_join_min) continue;
    as_query_t q = {.xb = &xb, .box_hard = NAV_BOX_HARD, .wall_hard = NAV_WALL_HARD, .allow_reverse = 0,
                    .h_weight = NAV_DET_H_WEIGHT, .base = T->p, .join_i0 = i_join_min, .join_i1 = b1 - 5,
                    .check_start = 1};
    const nav_pt_t *ps = &T->p[i_split];
    astar_plan(&q, (nav_pose_t){ps->x, ps->y, ps->th}, &res);
    info->expanded += res.expanded;
    info->created = imax(info->created, res.created);
    if (!res.ok) continue;

    const as_node_t *last = &res.path[res.n - 1];
    int j = traj_nearest(T, last->x, last->y, i_join_min, b1 - 5 - i_join_min);
    int rejoin = hypotf(T->p[j].x - last->x, T->p[j].y - last->y) <= JOIN_TOL;
    int i_join = rejoin ? j : b1 - 1;
    int a = i_split - 4, b = imin(i_join + 4, b1 - 1);

    int m = 0;
    seg_in[m][0] = T->p[a].x, seg_in[m][1] = T->p[a].y, m++;
    for (int k = 0; k < res.n; k++) seg_in[m][0] = res.path[k].x, seg_in[m][1] = res.path[k].y, m++;
    if (rejoin) seg_in[m][0] = T->p[b].x, seg_in[m][1] = T->p[b].y, m++;

    int pre0 = imax(b0, imin(car_idx - KEEP_BACK, a)), n_pre = a - pre0;
    int n_tail = rejoin ? b1 - (b + 1) : 0;
    for (int attempt = 0; attempt < 2; attempt++) { /* 0: đã làm mượt, 1: spline thẳng qua các node A* */
      int ns = attempt == 0 ? smooth_path((const float (*)[2])seg_in, m, &xb, 1.0f, sm) : 0;
      const float (*src)[2] = attempt == 0 ? (const float (*)[2])sm : (const float (*)[2])seg_in;
      if (attempt == 1) ns = m;
      if (ns < 2) continue;
      memcpy(out->t.p, &T->p[pre0], sizeof(nav_pt_t) * n_pre);
      int room = TRAJ_MAX - n_pre - n_tail;
      if (room < 4) return PLAN_FAIL;
      int nseg = traj_spline(src, ns, step, &out->t.p[n_pre], room);
      if (nseg < 2) continue;
      memcpy(&out->t.p[n_pre + nseg], &T->p[b + 1], sizeof(nav_pt_t) * n_tail);
      out->t.n = n_pre + nseg + n_tail;
      traj_recompute_s(&out->t);
      int car_new = car_idx - pre0;
      float db, dw;
      traj_clearance(&out->t, car_new, out->t.n, 0, &xb, &db, &dw);
      if (db < NAV_BOX_HARD || dw < NAV_WALL_HARD) continue;
      traj_speed_profile(&out->t, &(traj_speed_t){plan_vmax, plan_vfast, &xb});
      out->nseg = 1;
      out->seg[0] = (plan_seg_t){.kind = SEG_FWD, .i0 = 0, .i1 = (int16_t)out->t.n};
      info->split_idx = n_pre, info->join_idx = n_pre + nseg, info->car_idx = car_new;
      float dr = has_box ? NAV_INF : db;
      for (int i = car_new; has_box && i < out->t.n; i++) {
        const nav_pt_t *p = &out->t.p[i];
        dr = fminf(dr, body_clear_xbox(p->x, p->y, p->th, &xr));
      }
      info->clear_box = dr;
      return PLAN_OK;
    }
  }
  return PLAN_FAIL;
}

/* =========================== quỹ đạo phụ =========================== */
/* Độ cao trên quỹ đạo phụ / sau khi đã biết box: v_fast mọi nơi (chỉ còn giới hạn gia tốc ngang trong cua và chốt M0). */
void plan_profile_fast(plan_t *p, const nav_xbox_t *xb)
{
  const plan_seg_t *bs = plan_base_seg(p);
  if (bs->i1 - bs->i0 >= 2) traj_profile(&p->t.p[bs->i0], bs->i1 - bs->i0, &(traj_speed_t){plan_vfast, plan_vfast, xb});
}

/* Khoảng trống thân xe tới box xb dọc quỹ đạo phụ (cả quỹ đạo). */
float plan_backup_clear(const nav_xbox_t *xb)
{
  float d = NAV_INF;
  nav_pt_t p;
  for (int i = 0; traj_backup_pt(i, &p); i++) d = fminf(d, body_clear_xbox(p.x, p.y, p.th, xb));
  return d;
}

int plan_switch_prefix(const plan_t *base, const nav_xbox_t *xb, plan_t *out)
{
  const int br = traj_backup_branch(), nb = traj_backup_n();
  if (base->nseg != 1 || br < 1 || br >= base->t.n || br + nb > TRAJ_MAX) return PLAN_FAIL;
  memcpy(out->t.p, base->t.p, sizeof(nav_pt_t) * br);
  if (!traj_load_backup(&out->t.p[br], TRAJ_MAX - br)) return PLAN_FAIL;
  if (hypotf(out->t.p[br].x - base->t.p[br].x, out->t.p[br].y - base->t.p[br].y) > 15.0f) return PLAN_FAIL;
  out->t.n = br + nb;
  traj_recompute_s(&out->t);
  out->nseg = 1;
  out->seg[0] = (plan_seg_t){.kind = SEG_FWD, .i0 = 0, .i1 = (int16_t)out->t.n};
  plan_profile_fast(out, xb);
  return PLAN_OK;
}

int plan_switch_astar(const plan_t *base, int car_idx, const nav_xbox_t *xb, int min_split, plan_t *out,
                      plan_info_t *info)
{
  const plan_seg_t *bs = plan_base_seg(base);
  const traj_t *T = &base->t;
  const float step = NAV_SAMPLE_MM;
  memset(info, 0, sizeof *info);
  if (car_idx < bs->i0) car_idx = bs->i0;
  /* quỹ đạo phụ nạp vào out làm đích của A* (nhập vào nó ở bất kỳ điểm nào phía trước) */
  const int nb = traj_load_backup(out->t.p, TRAJ_MAX);
  if (nb < 10) return PLAN_FAIL;
  out->t.n = nb;
  for (int tries = 0; tries < 3; tries++) {
    int i_split = imax(min_split + tries * 10, bs->i0 + 4);
    if (i_split >= bs->i1 - 6) break;
    const nav_pt_t *ps = &T->p[i_split];
    int j0 = traj_nearest(&out->t, ps->x, ps->y, 0, 0);
    if (j0 > nb - 15) j0 = nb - 15;
    as_query_t q = {.xb = xb, .box_hard = NAV_BOX_HARD, .wall_hard = NAV_WALL_HARD, .allow_reverse = 0,
                    .h_weight = NAV_DET_H_WEIGHT, .base = out->t.p, .join_i0 = j0, .join_i1 = nb - 5, .check_start = 1};
    astar_plan(&q, (nav_pose_t){ps->x, ps->y, ps->th}, &res);
    info->expanded += res.expanded;
    info->created = imax(info->created, res.created);
    if (!res.ok || res.n < 2) continue;
    const as_node_t *last = &res.path[res.n - 1];
    int j = traj_nearest(&out->t, last->x, last->y, j0, nb - 5 - j0);
    int rejoin = hypotf(out->t.p[j].x - last->x, out->t.p[j].y - last->y) <= JOIN_TOL;
    /* nhập qua HAI điểm của quỹ đạo phụ (b1, b): đầu spline đi đúng hướng quỹ đạo phụ, không gấp khúc chỗ nối đuôi */
    int a = i_split - 4, b1 = imin(j + 4, nb - 1), b = rejoin ? imin(j + 10, nb - 1) : nb;
    int m = 0;
    seg_in[m][0] = T->p[a].x, seg_in[m][1] = T->p[a].y, m++;
    for (int k = 0; k < res.n && m < AS_PATH_MAX + 2; k++) seg_in[m][0] = res.path[k].x, seg_in[m][1] = res.path[k].y, m++;
    if (rejoin && b > b1) seg_in[m][0] = out->t.p[b1].x, seg_in[m][1] = out->t.p[b1].y, m++;
    if (rejoin) seg_in[m][0] = out->t.p[b].x, seg_in[m][1] = out->t.p[b].y, m++;
    /* phần còn lại của quỹ đạo phụ (sau điểm nhập) cất ở cuối bộ đệm, ghép sau khi có đoạn nối */
    int n_tail = rejoin ? nb - (b + 1) : 0;
    memmove(&out->t.p[TRAJ_MAX - n_tail], &out->t.p[b + 1], sizeof(nav_pt_t) * n_tail);
    int pre0 = imax(bs->i0, imin(car_idx - KEEP_BACK, a)), n_pre = a - pre0;
    for (int attempt = 0; attempt < 2; attempt++) { /* 0: đã làm mượt, 1: spline thẳng qua các node A* */
      int ns = attempt == 0 ? smooth_path((const float (*)[2])seg_in, m, xb, 1.0f, sm) : m;
      const float (*src)[2] = attempt == 0 ? (const float (*)[2])sm : (const float (*)[2])seg_in;
      if (ns < 2) continue;
      int room = TRAJ_MAX - n_tail - n_pre;
      if (room < 4) return PLAN_FAIL;
      memcpy(out->t.p, &T->p[pre0], sizeof(nav_pt_t) * n_pre);
      int nseg = traj_spline(src, ns, step, &out->t.p[n_pre], room);
      if (nseg < 2) continue;
      out->t.n = n_pre + nseg;
      traj_recompute_s(&out->t);
      int car_new = car_idx - pre0;
      float db, dw;
      traj_clearance(&out->t, car_new, out->t.n, 0, xb, &db, &dw);
      if (db < NAV_BOX_HARD || dw < NAV_WALL_HARD) continue;
      memmove(&out->t.p[out->t.n], &out->t.p[TRAJ_MAX - n_tail], sizeof(nav_pt_t) * n_tail);
      out->t.n += n_tail;
      traj_recompute_s(&out->t);
      out->nseg = 1;
      out->seg[0] = (plan_seg_t){.kind = SEG_FWD, .i0 = 0, .i1 = (int16_t)out->t.n};
      plan_profile_fast(out, xb);
      info->split_idx = n_pre, info->join_idx = n_pre + nseg, info->car_idx = car_new;
      info->clear_box = db;
      return PLAN_OK;
    }
    /* không ghép được: nạp lại quỹ đạo phụ cho lần thử sau */
    if (!traj_load_backup(out->t.p, TRAJ_MAX)) return PLAN_FAIL;
    out->t.n = nb;
  }
  return PLAN_FAIL;
}

static int backup_spline(int m, float gain, plan_t *out, float *db, float *dw)
{
  int ns = smooth_path((const float (*)[2])seg_in, m, 0, gain, sm);
  if (ns < 4) return 0;
  int n = traj_spline((const float (*)[2])sm, ns, NAV_SAMPLE_MM, out->t.p, TRAJ_MAX);
  if (n < 2) return 0;
  out->t.n = n;
  traj_recompute_s(&out->t);
  out->nseg = 1;
  out->seg[0] = (plan_seg_t){.kind = SEG_FWD, .i0 = 0, .i1 = (int16_t)n};
  traj_clearance(&out->t, 0, n, 0, 0, db, dw);
  return 1;
}

int plan_backup_repair(const traj_t *nom, plan_t *out, plan_info_t *info, int *branch)
{
  memset(info, 0, sizeof *info);
  out->nseg = 0;
  /* bản Flash theo map đang dùng (để so) */
  memcpy(out->t.p, NAV_BACKUP, sizeof(nav_pt_t) * NAV_BAK_N);
  out->t.n = NAV_BAK_N;
  float db, dw;
  traj_clearance(&out->t, 0, NAV_BAK_N, 0, 0, &db, &dw);
  info->clear_box_old = db;
  nav_pt_t p0 = NAV_BACKUP[0];
  int br = traj_nearest(nom, p0.x, p0.y, 0, 0); /* điểm tách trên quỹ đạo chính (có thể đã lập lại) */
  if (br < 4 || br >= nom->n - 2) return PLAN_FAIL;
  const int step = (int)(NAV_SM_SPACING / NAV_SAMPLE_MM);
  int m = 0;
  seg_in[m][0] = nom->p[br].x, seg_in[m][1] = nom->p[br].y, m++;
  for (int i = step; i < NAV_BAK_N && m < AS_PATH_MAX + 3; i += step) seg_in[m][0] = NAV_BACKUP[i].x, seg_in[m][1] = NAV_BACKUP[i].y, m++;
  seg_in[m][0] = NAV_BACKUP[NAV_BAK_N - 1].x, seg_in[m][1] = NAV_BACKUP[NAV_BAK_N - 1].y, m++;
  *branch = br;
  /* làm mượt lại với box thật, biên mềm mạnh dần tới khi giữ được biên cứng; không được thì lấy bản xa box nhất nếu nó
   * tốt hơn bản Flash theo map này (như quỹ đạo chính: khe giữa box thật hẹp) */
  static const float GAIN[] = {1.0f, 2.0f, 4.0f};
  const int NG = (int)(sizeof GAIN / sizeof GAIN[0]);
  int best = -1;
  float best_db = -NAV_INF;
  for (int g = 0; g < NG; g++) {
    if (!backup_spline(m, GAIN[g], out, &db, &dw)) continue;
    if (db >= NAV_BOX_HARD && dw >= NAV_WALL_HARD) {
      info->clear_box = db, info->clear_wall = dw;
      return PLAN_OK;
    }
    if (dw >= NAV_WALL_HARD && db > best_db) best_db = db, best = g;
  }
  if (best < 0 || !backup_spline(m, GAIN[best], out, &db, &dw)) return PLAN_FAIL;
  info->clear_box = db, info->clear_wall = dw;
  return db > info->clear_box_old + 1.0f ? PLAN_OK : PLAN_FAIL;
}

/* =========================== quỹ đạo chính theo map đo được =========================== */
int plan_nominal_repair(plan_t *out, float soft_gain, plan_info_t *info)
{
  memset(info, 0, sizeof *info);
  traj_t *T = &out->t;
  out->nseg = 0;
  /* bản Flash: điểm điều khiển mỗi 40 mm (đúng khoảng cách làm mượt), và khoảng trống của nó theo map mới */
  T->n = NAV_NOM_N;
  memcpy(T->p, NAV_NOMINAL, sizeof(nav_pt_t) * NAV_NOM_N);
  float db, dw;
  traj_clearance(T, 0, T->n, 0, 0, &db, &dw);
  info->clear_box_old = db;
  const int step = (int)(NAV_SM_SPACING / NAV_SAMPLE_MM);
  int m = 0;
  for (int i = 0; i < T->n && m < AS_PATH_MAX + 3; i += step) seg_in[m][0] = T->p[i].x, seg_in[m][1] = T->p[i].y, m++;
  if ((T->n - 1) % step) seg_in[m][0] = T->p[T->n - 1].x, seg_in[m][1] = T->p[T->n - 1].y, m++;
  int ns = smooth_path((const float (*)[2])seg_in, m, 0, soft_gain, sm);
  if (ns < 4) return PLAN_FAIL;
  int n = traj_spline((const float (*)[2])sm, ns, NAV_SAMPLE_MM, T->p, TRAJ_MAX);
  if (n < 2) return PLAN_FAIL;
  T->n = n;
  traj_recompute_s(T);
  out->nseg = 1;
  out->seg[0] = (plan_seg_t){.kind = SEG_FWD, .i0 = 0, .i1 = (int16_t)n};
  traj_clearance(T, 0, n, 0, 0, &db, &dw);
  info->clear_box = db, info->clear_wall = dw;
  float dev = 0; /* lệch xa nhất so với bản Flash (khoảng cách tới điểm gần nhất) */
  for (int i = 0; i < n; i++) {
    float bd = NAV_INF;
    for (int k = 0; k < NAV_NOM_N; k++) bd = fminf(bd, sqf(NAV_NOMINAL[k].x - T->p[i].x) + sqf(NAV_NOMINAL[k].y - T->p[i].y));
    dev = fmaxf(dev, bd);
  }
  info->dev_max = sqrtf(dev);
  return db >= NAV_BOX_HARD && dw >= NAV_WALL_HARD ? PLAN_OK : PLAN_FAIL;
}

/* =========================== quỹ đạo cứu =========================== */
/* Một đoạn tiến / lùi qua các node A*: spline nếu đủ điểm và an toàn, không thì nội suy tuyến tính
 * (an toàn vì các cung A* đã được kiểm tra va chạm). Ghi vào out từ chỉ số at, trả về số điểm. */
/* Mọi điểm [i0, i1) đủ khoảng trống (biên nới gần điểm xuất phát như A*, xem as_query_t). */
static int path_clear(const traj_t *t, int i0, int i1, int reverse, const nav_xbox_t *xb, const as_query_t *q)
{
  for (int i = i0; i < i1; i++) {
    const nav_pt_t *p = &t->p[i];
    float db, dw;
    body_clear_exact(p->x, p->y, p->th + (reverse ? NAV_PI : 0), xb, &db, &dw);
    int near = q->near_r > 0 && sqf(p->x - q->near_x) + sqf(p->y - q->near_y) < sqf(q->near_r);
    if (db < (near ? q->box_hard_near : q->box_hard) || dw < (near ? q->wall_hard_near : q->wall_hard)) return 0;
  }
  return 1;
}

static int segment_points(const float (*P)[2], int n, int reverse, const nav_xbox_t *xb, const as_query_t *q,
                          traj_t *t, int at, int max_out)
{
  int room = max_out - at;
  if (room < 2) return 0;
  if (n >= 3) {
    int k = traj_spline(P, n, NAV_SAMPLE_MM, &t->p[at], room);
    if (k >= 2) {
      if (path_clear(t, at, at + k, reverse, xb, q)) return k;
    }
  }
  float L = 0;
  for (int i = 1; i < n; i++) L += hypotf(P[i][0] - P[i - 1][0], P[i][1] - P[i - 1][1]);
  int m = (int)(L / NAV_SAMPLE_MM) + 1;
  if (m < 2) m = 2;
  if (m > room) m = room;
  int j = 0;
  float cum = 0;
  for (int i = 0; i < m; i++) {
    float s = L * i / (m - 1);
    while (j < n - 2 && cum + hypotf(P[j + 1][0] - P[j][0], P[j + 1][1] - P[j][1]) < s) {
      cum += hypotf(P[j + 1][0] - P[j][0], P[j + 1][1] - P[j][1]);
      j++;
    }
    float sl = hypotf(P[j + 1][0] - P[j][0], P[j + 1][1] - P[j][1]), f = sl > 1e-6f ? clampf((s - cum) / sl, 0, 1) : 0;
    t->p[at + i] = (nav_pt_t){.s = s, .x = P[j][0] + f * (P[j + 1][0] - P[j][0]), .y = P[j][1] + f * (P[j + 1][1] - P[j][1])};
  }
  int keep = t->n;
  t->n = at + m;
  traj_recompute_heading(t, at, at + m);
  t->n = keep;
  return m;
}

static int pts_nearest(const nav_pt_t *P, int i0, int i1, float x, float y)
{
  int best = i0;
  float bd = NAV_INF;
  for (int i = i0; i < i1; i++) {
    float d = sqf(P[i].x - x) + sqf(P[i].y - y);
    if (d < bd) bd = d, best = i;
  }
  return best;
}

/* Lõi quỹ đạo cứu: A* (lùi / xoay được) từ pose nhập lại quỹ đạo nền T[i_join_min .. b1 - 5) (hoặc qua vạch đích),
 * phần còn lại của T nối vào đoạn tiến cuối. out ghi tối đa out_max điểm trước khi nối; T có thể nằm trong out ở sau
 * out_max (quỹ đạo phụ cất ở cuối bộ đệm). */
static int recovery_core(const nav_pt_t *T, int b1, int i_join_min, const nav_xbox_t *xb_in, nav_pose_t pose,
                         float h_weight, int relax, plan_t *out, plan_info_t *info, int out_max, int append)
{
  nav_xbox_t xb = *xb_in;

  /* Xe có thể đang đứng sát vật cản hơn biên an toàn: nới biên cứng xuống bằng khoảng cách hiện tại. Đo bằng
   * CÙNG thước với A* (body_clear_fast, thận trọng hơn thân thật ~6 mm), không thì mọi bước đầu của A* đều bị
   * chặn khi xe đứng cách box < ~30 mm. relax = 1 (ngay sau khi người đặt xe) cho phép sát hơn nữa: xe đang đứng
   * ở đó thật, đường ra chỉ cần không lấn thêm.
   * Biên nới CHỈ dùng trong RCV_NEAR_MM quanh chỗ xe đứng; phần còn lại của đường cứu giữ biên an toàn đầy đủ
   * (trước đây cả đường cứu được đi sát box như chỗ xuất phát: sai số bám + EKF ~15-20 mm là chạm box). */
  float db0, dw0;
  body_clear_fast(pose.x, pose.y, pose.th, &xb, &db0, &dw0);
  float floor_b = relax ? fminf(NAV_RCV_MIN_CLEAR, db0 - 1) : NAV_RCV_MIN_CLEAR;
  float box_near = fminf(NAV_BOX_HARD, fmaxf(db0 - 3, floor_b));
  float wall_near = fminf(NAV_WALL_HARD, dw0 - 3);
  i_join_min = imin(i_join_min, b1 - 6);
  as_query_t q = {.xb = &xb, .box_hard = RCV_FAR_HARD, .wall_hard = NAV_WALL_HARD, .allow_reverse = 1,
                  .h_weight = h_weight, .base = T, .join_i0 = i_join_min, .join_i1 = b1 - 5,
                  .check_start = 0, .near_x = pose.x, .near_y = pose.y, .near_r = RCV_NEAR_MM,
                  .box_hard_near = box_near, .wall_hard_near = wall_near};
  astar_plan(&q, pose, &res);
  info->expanded = res.expanded, info->created = res.created;
  if (!res.ok || res.n < 2) return PLAN_FAIL;

  /* tách đường đi thành các đoạn theo chiều chuyển động (append: nối sau các đoạn đã có trong out) */
  if (!append) out->t.n = 0, out->nseg = 0;
  int i = 1;
  while (i < res.n) {
    int d = res.path[i].dir, j = i;
    while (j + 1 < res.n && res.path[j + 1].dir == d) j++;
    if (out->nseg >= PLAN_SEG_MAX - 1) return PLAN_FAIL;
    plan_seg_t *sg = &out->seg[out->nseg++];
    if (d == 0) {
      *sg = (plan_seg_t){.kind = SEG_SPIN, .i0 = (int16_t)out->t.n, .i1 = (int16_t)out->t.n, .th = res.path[j].th};
    } else {
      int m = 0;
      for (int k = i - 1; k <= j; k++) seg_in[m][0] = res.path[k].x, seg_in[m][1] = res.path[k].y, m++;
      int at = out->t.n, k = segment_points((const float (*)[2])seg_in, m, d < 0, &xb, &q, &out->t, at, out_max);
      if (k < 2) return PLAN_FAIL;
      out->t.n = at + k;
      *sg = (plan_seg_t){.kind = (uint8_t)(d > 0 ? SEG_FWD : SEG_REV), .i0 = (int16_t)at, .i1 = (int16_t)(at + k)};
    }
    i = j + 1;
  }

  /* nhập lại quỹ đạo nền: nối phần còn lại của nó vào đoạn tiến cuối (hoặc thêm đoạn tiến mới) */
  const as_node_t *last = &res.path[res.n - 1];
  int jj = pts_nearest(T, i_join_min, b1 - 5, last->x, last->y);
  if (hypotf(T[jj].x - last->x, T[jj].y - last->y) <= JOIN_TOL) {
    plan_seg_t *ls = &out->seg[out->nseg - 1];
    int skip = (ls->kind == SEG_FWD && ls->i1 > ls->i0 &&
                hypotf(out->t.p[ls->i1 - 1].x - T[jj].x, out->t.p[ls->i1 - 1].y - T[jj].y) < 1.0f);
    int n_tail = b1 - jj - skip;
    if (out->t.n + n_tail > TRAJ_MAX) return PLAN_FAIL;
    memmove(&out->t.p[out->t.n], &T[jj + skip], sizeof(nav_pt_t) * n_tail); /* T có thể nằm cuối out */
    if (ls->kind != SEG_FWD) {
      if (out->nseg >= PLAN_SEG_MAX) return PLAN_FAIL;
      ls = &out->seg[out->nseg++];
      *ls = (plan_seg_t){.kind = SEG_FWD, .i0 = (int16_t)out->t.n};
    }
    out->t.n += n_tail;
    ls->i1 = (int16_t)out->t.n;
  }
  traj_recompute_s(&out->t);
  /* profile vận tốc từng đoạn: đoạn tiến cuối (về đích) chạy bình thường, các đoạn cứu chạy chậm */
  int last_fwd = -1;
  for (int k = 0; k < out->nseg; k++)
    if (out->seg[k].kind == SEG_FWD) last_fwd = k;
  for (int k = 0; k < out->nseg; k++) {
    plan_seg_t *sg = &out->seg[k];
    if (sg->kind == SEG_SPIN || sg->i1 - sg->i0 < 2) continue;
    int home = k == last_fwd && k == out->nseg - 1; /* đoạn về đích: tốc độ bình thường (kể cả đoạn nhanh) */
    traj_speed_t sp = home ? (traj_speed_t){plan_vmax, plan_vfast, &xb}
                           : (traj_speed_t){fminf(NAV_RCV_V, plan_vmax), 0, 0};
    traj_profile(&out->t.p[sg->i0], sg->i1 - sg->i0, &sp);
  }
  info->car_idx = 0;
  return PLAN_OK;
}

int plan_recovery(const plan_t *base, int car_idx, int has_box, float bx, float by, float inflate, nav_pose_t pose,
                  float h_weight, int relax, int join_any, plan_t *out, plan_info_t *info)
{
  const plan_seg_t *bs = plan_base_seg(base);
  const traj_t *T = &base->t;
  const int b0 = bs->i0, b1 = bs->i1;
  memset(info, 0, sizeof *info);
  if (car_idx < b0) car_idx = b0;
  nav_xbox_t xb = {has_box, bx, by, NAV_BOX_HALF + inflate};
  int i_join_min;
  float d_ahead = NAV_INF; /* quỹ đạo nền phía trước xe có đi sát box không (box thật, chưa phóng to) */
  if (has_box && join_any) {
    nav_xbox_t x0 = {1, bx, by, NAV_BOX_HALF};
    for (int i = car_idx; i < b1; i++) d_ahead = fminf(d_ahead, body_clear_xbox(T->p[i].x, T->p[i].y, T->p[i].th, &x0));
  }
  if (has_box && (d_ahead < NAV_BOX_SOFT || !join_any)) { /* nhập lại sau box */
    int j_box = traj_nearest(T, bx, by, b0, b1 - b0);
    i_join_min = imax(car_idx + 5, j_box + (int)(NAV_DET_JOIN_AHEAD / NAV_SAMPLE_MM));
  } else if (has_box) { /* box không nằm trên quỹ đạo nền (ví dụ quỹ đạo phụ): nhập ở đâu phía trước xe cũng được */
    i_join_min = car_idx + 5;
  } else {
    i_join_min = car_idx + (int)(300 / NAV_SAMPLE_MM);
  }
  return recovery_core(T->p, b1, i_join_min, &xb, pose, h_weight, relax, out, info, TRAJ_MAX, 0);
}

int plan_recovery_backup(float bx, float by, float inflate, nav_pose_t pose, float h_weight, plan_t *out,
                         plan_info_t *info)
{
  memset(info, 0, sizeof *info);
  const int nb = traj_backup_n();
  if (nb < 10 || nb > TRAJ_MAX / 2) return PLAN_FAIL;
  nav_pt_t *T = &out->t.p[TRAJ_MAX - nb]; /* quỹ đạo phụ cất ở cuối bộ đệm, đường cứu ghi từ đầu */
  if (!traj_load_backup(T, nb)) return PLAN_FAIL;
  nav_xbox_t xb = {1, bx, by, NAV_BOX_HALF + inflate};
  int j = pts_nearest(T, 0, nb, pose.x, pose.y);
  return recovery_core(T, nb, j + 5, &xb, pose, h_weight, 0, out, info, TRAJ_MAX - nb, 0);
}

/* =========================== sau phanh khẩn cấp =========================== */
/* Đoạn lùi theo đúng đường xe vừa đi: pose -> hist[nh - 1] -> hist[nh - 2] ..., dài tối đa rev_mm. Ghi vào out từ
 * điểm 0 (đoạn SEG_REV). Trả về số điểm; 0 = không dùng được (đường đã đi quá ngắn, hoặc không nằm ngay sau xe). */
static int rev_prefix(const float (*hist)[2], int nh, float rev_mm, nav_pose_t pose, plan_t *out)
{
  float(*P)[2] = seg_in;
  int m = 0;
  float L = 0, px = pose.x, py = pose.y;
  P[m][0] = px, P[m][1] = py, m++;
  for (int i = nh - 1; i >= 0 && L < rev_mm - 5.0f && m < AS_PATH_MAX; i--) {
    float dx = hist[i][0] - px, dy = hist[i][1] - py, d = hypotf(dx, dy);
    if (d < BRK_PT_MIN_MM) continue;
    /* hướng lùi phải gần ngược hướng thân xe (đường đã đi nằm ngay sau xe) */
    if (m == 1 && fabsf(wrap_pi(atan2f(dy, dx) - pose.th - NAV_PI)) > BRK_DIR_MAX) return 0;
    if (L + d > rev_mm) { /* điểm cuối: cắt đúng rev_mm (bỏ nếu quá sát điểm trước) */
      float f = (rev_mm - L) / d;
      if (rev_mm - L >= BRK_PT_MIN_MM) P[m][0] = px + f * dx, P[m][1] = py + f * dy, m++, L = rev_mm;
      break;
    }
    P[m][0] = hist[i][0], P[m][1] = hist[i][1], m++;
    L += d, px = hist[i][0], py = hist[i][1];
  }
  if (m < 2 || L < BRK_REV_MIN_MM) return 0;
  int k = m >= 3 ? traj_spline((const float (*)[2])P, m, NAV_SAMPLE_MM, out->t.p, TRAJ_MAX / 4) : 0;
  if (k < 2) { /* hai điểm: thẳng */
    k = (int)(L / NAV_SAMPLE_MM) + 1;
    for (int i = 0; i < k; i++) {
      float f = (float)i / (float)(k - 1);
      out->t.p[i] = (nav_pt_t){.s = f * L, .x = P[0][0] + f * (P[m - 1][0] - P[0][0]),
                               .y = P[0][1] + f * (P[m - 1][1] - P[0][1])};
    }
    out->t.n = k;
    traj_recompute_heading(&out->t, 0, k);
  }
  if (fabsf(wrap_pi(out->t.p[0].th - pose.th - NAV_PI)) > BRK_DIR_MAX) return 0;
  out->t.n = k;
  out->nseg = 1;
  out->seg[0] = (plan_seg_t){.kind = SEG_REV, .i0 = 0, .i1 = (int16_t)k};
  return k;
}

/* Nhập lại T từ j: box nằm sát T phía trước thì nhập sau box, không thì ngay phía trước. */
static int join_from(const nav_pt_t *T, int j, int b1, const nav_xbox_t *xb)
{
  if (!xb->on) return j + (int)(300 / NAV_SAMPLE_MM);
  float d = NAV_INF;
  for (int i = j; i < b1; i++) d = fminf(d, body_clear_xbox(T[i].x, T[i].y, T[i].th, xb));
  if (d >= NAV_BOX_SOFT) return j + 5;
  int jb = pts_nearest(T, j, b1, xb->x, xb->y);
  return imax(j + 5, jb + (int)(NAV_DET_JOIN_AHEAD / NAV_SAMPLE_MM));
}

int plan_brake(const float (*hist)[2], int nh, float rev_mm, nav_pose_t pose, const nav_xbox_t *xb,
               const plan_t *base, float h_weight, plan_t *out, plan_info_t *info)
{
  memset(info, 0, sizeof *info);
  int nb = 0, out_max = TRAJ_MAX;
  if (!base) { /* quỹ đạo phụ: cất ở cuối bộ đệm như plan_recovery_backup */
    nb = traj_backup_n();
    if (nb < 10 || nb > TRAJ_MAX / 2) return PLAN_FAIL;
    out_max = TRAJ_MAX - nb;
  }
  int k = rev_prefix(hist, nh, rev_mm, pose, out);
  if (k < 2) return -1;
  const nav_pt_t *e = &out->t.p[k - 1];
  nav_pose_t pe = {e->x, e->y, wrap_pi(e->th + NAV_PI)}; /* cuối đoạn lùi: thân xe quay ngược hướng chuyển động */
  const nav_pt_t *T;
  int b1, j;
  if (!base) {
    nav_pt_t *B = &out->t.p[TRAJ_MAX - nb];
    if (!traj_load_backup(B, nb)) return PLAN_FAIL;
    T = B, b1 = nb, j = pts_nearest(T, 0, nb, pe.x, pe.y);
  } else {
    const plan_seg_t *bs = plan_base_seg(base);
    T = base->t.p, b1 = bs->i1, j = pts_nearest(T, bs->i0, b1, pe.x, pe.y);
  }
  return recovery_core(T, b1, join_from(T, j, b1, xb), xb, pe, h_weight, 0, out, info, out_max, 1);
}
