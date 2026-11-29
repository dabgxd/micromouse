#include "astar.h"

#include <math.h>
#include <string.h>

#include "gen/nav_data.h"
#include "gen/nav_params.h"
#include "scratch.h"

#define HASH_N     4096 /* lũy thừa của 2 (thường chỉ dùng < 2000 node: bảng còn trống > 50 %) */
#define EMPTY      0xFFFFu
#define TH_SCALE   10000.0f
#define JOIN_TOL   30.0f
#define JOIN_TH    DEG2RAD(15.0f)
#define N_KAPPA    5
#define N_PRIM_MAX (2 * N_KAPPA + 2)
#define H_INF      0xFFFFu
#define HG_NX      48 /* lưới heuristic phủ cả sân (1800 x 1500 mm, ô NAV_A_XY_RES) */
#define HG_NY      40

/* Node gọn 12 byte: toạ độ làm tròn 1 mm, góc 1e-4 rad, chi phí g lưu theo đơn vị 0,5 mm. */
typedef struct {
  int16_t x, y, th;
  uint16_t g2, parent;
  int8_t kidx; /* chỉ số độ cong của bước tới node này */
  uint8_t dm;  /* bit 0-1: chiều bước tới node (0 xoay, 1 tiến, 2 lùi); bit 2-3: chiều di chuyển gần nhất */
} node_t;

typedef struct {
  float k;
  int dir;   /* +1 / -1 / 0 */
  float ang; /* góc xoay (xoay tại chỗ) */
  float sub[NAV_A_SUBSTEPS][3];
} prim_t;

/* ---- bộ nhớ làm việc (chỉ dùng trong lúc lập đường) ---- */
/* Mảng lớn nằm trong vùng nháp dùng chung (scratch.h), chỉ hợp lệ trong một lần gọi astar_plan. */
typedef struct {
  node_t nodes[AS_NODES];
  uint16_t heap_i[AS_NODES], heap_f[AS_NODES];
  uint16_t slot[HASH_N];
  uint8_t closed[HASH_N / 8];
  uint16_t hgrid[HG_NX * HG_NY];
} as_ws_t;
_Static_assert(sizeof(as_ws_t) <= NAV_SCRATCH_BYTES, "vùng nháp nhỏ hơn bộ nhớ làm việc của A*");
static as_ws_t *W;
static int n_nodes, n_heap;
static int hnx, hny;
static float hx0, hy0;
static prim_t prims[N_PRIM_MAX];
static int n_prims;
static const float KAPPAS[N_KAPPA] = {0.0f, 1.0f / (2 * NAV_R_MIN), -1.0f / (2 * NAV_R_MIN), 1.0f / NAV_R_MIN,
                                      -1.0f / NAV_R_MIN};

static inline int enc_dir(int d) { return d > 0 ? 1 : d < 0 ? 2 : 0; }
static inline int dec_dir(int v) { return v == 1 ? 1 : v == 2 ? -1 : 0; }

/* ---------------- primitive ---------------- */
static void arc(float k, float s, float *o)
{
  if (fabsf(k) < 1e-9f) {
    o[0] = s, o[1] = 0, o[2] = 0;
    return;
  }
  float th = k * s;
  o[0] = sinf(th) / k, o[1] = (1 - cosf(th)) / k, o[2] = th;
}

static void build_prims(int allow_reverse)
{
  const int n = NAV_A_SUBSTEPS;
  const float L = NAV_A_STEP;
  n_prims = 0;
  for (int dir = 1; dir >= -1; dir -= 2) {
    if (dir < 0 && !allow_reverse) break;
    for (int j = 0; j < N_KAPPA; j++) {
      prim_t *p = &prims[n_prims++];
      p->k = KAPPAS[j], p->dir = dir, p->ang = 0;
      for (int i = 0; i < n; i++) arc(p->k, dir * L * (i + 1) / n, p->sub[i]);
    }
  }
  if (allow_reverse)
    for (int sg = 1; sg >= -1; sg -= 2) {
      prim_t *p = &prims[n_prims++];
      p->k = 0, p->dir = 0, p->ang = NAV_RCV_SPIN_STEP;
      for (int i = 0; i < n; i++) p->sub[i][0] = p->sub[i][1] = 0, p->sub[i][2] = sg * NAV_RCV_SPIN_STEP * (i + 1) / n;
    }
}

/* ---------------- heuristic: khoảng cách lưới 2D tới vùng đích ---------------- */
static inline float xb_d(const nav_xbox_t *xb, float x, float y)
{
  return (xb && xb->on) ? box_sdf(x, y, xb->x, xb->y, xb->half) : NAV_INF;
}

static int in_finish(float x, float y) { return y <= NAV_GOAL_Y_MAX && x >= NAV_FINISH_X0 && x <= NAV_FINISH_X1; }

static void build_heuristic(const as_query_t *q)
{
  float x1 = -NAV_INF, y1 = -NAV_INF;
  hx0 = hy0 = NAV_INF;
  for (int i = 0; i < NAV_POLY_N; i++) {
    hx0 = fminf(hx0, NAV_POLY[i][0]), hy0 = fminf(hy0, NAV_POLY[i][1]);
    x1 = fmaxf(x1, NAV_POLY[i][0]), y1 = fmaxf(y1, NAV_POLY[i][1]);
  }
  const float r = NAV_A_XY_RES;
  hnx = (int)((x1 - hx0) / r) + 1, hny = (int)((y1 - hy0) / r) + 1;
  if (hnx > HG_NX) hnx = HG_NX;
  if (hny > HG_NY) hny = HG_NY;
  /* Thân xe cách tâm trục bánh ít nhất nửa bề rộng theo MỌI hướng, nên tâm trục cách vật cản < hw + hard
   * thì không có hướng nào hợp lệ: ô đó bị chặn. (Dùng mức lỏng hơn sẽ để heuristic dẫn A* vào các khe xe
   * không lọt được và tốn hết bộ nhớ node.) */
  const float free_b = NAV_CAR_HW + q->box_hard - 2.0f, free_w = NAV_CAR_HW + q->wall_hard - 2.0f;
  const float near_b = NAV_CAR_HW + q->box_hard_near - 2.0f, near_w = NAV_CAR_HW + q->wall_hard_near - 2.0f;
  const uint16_t BLOCK = H_INF - 1;
  for (int iy = 0; iy < hny; iy++)
    for (int ix = 0; ix < hnx; ix++) {
      float x = hx0 + ix * r, y = hy0 + iy * r;
      float db = fminf(field_box(x, y), xb_d(q->xb, x, y)), dw = field_wall(x, y);
      int near = q->near_r > 0 && sqf(x - q->near_x) + sqf(y - q->near_y) < sqf(q->near_r + r);
      int fr = near ? db >= near_b && dw >= near_w : db >= free_b && dw >= free_w;
      W->hgrid[iy * hnx + ix] = !fr ? BLOCK : in_finish(x, y) ? 0 : H_INF;
    }
  /* ô gần các điểm nhập lại của quỹ đạo base */
  if (q->base)
    for (int i = q->join_i0; i < q->join_i1; i++) {
      float px = q->base[i].x, py = q->base[i].y;
      int ix0 = (int)floorf((px - JOIN_TOL - hx0) / r), ix1 = (int)ceilf((px + JOIN_TOL - hx0) / r);
      int iy0 = (int)floorf((py - JOIN_TOL - hy0) / r), iy1 = (int)ceilf((py + JOIN_TOL - hy0) / r);
      for (int iy = iy0; iy <= iy1; iy++)
        for (int ix = ix0; ix <= ix1; ix++) {
          if (ix < 0 || iy < 0 || ix >= hnx || iy >= hny) continue;
          uint16_t *c = &W->hgrid[iy * hnx + ix];
          if (*c != BLOCK && hypotf(hx0 + ix * r - px, hy0 + iy * r - py) <= JOIN_TOL) *c = 0;
        }
    }
  /* Bellman-Ford trên lưới 8 hướng: quét xuôi rồi quét ngược tới khi không đổi (vài lượt) */
  const uint16_t c1 = (uint16_t)r, c2 = (uint16_t)(r * 1.41421356f);
  for (int pass = 0; pass < 60; pass++) {
    int changed = 0;
    for (int dir = 0; dir < 2; dir++) {
      int y0 = dir ? hny - 1 : 0, ye = dir ? -1 : hny, sy = dir ? -1 : 1;
      int x0 = dir ? hnx - 1 : 0, xe = dir ? -1 : hnx, sx = dir ? -1 : 1;
      for (int iy = y0; iy != ye; iy += sy)
        for (int ix = x0; ix != xe; ix += sx) {
          uint16_t *c = &W->hgrid[iy * hnx + ix];
          if (*c == BLOCK) continue;
          uint32_t best = *c;
          const int nb[4][3] = {{-sx, 0, c1}, {0, -sy, c1}, {-sx, -sy, c2}, {sx, -sy, c2}};
          for (int k = 0; k < 4; k++) {
            int jx = ix + nb[k][0], jy = iy + nb[k][1];
            if (jx < 0 || jy < 0 || jx >= hnx || jy >= hny) continue;
            uint16_t v = W->hgrid[jy * hnx + jx];
            if (v >= BLOCK) continue;
            if ((uint32_t)v + nb[k][2] < best) best = v + nb[k][2];
          }
          if (best < *c) *c = (uint16_t)best, changed = 1;
        }
    }
    if (!changed) break;
  }
  for (int i = 0; i < hnx * hny; i++)
    if (W->hgrid[i] == BLOCK) W->hgrid[i] = H_INF;
}

/* Heuristic tại (x, y): nhỏ nhất qua 4 điểm lưới bao quanh (giá trị + khoảng cách tới điểm lưới), để vị trí
 * sát vật cản (điểm lưới gần nhất bị chặn) vẫn có heuristic hữu hạn. Cả 4 điểm đều bị chặn (xe đứng sát box, thường
 * gặp khi cứu xe): tìm rộng ra HEUR_RING ô, không thì A* bỏ cuộc ngay với 0 node dù xe lùi / xoay ra được. Va chạm
 * vẫn được kiểm tra chính xác ở từng bước (pose_valid), heuristic chỉ dẫn hướng. */
#define HEUR_RING 2
static float heur_ring(float gx, float gy, int ix, int iy, int r0, int r1)
{
  float best = NAV_INF;
  for (int jy = iy - r0; jy <= iy + r1; jy++)
    for (int jx = ix - r0; jx <= ix + r1; jx++) {
      if (jx < 0 || jy < 0 || jx >= hnx || jy >= hny) continue;
      uint16_t v = W->hgrid[jy * hnx + jx];
      if (v == H_INF) continue;
      float d = v + NAV_A_XY_RES * hypotf(gx - jx, gy - jy);
      if (d < best) best = d;
    }
  return best;
}

static float heur(float x, float y)
{
  float gx = (x - hx0) / NAV_A_XY_RES, gy = (y - hy0) / NAV_A_XY_RES;
  int ix = (int)floorf(gx), iy = (int)floorf(gy);
  float best = heur_ring(gx, gy, ix, iy, 0, 1);
  return best < NAV_INF ? best : heur_ring(gx, gy, ix, iy, HEUR_RING, HEUR_RING + 1);
}

/* ---------------- bảng băm trạng thái + heap ---------------- */
static uint32_t state_key(float x, float y, float th)
{
  int ix = (int)floorf((x - hx0) / NAV_A_XY_RES), iy = (int)floorf((y - hy0) / NAV_A_XY_RES);
  float t = fmodf(th, NAV_2PI);
  if (t < 0) t += NAV_2PI;
  int it = (int)lroundf(t / NAV_2PI * NAV_A_TH_BINS) % NAV_A_TH_BINS;
  return ((uint32_t)(iy + 8) * 128u + (uint32_t)(ix + 8)) * NAV_A_TH_BINS + (uint32_t)it;
}

static inline float node_th(const node_t *n) { return n->th / TH_SCALE; }

static int hash_find(uint32_t key) /* trả về vị trí trong bảng (đã có node của key, hoặc ô trống) */
{
  uint32_t h = (key * 2654435761u) & (HASH_N - 1);
  for (;;) {
    uint16_t v = W->slot[h];
    if (v == EMPTY) return (int)h;
    const node_t *n = &W->nodes[v];
    if (state_key(n->x, n->y, node_th(n)) == key) return (int)h;
    h = (h + 1) & (HASH_N - 1);
  }
}

static void heap_push(uint16_t idx, uint16_t f)
{
  int i = n_heap++;
  while (i > 0) {
    int p = (i - 1) / 2;
    if (W->heap_f[p] <= f) break;
    W->heap_f[i] = W->heap_f[p], W->heap_i[i] = W->heap_i[p];
    i = p;
  }
  W->heap_f[i] = f, W->heap_i[i] = idx;
}

static uint16_t heap_pop(void)
{
  uint16_t top = W->heap_i[0], lf = W->heap_f[n_heap - 1], li = W->heap_i[n_heap - 1];
  int n = --n_heap, i = 0;
  while (1) {
    int c = 2 * i + 1;
    if (c >= n) break;
    if (c + 1 < n && W->heap_f[c + 1] < W->heap_f[c]) c++;
    if (W->heap_f[c] >= lf) break;
    W->heap_f[i] = W->heap_f[c], W->heap_i[i] = W->heap_i[c];
    i = c;
  }
  if (n > 0) W->heap_f[i] = lf, W->heap_i[i] = li;
  return top;
}

/* ---------------- kiểm tra va chạm / chi phí một đoạn ---------------- */
static inline float soft_pen(float d, float soft)
{
  float v = (soft - d) / soft;
  return v > 0 ? v * v : 0;
}

static int pose_valid(const as_query_t *q, float x, float y, float th, float *pen)
{
  float db, dw;
  body_clear_fast(x, y, th, q->xb, &db, &dw);
  int near = q->near_r > 0 && sqf(x - q->near_x) + sqf(y - q->near_y) < sqf(q->near_r);
  if (db < (near ? q->box_hard_near : q->box_hard) || dw < (near ? q->wall_hard_near : q->wall_hard)) return 0;
  *pen = soft_pen(db, NAV_BOX_SOFT) + soft_pen(dw, NAV_WALL_SOFT);
  return 1;
}

static int is_goal(const as_query_t *q, float x, float y, float th)
{
  if (in_finish(x, y) && fabsf(wrap_pi(th + NAV_PI / 2)) <= NAV_GOAL_TH_TOL) return 1;
  if (!q->base || heur(x, y) > 3 * NAV_A_XY_RES) return 0;
  for (int i = q->join_i0; i < q->join_i1; i++) {
    const nav_pt_t *p = &q->base[i];
    if (sqf(p->x - x) + sqf(p->y - y) <= JOIN_TOL * JOIN_TOL && fabsf(wrap_pi(th - p->th)) <= JOIN_TH) return 1;
  }
  return 0;
}

static int new_node(float x, float y, float th, float g, int parent, int kidx, int dir, int last)
{
  if (n_nodes >= AS_NODES || g * 2 > 65000.0f) return -1;
  node_t *n = &W->nodes[n_nodes];
  n->x = (int16_t)lroundf(x), n->y = (int16_t)lroundf(y), n->th = (int16_t)lroundf(wrap_pi(th) * TH_SCALE);
  n->g2 = (uint16_t)(g * 2), n->parent = (uint16_t)(parent < 0 ? EMPTY : parent), n->kidx = (int8_t)kidx;
  n->dm = (uint8_t)(enc_dir(dir) | enc_dir(last) << 2);
  return n_nodes++;
}

static void extract(int idx, as_result_t *res)
{
  int chain[AS_PATH_MAX], n = 0;
  while (idx >= 0 && n < AS_PATH_MAX) {
    chain[n++] = idx;
    idx = W->nodes[idx].parent == EMPTY ? -1 : W->nodes[idx].parent;
  }
  res->n = n;
  for (int i = 0; i < n; i++) {
    const node_t *nd = &W->nodes[chain[n - 1 - i]];
    res->path[i] = (as_node_t){nd->x, nd->y, node_th(nd), KAPPAS[nd->kidx], (int8_t)dec_dir(nd->dm & 3)};
  }
}

static void astar_run(const as_query_t *q, nav_pose_t start, as_result_t *res)
{
  res->ok = 0, res->n = 0, res->expanded = 0, res->created = 0;
  build_prims(q->allow_reverse);
  build_heuristic(q);
  memset(W->slot, 0xFF, sizeof W->slot);
  memset(W->closed, 0, sizeof W->closed);
  n_nodes = n_heap = 0;

  if (q->check_start) {
    float pen;
    if (!pose_valid(q, start.x, start.y, start.th, &pen)) return;
  }
  float h0 = heur(start.x, start.y);
  if (h0 >= NAV_INF) return;
  int root = new_node(start.x, start.y, start.th, 0, -1, 0, 0, 0); /* n_nodes = 0 nên luôn tạo được */
  W->slot[hash_find(state_key(W->nodes[root].x, W->nodes[root].y, node_th(&W->nodes[root])))] = (uint16_t)root;
  heap_push((uint16_t)root, (uint16_t)fminf(q->h_weight * h0 * 2, 65000.0f));

  const float L = NAV_A_STEP, rmin = NAV_R_MIN;
  while (n_heap) {
    int idx = heap_pop();
    const node_t nd = W->nodes[idx];
    float x = nd.x, y = nd.y, th = node_th(&nd), g = nd.g2 * 0.5f;
    int h = hash_find(state_key(x, y, th));
    if (W->closed[h >> 3] >> (h & 7) & 1) continue;
    W->closed[h >> 3] |= (uint8_t)(1u << (h & 7));
    res->expanded++;
    if (is_goal(q, x, y, th)) {
      extract(idx, res);
      res->ok = 1;
      res->created = n_nodes;
      return;
    }
    float c = cosf(th), s = sinf(th), kp = KAPPAS[nd.kidx];
    int last = dec_dir(nd.dm >> 2 & 3);
    for (int pi = 0; pi < n_prims; pi++) {
      const prim_t *p = &prims[pi];
      float pen = 0, wx = x, wy = y, wth = th;
      int ok = 1;
      for (int k = 0; k < NAV_A_SUBSTEPS; k++) {
        const float *o = p->sub[k];
        float pp;
        wx = x + c * o[0] - s * o[1], wy = y + s * o[0] + c * o[1], wth = th + o[2];
        if (!pose_valid(q, wx, wy, wth, &pp)) {
          ok = 0;
          break;
        }
        pen += pp;
      }
      if (!ok) continue;
      pen /= NAV_A_SUBSTEPS;
      /* làm tròn đúng như khi lưu node, để khoá trạng thái luôn tính từ cùng một toạ độ */
      wx = (float)lroundf(wx), wy = (float)lroundf(wy), wth = lroundf(wrap_pi(wth) * TH_SCALE) / TH_SCALE;
      int hs = hash_find(state_key(wx, wy, wth));
      if (W->closed[hs >> 3] >> (hs & 7) & 1) continue;
      float step;
      int move;
      if (p->dir == 0) {
        step = NAV_RCV_W_SPIN * p->ang + L * NAV_A_W_SOFT * pen;
        move = last;
      } else {
        step = L * ((p->dir > 0 ? 1.0f : NAV_RCV_W_REV) + NAV_A_W_CURV * fabsf(p->k) * rmin +
                    NAV_A_W_DCURV * fabsf(p->k - kp) * rmin + NAV_A_W_SOFT * pen);
        if (last && p->dir != last) step += NAV_RCV_W_SWITCH;
        move = p->dir;
      }
      float ng = g + step;
      if (W->slot[hs] != EMPTY && ng * 2 >= W->nodes[W->slot[hs]].g2) continue;
      float hh = heur(wx, wy);
      if (hh >= NAV_INF) continue;
      int ni = new_node(wx, wy, wth, ng, idx, (int)(pi % N_KAPPA), p->dir, move);
      if (ni < 0) { /* hết bộ nhớ node */
        res->created = n_nodes;
        return;
      }
      if (p->dir == 0) W->nodes[ni].kidx = 0;
      W->slot[hs] = (uint16_t)ni;
      heap_push((uint16_t)ni, (uint16_t)fminf((ng + q->h_weight * hh) * 2, 65000.0f));
    }
  }
  res->created = n_nodes;
}

void astar_plan(const as_query_t *q, nav_pose_t start, as_result_t *res)
{
  W = (as_ws_t *)scratch_take(SCR_ASTAR);
  astar_run(q, start, res);
  W = NULL;
  scratch_release(SCR_ASTAR);
}
