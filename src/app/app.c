/* Firmware thi đấu: khởi động phần cứng, nhịp điều khiển 1 kHz (ngắt TIM2), đọc ToF (ngắt TIM5), nút KEY, LED,
 * log BLE. Toàn bộ thuật toán điều hướng nằm trong lib/nav (xem nav.h).
 *
 * Mức ưu tiên ngắt (số nhỏ = ưu tiên cao):
 *   0  SysTick        HAL_GetTick (timeout I2C trong các ngắt bên dưới)
 *   2  TIM2  1 kHz    encoder, MPU (I2C2), KEY, nav_tick: odometry + EKF + bám quỹ đạo
 *   3  DMA / USART2   log
 *   5  TIM5  1 kHz    hỏi ToF (I2C1), đưa số đo cho nav; đọc lệnh từ web (UART2 / BLE)
 *   -  vòng lặp chính nav_background (lập nhánh né / quỹ đạo cứu, có thể mất vài trăm ms), xử lý KEY và lệnh web,
 *      LED, log, gửi khung quét.
 * ToF, KEY và lệnh "stop" của web nằm trong ngắt nên vẫn chạy trong lúc vòng lặp chính bận lập đường (phanh khẩn
 * cấp bằng M0, EKF, phát hiện box và dừng xe không bị chặn).
 * Đếm ngược trước khi chạy: bấm KEY / lệnh chạy của web (lúc bắt đầu và lúc chạy tiếp sau chỉnh xe) không cho xe chạy
 * ngay mà chờ người rút tay ra và xe đứng yên lại (xem "đếm ngược" bên dưới).
 * Giao thức với web (tools/race_web): xem tools/race_web/README.md. */
#include "app.h"

#include <math.h>

#include "encoder.h"
#include "imu.h"
#include "link.h"
#include "main.h"
#include "motion.h"
#include "nav.h"
#include "pid.h"
#include "robot_config.h"
#include "tb6612.h"
#include "timebase.h"
#include "tof.h"

extern TIM_HandleTypeDef htim2;

#define CPM             (ENC_CPR_WHEEL / WHEEL_CIRC_MM) /* xung encoder trên 1 mm */
#define WHEEL_ACC       (2500.0f * CPM)                 /* xung/s²: giới hạn gia tốc của PID vận tốc bánh */
#define WHEEL_V_MARGIN  0.9f                            /* chừa 10 % PWM cho PID bám */
#define IMU_CAL_MS      1500
#define KEY_DEBOUNCE_MS 30
#define KEY_GUARD_MS    400
#define KEY_LONG_MS     1000
#define LOG_MS          100
#define SYS_LOG_MS      1000
#define DEG2RAD_F       0.0174532925f
#define TOF_IRQ_PRIO    5 /* thấp hơn TIM2 (2) và DMA/USART (3) */
#define NS_IDLE_MS      500  /* NS khi không chạy (web biết trạng thái) */
#define NS_SCAN_MS      500  /* NS khi chạy lượt quét: khung quét SC đã có vị trí, giữ băng thông BLE */
#define RESEND_MS       50   /* gửi lại khung quét (lệnh get): tối đa 20 khung/s */
#define V_SCAN_DEF      0.15f
#define V_SCAN_MIN      0.08f
#define V_SCAN_MAX      0.30f
#define V_RACE_MIN      0.20f
#define V_RACE_LIMIT    0.75f /* trần v_max lượt thi: mô phỏng sạch 100 % tới 0,75 (0,80 có va chạm); thêm: không quá tốc độ bánh tối đa */
/* Đếm ngược trước khi chạy: xe chạy khi đã NHẢ KEY (hoặc nhận lệnh web) được START_DELAY_MS VÀ đã đứng yên liên tục
 * START_STILL_MS. Lâu quá START_TIMEOUT_MS (tính từ lúc nhả) mà xe vẫn chưa đứng yên (đang bị cầm) thì huỷ. */
#define START_DELAY_MS   1500
#define START_STILL_MS   1000
#define START_TIMEOUT_MS 6000
#define STILL_COUNTS     3    /* xung encoder (0,3 mm): xê dịch hơn = xe bị đụng */
#define STILL_GZ_DPS     2.0f /* độ/s: quay nhanh hơn = xe bị lay */
#define NS_COUNT_MS      100  /* NS lúc đếm ngược: web hiện số giây còn lại */
#define CAL_MS           3000 /* hiệu chỉnh tại vạch xuất phát: đo bias gyro + kiểm tra ToF trong chừng này */
#define CAL_SETTLE_MS    500  /* ...sau khi xe đã đứng yên chừng này (vừa đặt xe / vừa chạm tay) */
#define CAL_TIMEOUT_MS   10000
#define MAP_SOFT_GAIN    1.0f /* trọng số biên mềm khi lập lại quỹ đạo theo map đo được (như lập quỹ đạo trên máy tính) */
#define TR_STEP          3    /* gửi quỹ đạo cho web: mỗi 3 điểm (30 mm) */

static const float TOF_G[TOF_COUNT] = TOF_GAIN, TOF_O[TOF_COUNT] = TOF_OFF;
static volatile int driving;
static int sensors_ok;
static volatile int key_evt;                  /* ngắt -> vòng lặp chính: 0 = không, 1 = bấm, 2 = giữ */
static int ns_now;                             /* gửi NS ngay ở lần log kế tiếp (sau khi đổi trạng thái) */
static volatile uint32_t isr_max, tof_isr_max; /* chu kỳ CPU dài nhất của ngắt TIM2 / TIM5 (từ lần log trước) */
static int tof_on;
static float v_wheel_max, v_scan = V_SCAN_DEF, v_race, v_fast, v_limit, t_est;
static int mode_scan; /* chế độ sẽ chạy khi bấm go / KEY ở READY */
static int sc_sent, rs_a = 1, rs_b; /* khung quét đã gửi; khung xin gửi lại rs_a..rs_b (rs_a > rs_b: không có) */
static int tr_i = -1, tb_i = -1;    /* đang gửi quỹ đạo chính / phụ cho web: điểm kế tiếp (-1 = không gửi) */
static int race_tx; /* 1 = lượt thi vẫn gửi dữ liệu về web (kiểm thử, lệnh "tx2 1"); 0 = im lặng (thi thật, mặc định) */
static volatile int key_down;      /* KEY đang bị giữ (ngắt TIM2 ghi) */
static volatile uint32_t still_ms; /* xe đứng yên liên tục bao lâu (ms, ngắt TIM2 đếm) */
/* hiệu chỉnh tại vạch xuất phát (lệnh "cal"): cal_req = đang hiệu chỉnh (chờ xe yên hoặc đang đo), cal_on = đang
 * đo: ngắt TIM5 cộng dồn số đo ToF đã hiệu chuẩn */
static int cal_req;
static volatile int cal_on;
static uint32_t cal_t0, cal_start;
static uint32_t cal_n[TOF_COUNT], cal_oor[TOF_COUNT];
static float cal_sum[TOF_COUNT], cal_sq[TOF_COUNT];

static void key_tick(void);
static void still_tick(void);
static void cmd_poll(void);

/* ============================ đo RAM trống (kiểm chứng trên xe) ============================ */
/* Lúc khởi động tô mẫu vào vùng RAM trống giữa heap và stack (stack đi xuống, heap của newlib đi lên từ _end). Đoạn
 * mẫu liên tục dài nhất còn lại = khoảng trống nhỏ nhất từng có giữa heap và stack (tính cả lúc các ngắt lồng nhau
 * trên cùng stack). Báo trong dòng SYS. */
#define RAM_PATTERN 0xA5C3A5C3u
extern uint32_t _end, _estack; /* từ linker script */

static void ram_paint(void)
{
  uint32_t *p = &_end, *top = (uint32_t *)__get_MSP() - 64; /* chừa khung stack hiện tại */
  while (p < top) *p++ = RAM_PATTERN;
}

static uint32_t ram_free_min(void)
{
  uint32_t best = 0, run = 0;
  for (const volatile uint32_t *p = &_end; p < &_estack; p++) {
    if (*p == RAM_PATTERN) {
      if (++run > best) best = run;
    } else {
      run = 0;
    }
  }
  return best * 4;
}

/* ============================ nhịp 1 kHz (ngắt TIM2) ============================ */
void HAL_TIM_PeriodElapsedCallback(TIM_HandleTypeDef *h)
{
  if (h != &htim2) return;
  uint32_t t0 = cyc_now();
  key_tick(); /* trước nav_tick: lệnh dừng có tác dụng ngay ở nhịp này */
  encoder_update();
  imu_step(driving);
  nav_sense_t s = {.enc_l = encoder_count(SIDE_L),
                   .enc_r = encoder_count(SIDE_R),
                   .yaw = imu_ok() ? imu_att()->yaw * DEG2RAD_F : 0.0f,
                   .imu_ok = imu_ok() && imu_live()};
  nav_cmd_t c = {0, 0, 0};
  nav_tick(&s, &c);
  if (c.drive) {
    motion_vel_set(c.v_l * CPM, c.v_r * CPM, WHEEL_ACC);
    driving = 1;
  } else if (driving) {
    motion_stop(); /* thả trôi: nhấc xe lên được ngay */
    driving = 0;
  }
  motion_step(0.001f);
  still_tick();
  uint32_t d = cyc_now() - t0;
  if (d > isr_max) isr_max = d;
}

/* Xe đứng yên: encoder không xê dịch quá STILL_COUNTS so với mốc và gyro không quay (tay đặt / đè lên xe làm xe lay). */
static void still_tick(void)
{
  static int32_t ref[2];
  int32_t dl = encoder_count(SIDE_L) - ref[0], dr = encoder_count(SIDE_R) - ref[1];
  int moved = dl > STILL_COUNTS || dl < -STILL_COUNTS || dr > STILL_COUNTS || dr < -STILL_COUNTS ||
              (imu_ok() && imu_live() && fabsf(imu_att()->gz) > STILL_GZ_DPS);
  if (moved) {
    ref[0] = encoder_count(SIDE_L), ref[1] = encoder_count(SIDE_R);
    still_ms = 0;
  } else if (still_ms < 100000) {
    still_ms++;
  }
}

/* ============================ ToF: 1 kHz (ngắt TIM5, ưu tiên thấp) ============================ */
/* Mỗi ngắt hỏi một cảm biến (5 cảm biến -> mỗi cảm biến 5 ms một lần, cảm biến đo ~33 ms/lần). Chỉ ngắt này
 * dùng I2C1 sau khi khởi tạo. Hàng đợi số đo của nav: ngắt này ghi, ngắt TIM2 đọc. */
void TIM5_IRQHandler(void)
{
  TIM5->SR = ~TIM_SR_UIF;
  uint32_t t0 = cyc_now();
  cmd_poll();
  int i = tof_on ? tof_poll_one() : -1;
  if (i >= 0) {
    /* Số đo rất gần cộng hiệu chuẩn có thể ra <= 0 (M0: thô <= 28 mm), mà nav hiểu <= 0 là "ngoài tầm" -> phanh
     * khẩn cấp tự nhả đúng lúc vật cản gần nhất. Kẹp về 1 mm; chỉ -1 thật (ngoài tầm) mới gửi -1. */
    int16_t raw = tof_mm(i);
    float mm = raw > 0 ? fmaxf(1.0f, TOF_G[i] * raw + TOF_O[i]) : -1.0f;
    nav_tof(i, mm);
    if (cal_on) {
      if (mm > 0) cal_n[i]++, cal_sum[i] += mm, cal_sq[i] += mm * mm;
      else cal_oor[i]++;
    }
  }
  uint32_t d = cyc_now() - t0;
  if (d > tof_isr_max) tof_isr_max = d;
}

static void tof_timer_start(void)
{
  __HAL_RCC_TIM5_CLK_ENABLE();
  TIM5->CR1 = 0;
  TIM5->PSC = 99;  /* 100 MHz (APB1 x2) / 100 = 1 MHz */
  TIM5->ARR = 999; /* 1 kHz */
  TIM5->EGR = TIM_EGR_UG;
  TIM5->SR = 0;
  TIM5->DIER = TIM_DIER_UIE;
  HAL_NVIC_SetPriority(TIM5_IRQn, TOF_IRQ_PRIO, 0);
  HAL_NVIC_EnableIRQ(TIM5_IRQn);
  TIM5->CR1 = TIM_CR1_CEN;
}

/* ============================ khởi động ============================ */
static void load_params(void)
{
  pid_gains = (pid_gains_t){.kp = PID_KP, .ki = PID_KI, .kd = PID_KD};
  ff_model = (ff_model_t){.dead = {FF_DEAD_L, FF_DEAD_R}, .kv = {FF_KV_L, FF_KV_R}, .stat = {FF_STAT_L, FF_STAT_R}};
}

/* Vận tốc bánh tối đa (m/s) theo mô hình động cơ đã đo: PWM 100 % -> (100 - dead) * kv xung/s. */
static float wheel_vmax(void)
{
  float l = (100.0f - FF_DEAD_L) * FF_KV_L, r = (100.0f - FF_DEAD_R) * FF_KV_R;
  return WHEEL_V_MARGIN * (l < r ? l : r) / CPM / 1000.0f;
}

static void led(int on) { HAL_GPIO_WritePin(GPIOC, GPIO_PIN_13, on ? GPIO_PIN_RESET : GPIO_PIN_SET); }

/* ============================ nút KEY (đọc trong ngắt TIM2) ============================ */
/* Đang chạy / sẵn sàng: tác dụng ngay khi nhấn. Đang chạy thì động cơ tắt ngay trong ngắt (nav_stop_now), còn việc
 * chuyển sang PAUSED do vòng lặp chính làm (nav_key) khi rảnh. Sẵn sàng: bắt đầu đếm ngược (xe chạy sau khi nhả KEY
 * và đứng yên, xem "đếm ngược").
 * Đang dừng để chỉnh xe: nhả ra trước KEY_LONG_MS = bấm (chạy tiếp từ vị trí tự định vị),
 * giữ đủ KEY_LONG_MS = giữ (chạy tiếp từ vạch xe tự đếm + vị trí trong bảng chỉnh xe); cũng qua đếm ngược.
 * Đang đếm ngược: nhấn KEY = huỷ.
 * Sự kiện trước chưa được vòng lặp chính xử lý thì bỏ qua lần nhấn mới. */
static void key_post(int kind, uint32_t now, uint32_t *t_act)
{
  if (key_evt) return;
  if (kind == 1 && nav_state() == NAV_RUN) nav_stop_now();
  key_evt = kind;
  *t_act = now;
}

static void key_tick(void)
{
  static int stable = 1, last_raw = 1, armed, was_pending;
  static uint32_t t_change, t_down, t_act;
  int raw = HAL_GPIO_ReadPin(KEY_GPIO_Port, KEY_Pin) == GPIO_PIN_SET; /* kéo lên: nhả = 1 */
  uint32_t now = HAL_GetTick();
  /* Thời gian chống bấm đúp tính từ lúc vòng lặp chính XỬ LÝ xong sự kiện (nó có thể bận lập đường lâu), không
   * phải lúc nhấn: tránh lần nhấn "cho chắc" ngay sau khi xe vào PAUSED thành lệnh chạy tiếp. Trong lúc chờ xử lý,
   * LED chớp nhanh (ghi ngay trong ngắt) để người bấm biết đã nhận. */
  if (key_evt) {
    led(now % 100 < 50);
  } else if (was_pending) {
    t_act = now;
  }
  was_pending = key_evt != 0;
  if (raw != last_raw) last_raw = raw, t_change = now;
  if (raw != stable && now - t_change >= KEY_DEBOUNCE_MS) {
    stable = raw;
    if (!stable) { /* vừa nhấn */
      t_down = now;
      armed = 0;
      if (now - t_act >= KEY_GUARD_MS && !key_evt) {
        if (nav_state() == NAV_PAUSED) armed = 1; /* chờ xem bấm hay giữ */
        else key_post(1, now, &t_act);
      }
    } else if (armed) { /* nhả ra sớm: bấm */
      armed = 0;
      key_post(1, now, &t_act);
    }
  }
  if (armed && !stable && now - t_down >= KEY_LONG_MS) { /* giữ đủ lâu */
    armed = 0;
    key_post(2, now, &t_act);
  }
  key_down = !stable;
}

/* ============================ đếm ngược trước khi chạy ============================ */
/* Bấm KEY / lệnh web để chạy (READY) hoặc chạy tiếp (PAUSED): chưa gọi nav_key ngay mà đếm ngược. Xe chạy khi
 *   - đã nhả KEY (hoặc nhận lệnh web) được START_DELAY_MS: kịp rút tay ra, và
 *   - xe đã đứng yên liên tục START_STILL_MS: gyro tự bù trôi lại sau cú chạm tay (imu_step khi không chạy), lúc
 *     chỉnh xe thì tự định vị ToF (mỗi 300 ms) được tính lại khi tay không còn che cảm biến / lay xe.
 * Nhấn KEY / lệnh stop trong lúc đếm = huỷ. Quá START_TIMEOUT_MS mà xe chưa đứng yên = huỷ (xe đang bị cầm).
 * Toàn bộ ở vòng lặp chính (nav vẫn ở READY / PAUSED, động cơ tắt); web thấy trạng thái 5 trong dòng NS. */
enum { CD_NONE = 0, CD_GO, CD_RESUME, CD_RESUME_TABLE };
enum { CD_CANCEL_USER = 1, CD_CANCEL_MOVING = 2 };
static int cd_kind;    /* CD_NONE = không đếm */
static uint32_t cd_t0; /* mốc đếm: lúc nhả KEY / nhận lệnh */

static void cd_begin(int kind)
{
  cd_kind = kind;
  cd_t0 = HAL_GetTick();
  link_printf("EV,%lu,ARM,%.1f,%d,0\n", (unsigned long)nav_time_ms(), START_DELAY_MS / 1000.0f, kind);
}

static void cd_cancel(int why)
{
  if (!cd_kind) return;
  cd_kind = CD_NONE;
  link_printf("EV,%lu,ARM_CANCEL,%d,0,0\n", (unsigned long)nav_time_ms(), why);
}

/* ms còn lại (ước tính: xe giữ yên từ giờ) */
static uint32_t cd_left(void)
{
  if (key_down) return START_DELAY_MS;
  uint32_t el = HAL_GetTick() - cd_t0, st = still_ms;
  uint32_t a = el < START_DELAY_MS ? START_DELAY_MS - el : 0, b = st < START_STILL_MS ? START_STILL_MS - st : 0;
  return a > b ? a : b;
}

static void cd_update(void)
{
  if (!cd_kind) return;
  if (key_down) cd_t0 = HAL_GetTick(); /* còn giữ KEY: tính từ lúc nhả */
  nav_state_t want = cd_kind == CD_GO ? NAV_READY : NAV_PAUSED;
  if (nav_state() != want) { /* không xảy ra (chỉ nav_key đổi được trạng thái này) */
    cd_cancel(CD_CANCEL_USER);
    return;
  }
  if (!cd_left()) {
    int long_press = cd_kind == CD_RESUME_TABLE;
    if (cd_kind == CD_GO && mode_scan) sc_sent = 0; /* lượt quét mới: gửi lại từ khung 0 */
    cd_kind = CD_NONE;
    nav_key(long_press);
  } else if (HAL_GetTick() - cd_t0 > START_TIMEOUT_MS) {
    cd_cancel(CD_CANCEL_MOVING);
  }
}

/* ============================ hiệu chỉnh tại vạch xuất phát ============================ */
/* Lệnh "cal" (READY; xe đặt đúng vị trí xuất phát và để yên). Chờ xe đứng yên CAL_SETTLE_MS rồi đo CAL_MS:
 *   - MPU: đo lại bias gyro z = trung bình lúc đứng yên (MPU đã ấm, đo lâu hơn lúc bật nguồn) và độ nhiễu
 *   - ToF: trung bình / độ nhiễu / số lần ngoài tầm từng cảm biến, kèm khoảng cách mong đợi từ vị trí xuất phát theo
 *     map chuẩn. Chỉ để KIỂM TRA (cảm biến sống, nhiễu, xe đặt đúng chỗ): từ vạch xuất phát các cảm biến chỉ thấy mép
 *     box (L45 box 1, M0 box 3, R45 box 2; L90 / R90 không thấy gì) nên không đủ chính xác để tự sửa hệ số ToF.
 * Xe bị động trong lúc đo: đo lại từ đầu khi xe yên trở lại (quá CAL_TIMEOUT_MS thì thôi, không đổi gì).
 * Hệ số quãng đường / gyro thì EKF tự học khi xe chạy (dòng SYS), không đo được lúc đứng yên.
 * Kết quả: CALT,i,số mẫu,số lần ngoài tầm,trung bình,độ nhiễu,mong đợi (mỗi cảm biến) rồi
 *          CAL,kết quả,số mẫu gyro,bias cũ,bias mới,độ nhiễu gyro (độ/s). Kết quả 0 = xong, 1 = xe không yên,
 *          2 = không có MPU (ToF vẫn báo), 3 = huỷ. */
enum { CAL_OK = 0, CAL_MOVED, CAL_NO_IMU, CAL_USER };

static void cal_begin(void)
{
  cal_req = 1, cal_on = 0;
  cal_start = HAL_GetTick();
  link_printf("EV,%lu,CAL_START,%.1f,0,0\n", (unsigned long)nav_time_ms(), CAL_MS / 1000.0f);
}

static void cal_measure(int on) /* bắt đầu (lại) / dừng đo */
{
  cal_on = 0;
  __DMB();
  if (!on) return;
  for (int i = 0; i < TOF_COUNT; i++) cal_n[i] = cal_oor[i] = 0, cal_sum[i] = cal_sq[i] = 0;
  if (imu_ok()) imu_bias_begin();
  cal_t0 = HAL_GetTick();
  __DMB();
  cal_on = 1;
}

static void cal_finish(int why)
{
  int measured = cal_on;
  cal_measure(0);
  cal_req = 0;
  float mean = 0, noise = 0, old = 0;
  int n = imu_ok() ? imu_bias_end(why == CAL_OK && measured, &mean, &noise, &old) : 0; /* luôn tắt cộng dồn */
  if (why != CAL_OK) {
    link_printf("CAL,%d,0,0,0,0\n", why);
    return;
  }
  for (int i = 0; i < TOF_COUNT; i++) {
    uint32_t k = cal_n[i];
    float m = k ? cal_sum[i] / k : -1, sd = k > 1 ? sqrtf(fmaxf(0, cal_sq[i] / k - m * m)) : 0;
    link_printf("CALT,%d,%lu,%lu,%.1f,%.1f,%.1f\n", i, (unsigned long)k, (unsigned long)cal_oor[i], m, sd,
                nav_start_tof_expected(i));
  }
  link_printf("CAL,%d,%d,%.4f,%.4f,%.4f\n", n ? CAL_OK : CAL_NO_IMU, n, old, mean, noise);
}

static uint32_t cal_left(void) /* ms đo còn lại (chưa đo: cả CAL_MS) */
{
  uint32_t el = cal_on ? HAL_GetTick() - cal_t0 : 0;
  return el < CAL_MS ? CAL_MS - el : 0;
}

static void cal_update(void)
{
  if (!cal_req) return;
  uint32_t now = HAL_GetTick(), st = still_ms;
  if (cal_on && st + 20 < now - cal_t0) cal_measure(0); /* xe bị động trong lúc đo: chờ yên rồi đo lại */
  if (!cal_on && st >= CAL_SETTLE_MS) cal_measure(1);
  if (cal_on && now - cal_t0 >= CAL_MS) cal_finish(CAL_OK);
  else if (now - cal_start > CAL_TIMEOUT_MS) cal_finish(CAL_MOVED);
}

/* ============================ lệnh từ web ============================ */
/* Đọc trong ngắt TIM5 (ưu tiên thấp nhưng vẫn cắt ngang vòng lặp chính đang lập đường): "stop" tắt động cơ ngay
 * (nav_stop_now, giống KEY); mọi lệnh được xếp hàng cho vòng lặp chính xử lý (chuyển trạng thái, trả lời). */
enum {
  C_PING = 1, C_INFO, C_SCAN, C_RACE, C_GO, C_STOP, C_KEY, C_KEYLONG, C_READY, C_GET, C_CAL, C_RESET,
  C_BOX, C_REPLAN, C_MAPRESET, C_TRAJ, C_TX2
};
typedef struct {
  uint8_t op;
  float v, v2;
  int a, b;
} cmd_t;
#define CMDQ_N 8
static cmd_t cmdq[CMDQ_N];
static volatile uint32_t cmdq_w, cmdq_r; /* ngắt TIM5 ghi, vòng lặp chính đọc */

static int word_is(const char *s, const char *w)
{
  while (*w && *s == *w) s++, w++;
  return !*w && (*s == 0 || *s == ' ');
}

/* Đọc số trong ngắt: KHÔNG dùng strtof / strtol của newlib (có thể cấp phát heap, mà vòng lặp chính cũng cấp phát
 * qua printf số thực -> hỏng heap). Số thực dạng 0.15 (chấp nhận cả dấu phẩy); không có số: trả về -1. */
static float parse_float(const char **ps)
{
  const char *s = *ps;
  while (*s == ' ') s++;
  float v = 0, k = 1, sg = 1;
  int any = 0;
  if (*s == '-') sg = -1, s++;
  while (*s >= '0' && *s <= '9') v = v * 10 + (float)(*s++ - '0'), any = 1;
  if (*s == '.' || *s == ',')
    for (s++; *s >= '0' && *s <= '9'; s++) k *= 0.1f, v += (float)(*s - '0') * k, any = 1;
  *ps = s;
  return any ? sg * v : -1.0f;
}

static int parse_int(const char **ps)
{
  const char *s = *ps;
  while (*s == ' ') s++;
  int v = 0, any = 0;
  while (*s >= '0' && *s <= '9') {
    if (v < 100000) v = v * 10 + (*s - '0');
    s++, any = 1;
  }
  *ps = s;
  return any ? v : -1;
}

static void cmd_poll(void)
{
  char line[64];
  while (link_read_line(line, sizeof line)) {
    static const struct {
      const char *w;
      uint8_t op;
    } T[] = {{"ping", C_PING}, {"info", C_INFO},   {"scan", C_SCAN},       {"race", C_RACE},   {"go", C_GO},
             {"stop", C_STOP}, {"key", C_KEY},     {"keylong", C_KEYLONG}, {"ready", C_READY}, {"get", C_GET},
             {"cal", C_CAL},   {"reset", C_RESET}, {"box", C_BOX},       {"replan", C_REPLAN},
             {"mapreset", C_MAPRESET}, {"traj", C_TRAJ}, {"tx2", C_TX2}};
    cmd_t c = {0};
    for (unsigned k = 0; k < sizeof T / sizeof T[0]; k++)
      if (word_is(line, T[k].w)) c.op = T[k].op;
    if (!c.op) continue;
    const char *arg = line;
    while (*arg && *arg != ' ') arg++;
    if (c.op == C_SCAN || c.op == C_RACE) c.v = parse_float(&arg);
    if (c.op == C_RACE) c.v2 = parse_float(&arg); /* v đoạn thoáng, không có: -1 (giữ như cũ) */
    if (c.op == C_BOX) { /* box <id> <x> <y> (mm) */
      c.a = parse_int(&arg);
      c.v = parse_float(&arg);
      c.v2 = parse_float(&arg);
    }
    if (c.op == C_GET) {
      c.a = parse_int(&arg);
      c.b = parse_int(&arg);
    }
    if (c.op == C_TX2) c.a = parse_int(&arg); /* tx2 <0|1> */
    if ((c.op == C_STOP || c.op == C_RESET) && nav_state() == NAV_RUN) nav_stop_now(); /* ngay, không chờ vòng chính */
    if (cmdq_w - cmdq_r >= CMDQ_N) continue;                     /* đầy: bỏ */
    cmdq[cmdq_w % CMDQ_N] = c;
    __DMB();
    cmdq_w++;
  }
}

static void send_cfg(void)
{
  /* CFG,chế độ,v quét,v_max thi,trần v_max,t ước tính,v đoạn thoáng,trần v đoạn thoáng,chu vi bánh và hệ số gyro
   *     đang khai báo (robot_config.h, để web đề xuất giá trị mới từ hệ số EKF học được),1 = lượt thi vẫn gửi dữ liệu */
  link_printf("CFG,%s,%.2f,%.2f,%.2f,%.2f,%.2f,%.2f,%.2f,%.5f,%d\n", mode_scan ? "scan" : "race", v_scan, v_race,
              v_limit, t_est, v_fast, v_wheel_max, (double)WHEEL_CIRC_MM, (double)GYRO_SCALE, race_tx);
}

/* MAP,kết quả lập lại (1 đạt, 2 chưa đạt biên cứng nhưng tốt hơn, 0 không lập được, -1 chưa lập),số box dời,1 = đang
 *     dùng quỹ đạo lập lại,khoảng trống tới box / biên của quỹ đạo đang dùng,khoảng trống của quỹ đạo lập sẵn theo map
 *     đang dùng,lệch xa nhất so với quỹ đạo lập sẵn (mm),thời gian ước tính (s),1 = quỹ đạo phụ dùng được */
static void send_map(const nav_map_info_t *m)
{
  link_printf("MAP,%d,%d,%d,%.1f,%.1f,%.1f,%.1f,%.2f,%d\n", m->result, m->moved, m->custom, m->clear_box,
              m->clear_wall, m->clear_box_old, m->dev_max, m->t_est, m->backup);
}

/* Gửi một quỹ đạo cho web vẽ: <tag>,i,x,y mỗi TR_STEP điểm và điểm cuối, xong thì <tag>N,số điểm. */
static void pts_stream(int *pi, int (*get)(int, float *, float *), const char *tag)
{
  float x, y;
  while (*pi >= 0 && link_room() > 300) {
    if (!get(*pi, &x, &y)) { /* đã gửi điểm cuối */
      int n = *pi;
      while (n > 0 && !get(n - 1, &x, &y)) n--;
      link_printf("%sN,%d\n", tag, n);
      *pi = -1;
      break;
    }
    link_printf("%s,%d,%.1f,%.1f\n", tag, *pi, x, y);
    int next = *pi + TR_STEP;
    if (!get(next, &x, &y)) { /* bước tới vượt quá cuối: nhảy tới điểm cuối (nếu chưa gửi) */
      int last = *pi;
      while (get(last + 1, &x, &y)) last++;
      next = last > *pi ? last : last + 1;
    }
    *pi = next;
  }
}

/* Quỹ đạo chính (TR / TRN) rồi quỹ đạo phụ (TB / TBN) đang dùng. */
static void tr_stream(void)
{
  if (tr_i >= 0) pts_stream(&tr_i, nav_nominal_xy, "TR");
  else if (tb_i >= 0) pts_stream(&tb_i, nav_backup_xy, "TB");
}

/* v_fast chỉ dùng ở lượt thi (lượt quét chạy đều một tốc độ) */
static void set_mode(int scan, float v, float vf)
{
  float t = nav_set_profile(scan, v, vf);
  if (t < 0) return;
  mode_scan = scan, t_est = t;
  if (scan) {
    v_scan = v;
  } else {
    v_race = v;
    v_fast = fminf(fmaxf(vf, v), v_wheel_max);
  }
}

/* Khung quét: gửi khung mới (trực tiếp) và khung xin lại (lệnh get). */

static int send_frame(int seq)
{
  nav_scan_frame_t f;
  if (!nav_scan_get(seq, &f)) return 0;
  link_printf("SC,%d,%lu,%d,%d,%d,%d,%d,%d,%d,%d,%u,%u,%u,%u,%u\n", seq, (unsigned long)f.t10 * 10UL, f.x, f.y,
              f.th, f.r[0], f.r[1], f.r[2], f.r[3], f.r[4], f.age2[0] * 2U, f.age2[1] * 2U, f.age2[2] * 2U,
              f.age2[3] * 2U, f.age2[4] * 2U);
  return 1;
}

static void scan_stream(void)
{
  static uint32_t t_rs;
  int n = nav_scan_count();
  if (n < sc_sent) sc_sent = 0; /* lượt quét mới */
  while (sc_sent < n && link_room() > 200) send_frame(sc_sent++);
  uint32_t now = HAL_GetTick();
  if (rs_a <= rs_b && now - t_rs >= RESEND_MS && link_room() > 400) {
    t_rs = now;
    if (!send_frame(rs_a)) rs_b = -1; /* ngoài số khung đang giữ: thôi */
    rs_a++;
  }
}

static void cmd_run(const nav_status_t *st)
{
  while (cmdq_r != cmdq_w) {
    cmd_t c = cmdq[cmdq_r % CMDQ_N];
    __DMB();
    cmdq_r++;
    nav_state_t s = nav_state();
    switch (c.op) {
    case C_PING:
      link_printf("PONG,%lu\n", (unsigned long)HAL_GetTick());
      break;
    case C_INFO: {
      send_cfg();
      nav_map_info_t m;
      nav_map_status(&m);
      send_map(&m);
      break;
    }
    case C_BOX: /* vị trí box tĩnh đo được ở lượt quét (chỉ khi READY); lỗi thì báo, đúng thì im lặng */
      if (s != NAV_READY || cd_kind || cal_req || !nav_map_set_box(c.a, c.v, c.v2)) link_printf("ERR,box,%d\n", c.a);
      break;
    case C_REPLAN: /* lập lại quỹ đạo chính theo map đang dùng (có thể mất ~1 s, xe đứng yên) */
    case C_MAPRESET:
      if (s != NAV_READY || cd_kind || cal_req) {
        link_printf("ERR,%s,not ready\n", c.op == C_REPLAN ? "replan" : "mapreset");
        break;
      }
      {
        nav_map_info_t m;
        if (c.op == C_REPLAN) {
          nav_map_replan(MAP_SOFT_GAIN, &m);
        } else {
          nav_map_reset();
          nav_map_status(&m);
        }
        t_est = m.t_est;
        send_map(&m);
        send_cfg();
        tr_i = tb_i = 0; /* gửi quỹ đạo mới cho web */
      }
      break;
    case C_TRAJ:
      tr_i = tb_i = 0;
      break;
    case C_TX2: /* tx2 <0|1>: lượt thi gửi dữ liệu về web (kiểm thử) hay im lặng (thi thật) */
      if (c.a == 0 || c.a == 1) race_tx = c.a;
      else link_printf("ERR,tx2,0|1\n");
      send_cfg();
      break;
    case C_SCAN:
    case C_RACE: {
      int scan = c.op == C_SCAN;
      float lo = scan ? V_SCAN_MIN : V_RACE_MIN, hi = scan ? V_SCAN_MAX : v_limit;
      float vf = c.v2 >= 0 ? c.v2 : v_fast; /* race v [v_fast] */
      if (s != NAV_READY || cd_kind || cal_req) link_printf("ERR,%s,not ready\n", scan ? "scan" : "race");
      else if (!(c.v >= lo - 1e-4f && c.v <= hi + 1e-4f))
        link_printf("ERR,%s,v %.2f-%.2f\n", scan ? "scan" : "race", lo, hi);
      else if (!scan && !(vf >= c.v - 1e-4f && vf <= v_wheel_max + 1e-4f))
        link_printf("ERR,race,vfast %.2f-%.2f\n", c.v, v_wheel_max);
      else set_mode(scan, c.v, vf);
      send_cfg();
      break;
    }
    case C_CAL:
      if (s == NAV_READY && !cd_kind && !cal_req) cal_begin();
      else link_printf("ERR,cal,not ready\n");
      break;
    case C_RESET: /* về READY từ mọi trạng thái, xoá map quét (động cơ đã tắt trong ngắt nếu đang chạy) */
      cd_cancel(CD_CANCEL_USER);
      if (cal_req) cal_finish(CAL_USER);
      key_evt = 0;
      nav_reset();
      sc_sent = 0, rs_a = 1, rs_b = 0;
      ns_now = 1;
      send_cfg();
      break;
    case C_GO:
      if (s == NAV_READY && !cd_kind && !cal_req) cd_begin(CD_GO);
      else link_printf("ERR,go,not ready\n");
      break;
    case C_STOP: /* động cơ đã tắt trong ngắt; ở đây chuyển sang PAUSED. Đang đếm ngược / hiệu chỉnh: huỷ */
      cd_cancel(CD_CANCEL_USER);
      if (cal_req) cal_finish(CAL_USER);
      if (s == NAV_RUN) nav_key(0);
      break;
    case C_KEY:
    case C_KEYLONG:
      if (s == NAV_PAUSED && !cd_kind) cd_begin(c.op == C_KEYLONG ? CD_RESUME_TABLE : CD_RESUME);
      else link_printf("ERR,key,not paused\n");
      break;
    case C_READY:
      if (s == NAV_FINISHED || s == NAV_STUCK) nav_key(0);
      else link_printf("ERR,ready,state %d\n", st->state);
      break;
    case C_GET:
      if (c.a < 0 || c.b < c.a) link_printf("ERR,get,range\n");
      else rs_a = c.a, rs_b = c.b;
      break;
    }
  }
}

/* ============================ LED ============================ */
static void led_update(const nav_status_t *s)
{
  uint32_t t = HAL_GetTick();
  if (cd_kind) { /* đếm ngược: chớp ngắn 4 lần/giây */
    led(t % 250 < 50);
    return;
  }
  if (cal_req) { /* hiệu chỉnh: sáng dài, tắt ngắn */
    led(t % 500 < 400);
    return;
  }
  int on = 0;
  switch (s->state) {
  case NAV_READY:
    on = sensors_ok ? t % 1000 < 500 : t % 100 < 50;
    break;
  case NAV_RUN:
    on = 1;
    break;
  case NAV_PAUSED: { /* nháy k lần = vạch xe sẽ dùng khi chạy tiếp; thêm 1 chớp dài = tự định vị chưa chắc chắn
                      * (xe sẽ dùng vạch tự đếm + vị trí trong bảng). k = 0: sáng 1 s, tắt 1 s */
    int k = s->pause_line;
    if (k == 0) {
      on = t % 2000 < 1000;
    } else {
      uint32_t shorts = (uint32_t)k * 400, lng = s->reloc_ok ? 0 : 1000, cyc = shorts + lng + 1200, ph = t % cyc;
      on = ph < shorts ? ph % 400 < 200 : ph < shorts + lng ? ph < shorts + lng - 200 : 0;
    }
    break;
  }
  case NAV_FINISHED:
    on = t % 200 < 100;
    break;
  default: { /* STUCK: nháy đôi */
    uint32_t ph = t % 1000;
    on = ph < 100 || (ph >= 200 && ph < 300);
    break;
  }
  }
  led(on);
}

/* ============================ log ============================ */
static void log_update(const nav_status_t *s)
{
  static uint32_t last;
  nav_event_t e;
  while (nav_pop_event(&e))
    link_printf("EV,%lu,%s,%.1f,%.1f,%.1f\n", (unsigned long)e.t_ms, nav_event_name(e.code), e.a, e.b, e.c);
  uint32_t now = HAL_GetTick();
  /* SYS,ngắt TIM2 dài nhất (µs),ngắt ToF dài nhất (µs, kể cả lúc bị TIM2 chen),số lần gỡ bus ToF,số lần gỡ bus MPU,
   *     mặt nạ ToF không có số đo mới > 200 ms (bit i = cảm biến i),RAM trống nhỏ nhất từng có (byte),
   *     hệ số quãng đường EKF đã học,hệ số gyro đã học,độ bất định của hai hệ số - mỗi giây */
  static uint32_t last_sys;
  if (now - last_sys >= SYS_LOG_MS) {
    last_sys = now;
    uint32_t cpu = SystemCoreClock / 1000000U;
    __disable_irq();
    uint32_t a = isr_max, b = tof_isr_max;
    isr_max = tof_isr_max = 0;
    __enable_irq();
    link_printf("SYS,%lu,%lu,%lu,%lu,0x%02X,%lu,%.4f,%.4f,%.4f,%.4f\n", (unsigned long)(a / cpu),
                (unsigned long)(b / cpu), (unsigned long)tof_recover_count(), (unsigned long)imu_recover_count(),
                tof_stale_mask(200), (unsigned long)ram_free_min(), s->odo_k, s->gyro_k, s->odo_k_sd, s->gyro_k_sd);
  }
  /* hết lượt quét (về đích / kẹt / dừng chỉnh xe): báo tổng số khung để web xin lại khung thiếu */
  static int prev_state = NAV_READY;
  if (s->run_scan && prev_state == NAV_RUN && s->state != NAV_RUN && nav_scan_count() > 0) /* reset: 0 khung, thôi */
    link_printf("SCN,%d\n", nav_scan_count());
  prev_state = s->state;
  if (ns_now) ns_now = 0, last = now - 100000; /* trạng thái vừa đổi: báo ngay */
  uint32_t period = cd_kind || cal_req ? NS_COUNT_MS
                    : s->state == NAV_RUN || s->state == NAV_PAUSED ? (s->run_scan ? NS_SCAN_MS : LOG_MS)
                                                                     : NS_IDLE_MS;
  if (now - last < period) return;
  last = now;
  /* NS,t,trạng thái (5 = đang đếm ngược, 6 = đang hiệu chỉnh),chế độ,x,y,hướng(độ),v,chỉ số,vạch,độ bất định,phanh,
   *    cứu,box x,box y,lượt (0 thi / 1 quét),ms đếm ngược / hiệu chỉnh còn lại,tuyến (0 chính / 1 phụ) */
  link_printf("NS,%.2f,%d,%d,%.0f,%.0f,%.1f,%.2f,%d,%d,%.1f,%d,%d,%.0f,%.0f,%d,%lu,%d\n", s->t,
              cd_kind ? 5 : cal_req ? 6 : (int)s->state, s->mode, s->pose.x, s->pose.y, s->pose.th / DEG2RAD_F, s->v,
              s->idx, s->line, s->sigma_xy, s->braking, s->in_recovery, s->box_valid ? s->box_x : 0.0f,
              s->box_valid ? s->box_y : 0.0f, s->run_scan, (unsigned long)(cd_kind ? cd_left() : cal_req ? cal_left() : 0),
              s->route);
}

/* ============================ chương trình chính ============================ */
void app_run(void)
{
  ram_paint();
  timebase_init();
  link_init();
  encoder_init();
  tb6612_init();
  motion_init(NULL);
  load_params();
  led(1);
  link_printf("\nMICROMOUSE thi dau\n");

  /* Cảm biến: xe phải đứng yên khi hiệu chuẩn gyro */
  int tof_mask = tof_init_all(NULL);
  uint8_t who = imu_init();
  float noise = 0;
  int cal = 0;
  if (who) {
    cal = imu_calibrate(IMU_CAL_MS, NULL, &noise);
    imu_set_scale(GYRO_SCALE);
    imu_set_yaw_only(1);
  }
  sensors_ok = tof_mask == (1 << TOF_COUNT) - 1 && who && cal;
  v_wheel_max = wheel_vmax();
  nav_init(WHEEL_CIRC_MM / ENC_CPR_WHEEL, TRACK_MM, v_wheel_max);
  v_limit = fminf(V_RACE_LIMIT, v_wheel_max);
  set_mode(0, fminf(nav_default_vmax(), v_limit), nav_default_vfast()); /* mặc định: lượt thi */
  link_printf("INIT,tof=0x%02X,imu=0x%02X,cal=%d,noise=%.3f,vmax=%.2f\n", tof_mask, who, cal, noise, v_wheel_max);
  send_cfg();

  /* SysTick phải ưu tiên cao hơn TIM2: trong ngắt TIM2 có đọc I2C (MPU) dùng HAL_GetTick để chờ timeout */
  HAL_NVIC_SetPriority(SysTick_IRQn, 0, 0);
  HAL_NVIC_SetPriority(TIM2_IRQn, 2, 0);
  HAL_TIM_Base_Start_IT(&htim2);
  tof_on = tof_mask != 0;
  tof_timer_start(); /* chạy cả khi không có ToF: ngắt này còn đọc lệnh từ web */

  uint32_t t_status = 0;
  nav_status_t st;
  nav_get_status(&st);
  while (1) {
    /* KEY: ngắt đã tắt động cơ (nếu đang chạy); ở đây chuyển trạng thái, cùng tầng với nav_background.
     * Xử lý xong rồi mới xoá sự kiện, để ngắt không nhận lần nhấn mới khi trạng thái chưa đổi.
     * Bắt đầu / chạy tiếp: qua đếm ngược; đang đếm ngược: huỷ; dừng / về READY: ngay. */
    int k = key_evt;
    if (k) {
      nav_state_t s = nav_state();
      if (cal_req) cal_finish(CAL_USER);
      else if (cd_kind) cd_cancel(CD_CANCEL_USER);
      else if (s == NAV_READY) cd_begin(CD_GO);
      else if (s == NAV_PAUSED) cd_begin(k == 2 ? CD_RESUME_TABLE : CD_RESUME);
      else nav_key(k == 2);
      key_evt = 0;
    }
    cmd_run(&st);
    /* lượt vừa chạy xe đã tự sửa vị trí box lệch (MAPFIX): về READY thì lập lại quỹ đạo chính theo map đã sửa (~1 s,
     * trước khi chạy lượt sau; KEY bấm trong lúc này vẫn được nhận, xử lý ngay sau) */
    if (nav_state() == NAV_READY && !cd_kind && !cal_req && nav_map_dirty()) {
      nav_map_info_t m;
      nav_map_replan(MAP_SOFT_GAIN, &m);
      t_est = m.t_est;
      send_map(&m);
      send_cfg();
      tr_i = tb_i = 0;
    }
    cd_update();
    cal_update();
    nav_background();
    uint32_t now = HAL_GetTick();
    if (now - t_status >= 10 || ns_now) { /* ns_now: trạng thái vừa đổi, lấy mới trước khi báo */
      t_status = now;
      nav_get_status(&st);
      led_update(&st);
    }
    /* Lượt thi (lượt 2): từ lúc đếm ngược tới khi về đích / kẹt / reset không gửi gì về web, CPU dành hết cho điều
     * hướng - trừ khi web bật gửi dữ liệu để kiểm thử (lệnh "tx2 1"). Vẫn nhận lệnh (stop / reset từ web vẫn dùng được). */
    nav_state_t ns_ = nav_state();
    int mute = !mode_scan && !race_tx && (cd_kind || ns_ == NAV_RUN || ns_ == NAV_PAUSED);
    link_mute(mute);
    log_update(&st);
    if (!mute) {
      scan_stream();
      tr_stream();
    }
    link_flush();
  }
}
