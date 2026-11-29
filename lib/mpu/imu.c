#include "imu.h"

#include <math.h>
#include <string.h>

#include "main.h"
#include "mpu6050.h"
#include "timebase.h"

#define PI_F 3.14159265f

extern I2C_HandleTypeDef hi2c2;

static int ok, yaw_only;
static uint32_t fail_run, recovers, last_ok_tick;
static float bias[3], scale = 1.0f;
static imu_att_t att;
static float gz_prev;
static int still;
static uint32_t still_since, t_prev; /* t_prev: chu kỳ CPU */
/* đo lại bias gz trong lúc chạy ngắt (imu_bias_begin / imu_bias_end) */
static volatile int bias_acc;
static float bias_sum, bias_sq; /* float: FPU của F411 không có double */
static uint32_t bias_n;

/* Chân I2C2 về chức năng I2C, bật thêm điện trở kéo lên bên trong (hỗ trợ điện trở trên module MPU,
 * giảm nhiễu khi dây dài / gần động cơ). */
static void pins_af(void)
{
  GPIO_InitTypeDef g = {.Mode = GPIO_MODE_AF_OD, .Pull = GPIO_PULLUP, .Speed = GPIO_SPEED_FREQ_HIGH};
  g.Pin = GPIO_PIN_10; g.Alternate = GPIO_AF4_I2C2; HAL_GPIO_Init(GPIOB, &g); /* SCL */
  g.Pin = GPIO_PIN_3;  g.Alternate = GPIO_AF9_I2C2; HAL_GPIO_Init(GPIOB, &g); /* SDA */
}

static void bit_delay(void) { for (volatile int d = 0; d < 120; d++) {} } /* ~5 µs */

/* Gỡ bus I2C2 khi MPU giữ SDA ở mức thấp (bị ngắt giữa chừng một lần đọc) hoặc ngoại vi kẹt cờ BUSY
 * (lỗi đã biết của I2C trên STM32F4): tạo xung SCL tới khi SDA được thả (tối đa 16), tạo STOP,
 * reset mềm ngoại vi rồi khởi tạo lại. */
void imu_bus_recover(void)
{
  HAL_I2C_DeInit(&hi2c2);
  GPIO_InitTypeDef g = {.Mode = GPIO_MODE_OUTPUT_OD, .Pull = GPIO_PULLUP, .Speed = GPIO_SPEED_FREQ_HIGH};
  g.Pin = GPIO_PIN_10 | GPIO_PIN_3;
  HAL_GPIO_WritePin(GPIOB, GPIO_PIN_3 | GPIO_PIN_10, GPIO_PIN_SET);
  HAL_GPIO_Init(GPIOB, &g);
  bit_delay();
  for (int i = 0; i < 16 && HAL_GPIO_ReadPin(GPIOB, GPIO_PIN_3) == GPIO_PIN_RESET; i++) {
    HAL_GPIO_WritePin(GPIOB, GPIO_PIN_10, GPIO_PIN_RESET); bit_delay();
    HAL_GPIO_WritePin(GPIOB, GPIO_PIN_10, GPIO_PIN_SET);   bit_delay();
  }
  /* STOP: SDA thấp -> cao khi SCL cao */
  HAL_GPIO_WritePin(GPIOB, GPIO_PIN_10, GPIO_PIN_RESET); bit_delay();
  HAL_GPIO_WritePin(GPIOB, GPIO_PIN_3, GPIO_PIN_RESET);  bit_delay();
  HAL_GPIO_WritePin(GPIOB, GPIO_PIN_10, GPIO_PIN_SET);   bit_delay();
  HAL_GPIO_WritePin(GPIOB, GPIO_PIN_3, GPIO_PIN_SET);    bit_delay();
  __HAL_RCC_I2C2_FORCE_RESET();
  __HAL_RCC_I2C2_RELEASE_RESET();
  HAL_I2C_Init(&hi2c2);
  pins_af();
  recovers++;
}

/* Đọc MPU. Hỏng 3 lần liên tiếp -> gỡ bus và ghi lại cấu hình (không reset MPU, không chờ,
 * để vòng điều khiển 1 kHz không bị chặn). Sau mỗi 20 lần gỡ không được thì nghỉ thưa ra để khỏi tốn CPU. */
static int read_safe(mpu_raw_t *r)
{
  int good;
  if (yaw_only) {
    memset(r, 0, sizeof *r);
    good = mpu6050_read_gz(&hi2c2, &r->gz);
  } else {
    good = mpu6050_read(&hi2c2, r);
  }
  if (good) {
    fail_run = 0;
    last_ok_tick = HAL_GetTick();
    return 1;
  }
  ++fail_run;
  if (fail_run == 3 || (fail_run > 3 && fail_run % 50 == 0)) {
    imu_bus_recover();
    mpu6050_config(&hi2c2);
  }
  return 0;
}

/* Mỗi 250 ms kiểm tra MPU còn đúng cấu hình (sụt áp làm MPU tự reset về chế độ ngủ mà vẫn trả lời I2C). */
static void check_config(void)
{
  static uint32_t last;
  uint32_t now = HAL_GetTick();
  if (now - last < 250) return;
  last = now;
  if (!mpu6050_config_ok(&hi2c2)) {
    mpu6050_config(&hi2c2);
    recovers++;
  }
}

uint8_t imu_init(void)
{
  pins_af();
  uint8_t who = mpu6050_init(&hi2c2);
  if (!who) {
    imu_bus_recover();
    who = mpu6050_init(&hi2c2);
  }
  ok = who != 0;
  t_prev = cyc_now();
  return who;
}

int imu_ok(void) { return ok; }

int imu_calibrate(uint32_t ms, imu_progress_cb cb, float *noise_out)
{
  if (!ok) return 0;
  double s[3] = {0}, q2 = 0;
  int n = 0;
  uint32_t t0 = HAL_GetTick(), next = cyc_now(), last_p = 0;
  while (HAL_GetTick() - t0 < ms) {
    while ((int32_t)(cyc_now() - next) < 0) {}
    next += CYC_PER_MS;
    mpu_raw_t r;
    if (!read_safe(&r)) continue;
    float g[3] = {r.gx / MPU_GYRO_LSB_DPS, r.gy / MPU_GYRO_LSB_DPS, r.gz / MPU_GYRO_LSB_DPS};
    for (int i = 0; i < 3; i++) s[i] += g[i];
    q2 += (double)g[2] * g[2];
    n++;
    if (cb && HAL_GetTick() - last_p >= 200) {
      last_p = HAL_GetTick();
      cb((int)((HAL_GetTick() - t0) * 100 / ms));
    }
  }
  if (!n) return 0;
  for (int i = 0; i < 3; i++) bias[i] = (float)(s[i] / n);
  if (noise_out) *noise_out = sqrtf(fmaxf(0, (float)(q2 / n) - bias[2] * bias[2]));
  memset(&att, 0, sizeof att);
  gz_prev = 0;
  t_prev = cyc_now();
  return 1;
}

void imu_step(int moving)
{
  if (!ok) return;
  mpu_raw_t r;
  if (!read_safe(&r)) return;
  check_config();
  uint32_t t = cyc_now();
  float dt = (float)(t - t_prev) / SystemCoreClock;
  t_prev = t;
  /* lỡ vài ms do bus lỗi: vẫn tích phân cả khoảng hở (hình thang với số đo trước) thay vì bỏ, để yaw
   * không mất góc; hở quá 0,3 s thì bỏ (không còn tin được) */
  if (dt <= 0 || dt > 0.3f) return;
  const float k = 0.98f;
  float gx = r.gx / MPU_GYRO_LSB_DPS - bias[0];
  float gy = r.gy / MPU_GYRO_LSB_DPS - bias[1];
  float gz_raw = r.gz / MPU_GYRO_LSB_DPS;
  if (bias_acc) bias_sum += gz_raw, bias_sq += gz_raw * gz_raw, bias_n++;
  float gz = (gz_raw - bias[2]) * scale;
  float ax = r.ax / MPU_ACC_LSB_G, ay = r.ay / MPU_ACC_LSB_G, az = r.az / MPU_ACC_LSB_G;
  att.gz += dt / (0.02f + dt) * (gz - att.gz);

  uint32_t now = HAL_GetTick();
  int quiet = !moving && fabsf(att.gz) < 1.5f;
  if (!quiet) still_since = now;
  still = quiet && now - still_since > 300;
  if (still)
    bias[2] += 0.002f * (gz_raw - bias[2]); /* hằng số thời gian ~0,5 s */
  else
    att.yaw += 0.5f * (gz + gz_prev) * dt; /* tích phân hình thang */
  gz_prev = still ? 0 : gz;
  if (yaw_only) return;
  att.roll = k * (att.roll + gx * dt) + (1 - k) * atan2f(ay, az) * 180 / PI_F;
  att.pitch = k * (att.pitch + gy * dt) + (1 - k) * atan2f(-ax, sqrtf(ay * ay + az * az)) * 180 / PI_F;
}

void imu_bias_begin(void)
{
  bias_acc = 0;
  bias_sum = bias_sq = 0;
  bias_n = 0;
  bias_acc = 1;
}

int imu_bias_end(int apply, float *mean_dps, float *noise_dps, float *old_dps)
{
  bias_acc = 0;
  if (old_dps) *old_dps = bias[2];
  if (bias_n < 100) return 0;
  float m = bias_sum / bias_n;
  if (mean_dps) *mean_dps = m;
  if (noise_dps) *noise_dps = sqrtf(fmaxf(0, bias_sq / bias_n - m * m));
  if (apply) bias[2] = m;
  return (int)bias_n;
}

void imu_zero_yaw(void) { att.yaw = 0; }
void imu_set_scale(float k) { scale = k; }
void imu_set_yaw_only(int on) { yaw_only = on; }
const imu_att_t *imu_att(void) { return &att; }
void imu_get_bias(float b[3]) { memcpy(b, bias, sizeof bias); }
int imu_still(void) { return still; }
int imu_live(void) { return HAL_GetTick() - last_ok_tick < 200; }
uint32_t imu_recover_count(void) { return recovers; }
