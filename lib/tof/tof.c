#include "tof.h"

#include "main.h"
#include "vl53l0x.h"

extern I2C_HandleTypeDef hi2c1;

const char *const TOF_NAME[TOF_COUNT] = {"L90", "L45", "M0", "R45", "R90"};

static GPIO_TypeDef *const XSHUT_PORT[TOF_COUNT] = {TOF_L90_XSHUT_GPIO_Port, TOF_L45_XSHUT_GPIO_Port,
                                                    TOF_M0_XSHUT_GPIO_Port, TOF_R45_XSHUT_GPIO_Port,
                                                    TOF_R90_XSHUT_GPIO_Port};
static const uint16_t XSHUT_PIN[TOF_COUNT] = {TOF_L90_XSHUT_Pin, TOF_L45_XSHUT_Pin, TOF_M0_XSHUT_Pin,
                                              TOF_R45_XSHUT_Pin, TOF_R90_XSHUT_Pin};

#define BUS_BACKOFF   100 /* gỡ bus mà vẫn kẹt: nghỉ chừng này lần gọi (~100 ms) rồi mới thử lại */
#define DUE_EARLY_MS  6   /* hỏi lại cảm biến sớm hơn chu kỳ đo chừng này (chu kỳ ~33 ms, đo nối tiếp nhau) */
#define NACK_RETRY_MS 20  /* cảm biến không trả lời (bus vẫn tốt): thử lại thưa */

static vl53l0x_t dev[TOF_COUNT];
static int ready, next;
static int16_t mm_last[TOF_COUNT] = {-1, -1, -1, -1, -1};
static volatile uint32_t seq[TOF_COUNT], t_last[TOF_COUNT];
static uint32_t due[TOF_COUNT], period_ms[TOF_COUNT], backoff;
static volatile uint32_t recovers;

static void bit_delay(void) { for (volatile int d = 0; d < 120; d++) {} } /* ~5 µs */

static inline int sda_high(void) { return HAL_GPIO_ReadPin(SDA_TOF_GPIO_Port, SDA_TOF_Pin) == GPIO_PIN_SET; }
static inline void scl(int v) { HAL_GPIO_WritePin(SCL_TOF_GPIO_Port, SCL_TOF_Pin, v ? GPIO_PIN_SET : GPIO_PIN_RESET); }
static inline void sda(int v) { HAL_GPIO_WritePin(SDA_TOF_GPIO_Port, SDA_TOF_Pin, v ? GPIO_PIN_SET : GPIO_PIN_RESET); }

/* Mọi giao dịch I2C1 đều chạy trọn trong tof_poll_one, nên lúc bắt đầu mà cờ BUSY còn bật thì bus đang bị treo. */
static inline int bus_stuck(void) { return __HAL_I2C_GET_FLAG(&hi2c1, I2C_FLAG_BUSY) != RESET; }

/* Gỡ bus I2C1 khi một cảm biến giữ SDA thấp (lần đọc bị cắt ngang do nhiễu) hoặc ngoại vi kẹt cờ BUSY.
 * Tạo xung SCL; mỗi khi SDA cao thì thử tạo STOP. Nếu cảm biến còn đang gửi dở một byte, bit kế tiếp của nó có thể
 * kéo SDA thấp làm STOP hỏng -> tạo xung tiếp (tối đa 2 byte): tới ô ACK, SDA thả = NACK, cảm biến nhả bus.
 * Sau đó reset ngoại vi và khởi tạo lại. Cảm biến không bị reset nên vẫn giữ địa chỉ riêng và vẫn đo liên tục. */
static void bus_recover(void)
{
  HAL_I2C_DeInit(&hi2c1);
  GPIO_InitTypeDef g = {.Mode = GPIO_MODE_OUTPUT_OD, .Pull = GPIO_PULLUP, .Speed = GPIO_SPEED_FREQ_HIGH};
  g.Pin = SCL_TOF_Pin | SDA_TOF_Pin;
  HAL_GPIO_WritePin(SCL_TOF_GPIO_Port, SCL_TOF_Pin | SDA_TOF_Pin, GPIO_PIN_SET);
  HAL_GPIO_Init(SCL_TOF_GPIO_Port, &g);
  bit_delay();
  for (int i = 0; i < 18; i++) {
    if (sda_high()) { /* STOP: SDA thấp -> cao khi SCL cao */
      scl(0); bit_delay();
      sda(0); bit_delay();
      scl(1); bit_delay();
      sda(1); bit_delay();
      if (sda_high()) break; /* bus rảnh */
    }
    scl(0); bit_delay();
    scl(1); bit_delay();
  }
  __HAL_RCC_I2C1_FORCE_RESET();
  __HAL_RCC_I2C1_RELEASE_RESET();
  HAL_I2C_Init(&hi2c1); /* MspInit đưa PB8/PB9 về chức năng I2C */
  recovers++;
}

int tof_init_all(tof_init_cb cb)
{
  for (int i = 0; i < TOF_COUNT; i++) HAL_GPIO_WritePin(XSHUT_PORT[i], XSHUT_PIN[i], GPIO_PIN_RESET);
  HAL_Delay(10);
  ready = 0;
  for (int i = 0; i < TOF_COUNT; i++) {
    mm_last[i] = -1;
    HAL_GPIO_WritePin(XSHUT_PORT[i], XSHUT_PIN[i], GPIO_PIN_SET);
    HAL_Delay(3);
    dev[i] = (vl53l0x_t){.i2c = &hi2c1, .addr = VL53L0X_DEFAULT_ADDR};
    int ok = 0;
    if (vl53l0x_set_address(&dev[i], TOF_ADDR_BASE + i))
      ok = vl53l0x_init(&dev[i]) && vl53l0x_start_continuous(&dev[i]);
    else
      HAL_GPIO_WritePin(XSHUT_PORT[i], XSHUT_PIN[i], GPIO_PIN_RESET); /* tắt lại để không tranh địa chỉ 0x29 */
    if (ok) ready |= 1 << i;
    uint32_t p = dev[i].budget_us / 1000U;
    period_ms[i] = p > DUE_EARLY_MS + 4 ? p : DUE_EARLY_MS + 4;
    due[i] = t_last[i] = HAL_GetTick();
    if (cb) cb(i, ok ? dev[i].addr : 0, ok);
  }
  return ready;
}

int tof_poll_one(void)
{
  if (backoff) {
    backoff--;
    return -1;
  }
  if (bus_stuck()) { /* treo từ lần trước (hoặc nhiễu ngoài giao dịch): gỡ ngay, không để HAL chờ BUSY 25 ms */
    bus_recover();
    if (bus_stuck()) backoff = BUS_BACKOFF;
    return -1;
  }
  /* Cảm biến kế tiếp (vòng tròn) đã tới lúc có thể có số đo mới. Chưa tới thì không hỏi: phần lớn lần hỏi trạng
   * thái sẽ là "chưa có", mà mỗi lần hỏi tốn ~0,1 ms CPU chờ bus. */
  uint32_t now = HAL_GetTick();
  int i = -1;
  for (int k = 0; k < TOF_COUNT; k++) {
    int j = next;
    next = (next + 1) % TOF_COUNT;
    if ((ready >> j & 1) && (int32_t)(now - due[j]) >= 0) {
      i = j;
      break;
    }
  }
  if (i < 0) return -1;
  uint16_t mm;
  uint8_t status;
  dev[i].ok = true;
  int got = vl53l0x_poll(&dev[i], &mm, &status);
  if (!dev[i].ok) { /* lỗi I2C (không phải "chưa có số đo") */
    if ((hi2c1.ErrorCode & HAL_I2C_ERROR_AF) && !bus_stuck()) {
      due[i] = now + NACK_RETRY_MS; /* riêng cảm biến này không trả lời, bus vẫn tốt */
    } else {
      bus_recover(); /* lỗi mức bus (timeout, BERR, ARLO, BUSY kẹt): gỡ ngay */
      if (bus_stuck()) backoff = BUS_BACKOFF;
    }
    return -1;
  }
  if (!got) return -1;
  t_last[i] = now;
  due[i] = now + period_ms[i] - DUE_EARLY_MS;
  mm_last[i] = mm < 8000 ? (int16_t)mm : -1; /* 8190/8191 = ngoài tầm */
  seq[i]++;
  return i;
}

uint32_t tof_recover_count(void) { return recovers; }

int tof_stale_mask(uint32_t max_age_ms)
{
  uint32_t now = HAL_GetTick();
  int m = 0;
  for (int i = 0; i < TOF_COUNT; i++)
    if (!(ready >> i & 1) || now - t_last[i] > max_age_ms) m |= 1 << i;
  return m;
}

int16_t tof_mm(int idx) { return mm_last[idx]; }

uint32_t tof_seq(int idx) { return seq[idx]; }

int tof_ready_mask(void) { return ready; }
