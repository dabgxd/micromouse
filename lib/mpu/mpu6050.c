#include "mpu6050.h"

static bool wr(I2C_HandleTypeDef *i2c, uint8_t reg, uint8_t v)
{
  return HAL_I2C_Mem_Write(i2c, MPU6050_ADDR << 1, reg, I2C_MEMADD_SIZE_8BIT, &v, 1, 10) == HAL_OK;
}

/* Ghi cấu hình (không reset, không chờ): dùng lại sau khi bus lỗi hoặc MPU tự khởi động lại do sụt áp. */
bool mpu6050_config(I2C_HandleTypeDef *i2c)
{
  return wr(i2c, 0x6B, 0x01)    /* thức dậy, clock theo gyro X */
         && wr(i2c, 0x1A, 0x03) /* DLPF 42 Hz (gyro) / 44 Hz (accel) */
         && wr(i2c, 0x19, 0x00) /* 1 kHz / (1 + 0) */
         && wr(i2c, 0x1B, 0x08) /* ±500 dps */
         && wr(i2c, 0x1C, 0x08) /* ±4 g */
         && wr(i2c, 0x37, 0x10) /* INT: xoá khi đọc bất kỳ thanh ghi nào */
         && wr(i2c, 0x38, 0x01); /* INT khi có dữ liệu mới */
}

/* MPU còn đúng cấu hình? Sụt áp lúc động cơ khởi động làm MPU tự reset về chế độ ngủ (0x6B = 0x40):
 * nó vẫn trả lời I2C nhưng số đo đứng yên / bằng 0. */
bool mpu6050_config_ok(I2C_HandleTypeDef *i2c)
{
  uint8_t v[2];
  if (HAL_I2C_Mem_Read(i2c, MPU6050_ADDR << 1, 0x6B, I2C_MEMADD_SIZE_8BIT, v, 1, 5) != HAL_OK) return false;
  if (HAL_I2C_Mem_Read(i2c, MPU6050_ADDR << 1, 0x1B, I2C_MEMADD_SIZE_8BIT, v + 1, 1, 5) != HAL_OK) return false;
  return v[0] == 0x01 && v[1] == 0x08;
}

uint8_t mpu6050_init(I2C_HandleTypeDef *i2c)
{
  uint8_t who = 0;
  if (HAL_I2C_Mem_Read(i2c, MPU6050_ADDR << 1, 0x75, I2C_MEMADD_SIZE_8BIT, &who, 1, 10) != HAL_OK) return 0;
  wr(i2c, 0x6B, 0x80); /* reset */
  HAL_Delay(100);
  mpu6050_config(i2c);
  HAL_Delay(50);
  return who;
}

bool mpu6050_read(I2C_HandleTypeDef *i2c, mpu_raw_t *r)
{
  uint8_t b[14];
  if (HAL_I2C_Mem_Read(i2c, MPU6050_ADDR << 1, 0x3B, I2C_MEMADD_SIZE_8BIT, b, 14, 5) != HAL_OK) return false;
  int16_t *o = &r->ax;
  for (int i = 0; i < 7; i++) o[i] = (int16_t)(b[2 * i] << 8 | b[2 * i + 1]);
  return true;
}

bool mpu6050_read_gz(I2C_HandleTypeDef *i2c, int16_t *gz)
{
  uint8_t b[2];
  if (HAL_I2C_Mem_Read(i2c, MPU6050_ADDR << 1, 0x47, I2C_MEMADD_SIZE_8BIT, b, 2, 5) != HAL_OK) return false;
  *gz = (int16_t)(b[0] << 8 | b[1]);
  return true;
}
