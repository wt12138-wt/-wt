/**
 * PCA9685 16 路 PWM / 舵机驱动(STM32 HAL I2C 版)
 *
 * 改写自 Adafruit_PWMServoDriver(Arduino Wire 接口):
 *   Wire.beginTransmission / write / endTransmission  ->  HAL_I2C_Mem_Write
 *   Wire.requestFrom + read                           ->  HAL_I2C_Mem_Read
 *   delay()                                           ->  HAL_Delay()
 */
#include "Adafruit_PWMServoDriver.h"

static I2C_HandleTypeDef *pca_hi2c = NULL;   /* 保存总线句柄(I2C2) */
static uint8_t pca_addr = PCA9685_ADDR_DEFAULT; /* 7 位地址 */

/* 写单个寄存器:HAL 的地址参数要 8 位(7 位地址 << 1) */
static HAL_StatusTypeDef pca_write8(uint8_t reg, uint8_t val)
{
  if (pca_hi2c == NULL)
  {
    return HAL_ERROR;
  }
  return HAL_I2C_Mem_Write(pca_hi2c, (uint16_t)(pca_addr << 1), reg,
                           I2C_MEMADD_SIZE_8BIT, &val, 1U,
                           PCA9685_I2C_TIMEOUT);
}

/* 连续写多个寄存器(从 reg 开始,自动递增) */
static HAL_StatusTypeDef pca_write_buf(uint8_t reg, const uint8_t *buf, uint16_t len)
{
  if (pca_hi2c == NULL)
  {
    return HAL_ERROR;
  }
  return HAL_I2C_Mem_Write(pca_hi2c, (uint16_t)(pca_addr << 1), reg,
                           I2C_MEMADD_SIZE_8BIT, (uint8_t *)buf, len,
                           PCA9685_I2C_TIMEOUT);
}

/* 读单个寄存器 */
static HAL_StatusTypeDef pca_read8(uint8_t reg, uint8_t *val)
{
  if (pca_hi2c == NULL)
  {
    return HAL_ERROR;
  }
  return HAL_I2C_Mem_Read(pca_hi2c, (uint16_t)(pca_addr << 1), reg,
                          I2C_MEMADD_SIZE_8BIT, val, 1U,
                          PCA9685_I2C_TIMEOUT);
}

HAL_StatusTypeDef PCA9685_Reset(void)
{
  return pca_write8(PCA9685_MODE1, 0x00U);
}

/**
 * 设置 PWM 频率。按数据手册:
 *   prescale = round(25MHz / (4096 * freq)) - 1
 * 写 PRE_SCALE 前芯片必须先进 SLEEP(MODE1 bit4=1),
 * 写完唤醒后要等 >500us 振荡器稳定。
 * 50Hz 时 prescale = 121。
 */
HAL_StatusTypeDef PCA9685_SetFreq(float freq)
{
  HAL_StatusTypeDef st;
  uint8_t oldmode = 0, newmode;
  float prescaleval;
  uint8_t prescale;

  if (pca_hi2c == NULL)
  {
    return HAL_ERROR;
  }
  if ((freq < 24.0f) || (freq > 1526.0f))
  {
    return HAL_ERROR;
  }

  prescaleval = 25000000.0f / 4096.0f / freq - 1.0f;
  prescale = (uint8_t)(prescaleval + 0.5f);

  st = pca_read8(PCA9685_MODE1, &oldmode);
  if (st != HAL_OK)
  {
    return st;
  }

  newmode = (uint8_t)((oldmode & 0x7FU) | 0x10U);       /* SLEEP = 1 */
  st = pca_write8(PCA9685_MODE1, newmode);
  if (st != HAL_OK)
  {
    return st;
  }

  st = pca_write8(PCA9685_PRESCALE, prescale);
  if (st != HAL_OK)
  {
    return st;
  }

  st = pca_write8(PCA9685_MODE1, oldmode);              /* 唤醒 */
  if (st != HAL_OK)
  {
    return st;
  }
  HAL_Delay(5);                                         /* 等振荡器起振(>500us) */

  /* RESTART | AI(自动递增) | ALLCALL */
  return pca_write8(PCA9685_MODE1, (uint8_t)(oldmode | 0xA1U));
}

/* 初始化:保存句柄、软复位、频率设 50Hz */
HAL_StatusTypeDef PCA9685_Init(I2C_HandleTypeDef *hi2c, uint8_t addr7)
{
  HAL_StatusTypeDef st;

  if (hi2c == NULL)
  {
    return HAL_ERROR;
  }
  pca_hi2c = hi2c;
  pca_addr = addr7;

  st = PCA9685_Reset();
  if (st != HAL_OK)
  {
    return st;
  }
  return PCA9685_SetFreq(50.0f);
}

/* 通道 ch(0~15)写 ON/OFF 12 位计数:连续 4 字节 ON_L ON_H OFF_L OFF_H */
HAL_StatusTypeDef PCA9685_SetPWM(uint8_t ch, uint16_t on, uint16_t off)
{
  uint8_t buf[4];

  if (ch > 15U)
  {
    return HAL_ERROR;
  }
  buf[0] = (uint8_t)(on & 0x00FFU);
  buf[1] = (uint8_t)((on >> 8) & 0x000FU);
  buf[2] = (uint8_t)(off & 0x00FFU);
  buf[3] = (uint8_t)((off >> 8) & 0x000FU);
  return pca_write_buf((uint8_t)(LED0_ON_L + 4U * ch), buf, 4U);
}

/**
 * 舵机脉宽(us) -> 12 位计数。
 * 周期 20000us(50Hz)对应 4096 个计数:count = us * 4096 / 20000。
 *   500us -> 102, 1500us -> 307, 2500us -> 512
 * 超出 500~2500us 自动限位,防 SG90 撞限位。
 */
HAL_StatusTypeDef PCA9685_SetServoUs(uint8_t ch, uint16_t us)
{
  uint16_t count;

  if (us < PCA9685_SERVO_MIN_US)
  {
    us = PCA9685_SERVO_MIN_US;
  }
  if (us > PCA9685_SERVO_MAX_US)
  {
    us = PCA9685_SERVO_MAX_US;
  }
  count = (uint16_t)(((uint32_t)us * 4096U + 10000U) / 20000U); /* 四舍五入 */
  return PCA9685_SetPWM(ch, 0U, count);
}
