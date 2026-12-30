/**
 * PCA9685 16 路 PWM / 舵机驱动(STM32 HAL I2C 版)
 *
 * 原版为 Adafruit 的 Arduino 库(Wire)接口,本文件改写为 STM32F1 HAL:
 *   - 挂载总线:I2C2(PB10=SCL, PB11=SDA),由上层传 I2C_HandleTypeDef*
 *   - 7 位地址 0x40(ADDR 全接地),HAL 调用内部已左移 1 位
 *   - 舵机 50Hz,脉宽 500~2500us
 */
#ifndef ADAFRUIT_PWMSERVODRIVER_H
#define ADAFRUIT_PWMSERVODRIVER_H

#include "stm32f1xx_hal.h"
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/* ADDR 引脚全接地时的 7 位地址 */
#define PCA9685_ADDR_DEFAULT    0x40U

/* 寄存器 */
#define PCA9685_SUBADR1         0x02U
#define PCA9685_SUBADR2         0x03U
#define PCA9685_SUBADR3         0x04U
#define PCA9685_MODE1           0x00U
#define PCA9685_MODE2           0x01U
#define PCA9685_PRESCALE        0xFEU

#define LED0_ON_L               0x06U   /* 通道 n 基址 = LED0_ON_L + 4*n */
#define LED0_ON_H               0x07U
#define LED0_OFF_L              0x08U
#define LED0_OFF_H              0x09U

#define ALLLED_ON_L             0xFAU
#define ALLLED_ON_H             0xFBU
#define ALLLED_OFF_L            0xFCU
#define ALLLED_OFF_H            0xFDU

/* SG90 脉宽限位(us) */
#define PCA9685_SERVO_MIN_US    500U
#define PCA9685_SERVO_MAX_US    2500U

/* I2C 单次传输超时(ms) */
#define PCA9685_I2C_TIMEOUT     100U

/* 初始化:保存总线句柄,复位芯片并把 PWM 频率设到 50Hz(舵机用) */
HAL_StatusTypeDef PCA9685_Init(I2C_HandleTypeDef *hi2c, uint8_t addr7);

/* 软复位(MODE1 清 0) */
HAL_StatusTypeDef PCA9685_Reset(void);

/* 设置 PWM 频率,典型 50Hz;范围 24 ~ 1526 Hz */
HAL_StatusTypeDef PCA9685_SetFreq(float freq);

/* 通道 ch(0~15)写 12 位 ON/OFF 计数(0~4095) */
HAL_StatusTypeDef PCA9685_SetPWM(uint8_t ch, uint16_t on, uint16_t off);

/* 通道 ch 输出指定脉宽(us),内部限位 500~2500us,供舵机用 */
HAL_StatusTypeDef PCA9685_SetServoUs(uint8_t ch, uint16_t us);

#ifdef __cplusplus
}
#endif

#endif /* ADAFRUIT_PWMSERVODRIVER_H */
