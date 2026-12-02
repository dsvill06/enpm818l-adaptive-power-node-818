#ifndef ADXL345_H
#define ADXL345_H
#include "stm32f4xx_hal.h"

#define ADXL_REG_DEVID       0x00
#define ADXL_REG_THRESH_ACT  0x24
#define ADXL_REG_ACT_INACT   0x27
#define ADXL_REG_BW_RATE     0x2C
#define ADXL_REG_POWER_CTL   0x2D
#define ADXL_REG_INT_ENABLE  0x2E
#define ADXL_REG_INT_MAP     0x2F
#define ADXL_REG_INT_SOURCE  0x30
#define ADXL_REG_DATA_FORMAT 0x31
#define ADXL_REG_DATAX0      0x32
#define ADXL_REG_THRESH_INACT 0x25
#define ADXL_REG_TIME_INACT   0x26

/* INT_SOURCE / INT_ENABLE bit masks */
#define ADXL_INT_ACTIVITY     0x10
#define ADXL_INT_INACTIVITY   0x08

/* BW_RATE ODR values */
#define ADXL_ODR_12_5HZ  0x07
#define ADXL_ODR_25HZ    0x08
#define ADXL_ODR_50HZ    0x09
#define ADXL_ODR_100HZ   0x0A

/* Returns 0 on success, -1 if the ADXL345 is not found. */
int  adxl_init(I2C_HandleTypeDef *h, uint8_t thresh_62p5mg);
uint8_t adxl_addr(void);
HAL_StatusTypeDef adxl_read_int_source(uint8_t *src);
HAL_StatusTypeDef adxl_read_xyz(int16_t *x, int16_t *y, int16_t *z);
void adxl_set_inactivity(uint8_t thresh_62p5mg, uint8_t time_s);
void adxl_arm_activity(void);    /* enable Activity int and clear pending */
void adxl_arm_inactivity(void);  /* enable Inactivity int and clear pending */
HAL_StatusTypeDef adxl_set_odr(uint8_t bw_rate_reg);

#endif
